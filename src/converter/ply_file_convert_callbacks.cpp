/************************************************************************
** dewfall - point cloud management software.
** Copyright (C) 2026  Jørgen Lind
**
** This program is free software: you can redistribute it and/or modify
** it under the terms of the GNU Affero General Public License as published by
** the Free Software Foundation, either version 3 of the License, or
** (at your option) any later version.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
** GNU Affero General Public License for more details.
**
** You should have received a copy of the GNU Affero General Public License
** along with this program.  If not, see <https://www.gnu.org/licenses/>.
************************************************************************/
#include "ply_file_convert_callbacks.hpp"

#include <dew/core/default_attribute_names.h>

#include "error.hpp"
#include "format_util.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace dew::converter
{
using namespace dew::core;
namespace
{

// ---- the file

struct file_closer_t
{
  void operator()(FILE *file) const
  {
    fclose(file);
  }
};
using file_t = std::unique_ptr<FILE, file_closer_t>;

file_t open_file(const std::string &filename)
{
#ifdef _WIN32
  // UTF-8, as the dataset's own files are named; a name that is not UTF-8 is in the system's code page.
  for (const auto &[code_page, flags] : {std::pair<UINT, DWORD>{CP_UTF8, MB_ERR_INVALID_CHARS}, std::pair<UINT, DWORD>{CP_ACP, 0}})
  {
    const int length = MultiByteToWideChar(code_page, flags, filename.c_str(), -1, nullptr, 0);
    if (length <= 0)
      continue;
    std::wstring wide(size_t(length), L'\0');
    MultiByteToWideChar(code_page, flags, filename.c_str(), -1, wide.data(), length);
    if (FILE *file = _wfopen(wide.c_str(), L"rb"))
      return file_t(file);
  }
  return {};
#else
  return file_t(fopen(filename.c_str(), "rb"));
#endif
}

uint64_t file_size(FILE *file)
{
#ifdef _WIN32
  _fseeki64(file, 0, SEEK_END);
  const auto size = _ftelli64(file);
  _fseeki64(file, 0, SEEK_SET);
#else
  fseeko(file, 0, SEEK_END);
  const auto size = ftello(file);
  fseeko(file, 0, SEEK_SET);
#endif
  return size > 0 ? uint64_t(size) : 0;
}

// The file read front to back through one buffer.
class byte_stream_t
{
public:
  void open(file_t file)
  {
    _file = std::move(file);
    _buffer.resize(size_t(1) << 20);
    _pos = _end = 0;
  }

  // The next `size` bytes (no more than the buffer holds), or nullptr where the file ends first.
  const uint8_t *take(size_t size)
  {
    while (_end - _pos < size)
    {
      if (!fill())
        return nullptr;
    }
    const uint8_t *ret = _buffer.data() + _pos;
    _pos += size;
    return ret;
  }

  bool skip(uint64_t size)
  {
    while (size > _end - _pos)
    {
      size -= _end - _pos;
      _pos = _end;
      if (!fill())
        return false;
    }
    _pos += size_t(size);
    return true;
  }

  // The next run of characters that are not blank; empty where the file ends.
  std::string_view word()
  {
    for (;;)
    {
      while (_pos < _end && is_blank(_buffer[_pos]))
        _pos++;
      if (_pos < _end)
        break;
      if (!fill())
        return {};
    }
    size_t length = 1;
    for (;;)
    {
      while (_pos + length < _end && !is_blank(_buffer[_pos + length]))
        length++;
      if (_pos + length < _end || !fill())
        break;
    }
    std::string_view ret(reinterpret_cast<const char *>(_buffer.data()) + _pos, length);
    _pos += length;
    return ret;
  }

  // The next line without its ending, which is \n, \r\n or a lone \r. Nothing where the file ends.
  //
  // The first line decides between them for the rest of the header: after a lone \r the byte that
  // follows "end_header" is data even when it happens to be \n.
  std::optional<std::string> line()
  {
    std::string ret;
    while (const uint8_t *next = take(1))
    {
      const char c = char(*next);
      if (c == '\n')
      {
        if (!ret.empty() && ret.back() == '\r')
          ret.pop_back();
        _line_ending_known = true;
        return ret;
      }
      if (c == '\r' && !_line_ending_known)
      {
        const uint8_t *after = take(1);
        if (after)
          _pos--;
        _line_ending_known = true;
        _lone_return = !after || char(*after) != '\n';
      }
      if (c == '\r' && _lone_return)
        return ret;
      // No header has lines like this: it is some other file.
      if (ret.size() > 4096)
        return {};
      ret.push_back(c);
    }
    return {};
  }

private:
  static bool is_blank(uint8_t c)
  {
    return c == ' ' || (c >= '\t' && c <= '\r');
  }

  // Read more behind what is left. False when there is no more, or no room for it.
  bool fill()
  {
    if (_pos > 0)
    {
      memmove(_buffer.data(), _buffer.data() + _pos, _end - _pos);
      _end -= _pos;
      _pos = 0;
    }
    const size_t read = fread(_buffer.data() + _end, 1, _buffer.size() - _end, _file.get());
    _end += read;
    return read > 0;
  }

  file_t _file;
  std::vector<uint8_t> _buffer;
  size_t _pos = 0;
  size_t _end = 0;
  bool _line_ending_known = false;
  bool _lone_return = false;
};

// ---- the header

enum class encoding_t
{
  ascii,
  little_endian,
  big_endian
};

struct property_t
{
  std::string name;
  dew_type_t type = dew_type_u8;
  // A list: a count of this type, then that many values.
  std::optional<dew_type_t> count_type;
};

struct element_t
{
  std::string name;
  uint64_t count = 0;
  std::vector<property_t> properties;
};

std::optional<dew_type_t> parse_type(std::string_view name)
{
  struct name_t
  {
    std::string_view name;
    dew_type_t type;
  };
  static constexpr name_t names[] = {{"char", dew_type_i8},   {"int8", dew_type_i8},   {"uchar", dew_type_u8},   {"uint8", dew_type_u8},   {"short", dew_type_i16}, {"int16", dew_type_i16},
                                     {"ushort", dew_type_u16}, {"uint16", dew_type_u16}, {"int", dew_type_i32},    {"int32", dew_type_i32},  {"uint", dew_type_u32},  {"uint32", dew_type_u32},
                                     {"float", dew_type_r32}, {"float32", dew_type_r32}, {"double", dew_type_r64}, {"float64", dew_type_r64}};
  for (auto &known : names)
  {
    if (known.name == name)
      return known.type;
  }
  return {};
}

std::vector<std::string_view> split(std::string_view line)
{
  std::vector<std::string_view> ret;
  for (size_t pos = line.find_first_not_of(" \t"); pos != std::string_view::npos;)
  {
    const size_t end = std::min(line.find_first_of(" \t", pos), line.size());
    ret.push_back(line.substr(pos, end - pos));
    pos = line.find_first_not_of(" \t", end);
  }
  return ret;
}

// ---- values

// Every PLY type fits a double exactly, so that is what a value is while it is between the file and
// the converter's buffers.
template <typename T>
double decode(const uint8_t *data, bool swap)
{
  std::array<uint8_t, sizeof(T)> bytes;
  memcpy(bytes.data(), data, sizeof(T));
  if (swap)
    std::reverse(bytes.begin(), bytes.end());
  return double(std::bit_cast<T>(bytes));
}

double decode(dew_type_t type, const uint8_t *data, bool swap)
{
  switch (type)
  {
  case dew_type_i8:
    return decode<int8_t>(data, swap);
  case dew_type_u8:
    return decode<uint8_t>(data, swap);
  case dew_type_i16:
    return decode<int16_t>(data, swap);
  case dew_type_u16:
    return decode<uint16_t>(data, swap);
  case dew_type_i32:
    return decode<int32_t>(data, swap);
  case dew_type_u32:
    return decode<uint32_t>(data, swap);
  case dew_type_r32:
    return decode<float>(data, swap);
  default:
    return decode<double>(data, swap);
  }
}

bool parse_number(std::string_view text, double &value)
{
  if (text.starts_with('+'))
    text.remove_prefix(1);
  if (text.empty())
    return false;
#if defined(__cpp_lib_to_chars)
  const auto [end, code] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (code == std::errc() && end == text.data() + text.size())
    return true;
#endif
  // No from_chars for floating point in this standard library, or a number too small or large for it.
  const std::string terminated(text);
  char *stopped = nullptr;
  value = strtod(terminated.c_str(), &stopped);
  if (stopped == terminated.c_str() + terminated.size())
    return true;
  // What the older Microsoft runtimes print for a value that is not a number: 1.#IND, -1.#QNAN, 1.#INF.
  value = std::numeric_limits<double>::quiet_NaN();
  return text.find(".#") != std::string_view::npos;
}

template <typename T>
void encode(double value, uint8_t *data)
{
  T typed;
  if constexpr (std::is_floating_point_v<T>)
  {
    typed = T(value);
  }
  else
  {
    // An ascii file can hold a number its property's type has no room for.
    using limits = std::numeric_limits<T>;
    typed = std::isnan(value) ? T(0) : T(std::clamp(value, double(limits::lowest()), double(limits::max())));
  }
  memcpy(data, &typed, sizeof(T));
}

void encode(dew_type_t type, double value, uint8_t *data)
{
  switch (type)
  {
  case dew_type_i8:
    return encode<int8_t>(value, data);
  case dew_type_u8:
    return encode<uint8_t>(value, data);
  case dew_type_i16:
    return encode<int16_t>(value, data);
  case dew_type_u16:
    return encode<uint16_t>(value, data);
  case dew_type_i32:
    return encode<int32_t>(value, data);
  case dew_type_u32:
    return encode<uint32_t>(value, data);
  case dew_type_r32:
    return encode<float>(value, data);
  default:
    return encode<double>(value, data);
  }
}

// ---- the points

// An attribute of the dataset and the vertex properties its components are read from.
struct attribute_source_t
{
  std::string name;
  dew_type_t type;
  std::vector<int> properties;
};

class ply_file_t
{
public:
  // Reads the header and passes over what comes before the points. False with error() set on failure.
  bool open(const char *filename, size_t filename_size)
  {
    _filename.assign(filename, filename_size);
    auto file = open_file(_filename);
    if (!file)
      return fail("could not be opened");
    _size = file_size(file.get());
    _stream.open(std::move(file));
    return read_header() && map_attributes() && skip_to_vertices() && advance();
  }

  // Whether there is a point to read: the values of its vertex properties are in values().
  [[nodiscard]] bool has_point() const
  {
    return _has_point;
  }
  [[nodiscard]] const std::vector<double> &values() const
  {
    return _values;
  }
  // On to the next point with a finite position. False with error() set on failure.
  bool advance()
  {
    _has_point = false;
    while (_vertices_read < _vertices->count)
    {
      if (!read_record(*_vertices, _values.data()))
        return fail(fmt::format("ends or cannot be read at vertex {} of {}", _vertices_read + 1, _vertices->count));
      _vertices_read++;
      const auto &xyz = _attributes.front().properties;
      if (std::isfinite(_values[size_t(xyz[0])]) && std::isfinite(_values[size_t(xyz[1])]) && std::isfinite(_values[size_t(xyz[2])]))
      {
        _has_point = true;
        return true;
      }
    }
    return true;
  }

  [[nodiscard]] uint64_t size() const
  {
    return _size;
  }
  [[nodiscard]] uint64_t vertex_count() const
  {
    return _vertices->count;
  }
  // "xyz" is the first.
  [[nodiscard]] const std::vector<attribute_source_t> &attributes() const
  {
    return _attributes;
  }
  [[nodiscard]] dew_error_t *error() const
  {
    auto *error = new dew_error_t();
    error->code = -1;
    error->msg = fmt::format("PLY file '{}' {}.", _filename, _problem);
    return error;
  }
  bool fail(std::string problem)
  {
    _problem = std::move(problem);
    return false;
  }

private:
  bool read_header()
  {
    if (_stream.line() != "ply")
      return fail("does not start with \"ply\"");
    std::optional<encoding_t> encoding;
    for (;;)
    {
      const auto line = _stream.line();
      if (!line)
        return fail("has no end to its header");
      const auto words = split(*line);
      if (words.empty() || words[0] == "comment" || words[0] == "obj_info")
        continue;
      if (words[0] == "end_header")
        break;
      if (words[0] == "format" && words.size() >= 2)
      {
        if (words[1] == "ascii")
          encoding = encoding_t::ascii;
        else if (words[1] == "binary_little_endian")
          encoding = encoding_t::little_endian;
        else if (words[1] == "binary_big_endian")
          encoding = encoding_t::big_endian;
        else
          return fail(fmt::format("is in a format that is not known: {}", words[1]));
      }
      else if (words[0] == "element" && words.size() == 3)
      {
        element_t element;
        element.name = words[1];
        const auto [end, code] = std::from_chars(words[2].data(), words[2].data() + words[2].size(), element.count);
        if (code != std::errc() || end != words[2].data() + words[2].size())
          return fail(fmt::format("has a header line that cannot be read: {}", *line));
        _elements.push_back(std::move(element));
      }
      else if (words[0] == "property" && !_elements.empty() && (words.size() == 3 || (words.size() == 5 && words[1] == "list")))
      {
        property_t property;
        property.name = words.back();
        const auto type = parse_type(words[words.size() - 2]);
        if (words.size() == 5)
          property.count_type = parse_type(words[2]);
        if (!type || (words.size() == 5 && !property.count_type))
          return fail(fmt::format("has a property of a type that is not known: {}", *line));
        property.type = *type;
        _elements.back().properties.push_back(std::move(property));
      }
      else
      {
        return fail(fmt::format("has a header line that cannot be read: {}", *line));
      }
    }
    if (!encoding)
      return fail("does not say which format it is in");
    _ascii = *encoding == encoding_t::ascii;
    _swap = *encoding == (std::endian::native == std::endian::little ? encoding_t::big_endian : encoding_t::little_endian);

    const auto vertices = std::find_if(_elements.begin(), _elements.end(), [](const element_t &element) { return element.name == "vertex"; });
    if (vertices == _elements.end())
      return fail("has no vertex element");
    _vertices = &*vertices;
    _values.resize(_vertices->properties.size());
    return true;
  }

  // Make one attribute of three properties, if all of them are there, free, and of one type.
  bool map_three(const char *name, const std::array<std::string_view, 3> &from, std::vector<bool> &used)
  {
    attribute_source_t attribute{name, dew_type_u8, {}};
    for (auto wanted : from)
    {
      for (size_t i = 0; i < used.size(); i++)
      {
        const auto &property = _vertices->properties[i];
        if (used[i] || property.count_type || property.name != wanted)
          continue;
        if (!attribute.properties.empty() && property.type != attribute.type)
          return false;
        attribute.type = property.type;
        attribute.properties.push_back(int(i));
        break;
      }
    }
    if (attribute.properties.size() != 3)
      return false;
    for (int i : attribute.properties)
      used[size_t(i)] = true;
    _attributes.push_back(std::move(attribute));
    return true;
  }

  bool map_attributes()
  {
    const auto &properties = _vertices->properties;
    std::vector<bool> used(properties.size());

    attribute_source_t xyz{DEW_ATTRIBUTE_XYZ, dew_type_r32, {}};
    for (std::string_view axis : {"x", "y", "z"})
    {
      const auto found = std::find_if(properties.begin(), properties.end(), [axis](const property_t &property) { return property.name == axis && !property.count_type; });
      if (found == properties.end())
        return fail(fmt::format("has no {} in its vertices", axis));
      // A float holds every integer of up to 24 bits.
      if (found->type == dew_type_r64 || found->type == dew_type_i32 || found->type == dew_type_u32)
        xyz.type = dew_type_r64;
      xyz.properties.push_back(int(found - properties.begin()));
      used[size_t(xyz.properties.back())] = true;
    }
    _attributes.push_back(std::move(xyz));

    for (const auto &names : {std::array<std::string_view, 3>{"red", "green", "blue"}, {"diffuse_red", "diffuse_green", "diffuse_blue"}, {"r", "g", "b"}})
    {
      if (map_three(DEW_ATTRIBUTE_RGB, names, used))
        break;
    }
    map_three("normal", {"nx", "ny", "nz"}, used);

    for (size_t i = 0; i < properties.size(); i++)
    {
      if (used[i] || properties[i].count_type)
        continue;
      std::string name = properties[i].name;
      // CloudCompare's names for the two scalars the coarse levels of a dataset keep.
      if (name == "scalar_Intensity" || name == "scalar_intensity")
        name = DEW_ATTRIBUTE_INTENSITY;
      else if (name == "scalar_Classification" || name == "scalar_classification")
        name = DEW_ATTRIBUTE_CLASSIFICATION;
      const auto taken = [this](const std::string &wanted) {
        return wanted == DEW_ATTRIBUTE_ORIGINAL_ORDER || std::any_of(_attributes.begin(), _attributes.end(), [&wanted](const attribute_source_t &other) { return other.name == wanted; });
      };
      while (taken(name))
        name = "ply_" + name;
      _attributes.push_back({std::move(name), properties[i].type, {int(i)}});
    }
    return true;
  }

  bool skip_to_vertices()
  {
    for (const auto &element : _elements)
    {
      if (&element == _vertices)
        return true;
      if (element.properties.empty())
        continue;
      for (uint64_t i = 0; i < element.count; i++)
      {
        if (!read_record(element, nullptr))
          return fail(fmt::format("ends or cannot be read in its {} element", element.name));
      }
    }
    return true;
  }

  bool read_value(dew_type_t type, double &value)
  {
    if (_ascii)
      return parse_number(_stream.word(), value);
    const uint8_t *data = _stream.take(size_t(size_for_format(type)));
    if (!data)
      return false;
    value = decode(type, data, _swap);
    return true;
  }

  // One record of an element; `values` gets one value per property, and may be null.
  bool read_record(const element_t &element, double *values)
  {
    for (size_t i = 0; i < element.properties.size(); i++)
    {
      const auto &property = element.properties[i];
      double value = 0.0;
      if (!read_value(property.count_type.value_or(property.type), value))
        return false;
      if (property.count_type)
      {
        if (!(value >= 0.0 && value <= double(std::numeric_limits<uint32_t>::max())))
          return false;
        const uint64_t count = uint64_t(value);
        if (!_ascii)
        {
          if (!_stream.skip(count * uint64_t(size_for_format(property.type))))
            return false;
        }
        else
        {
          for (uint64_t n = 0; n < count; n++)
          {
            if (_stream.word().empty())
              return false;
          }
        }
      }
      if (values)
        values[i] = value;
    }
    return true;
  }

  std::string _filename;
  std::string _problem;
  byte_stream_t _stream;
  uint64_t _size = 0;
  bool _ascii = false;
  bool _swap = false;
  std::vector<element_t> _elements;
  const element_t *_vertices = nullptr;
  std::vector<attribute_source_t> _attributes;
  std::vector<double> _values;
  uint64_t _vertices_read = 0;
  bool _has_point = false;
};

// The spacing of the grid the points are stored on, which a PLY file does not give: that of the numbers
// themselves, so that positions are kept as precisely as the file has them.
//
// For floats that is the step between neighbouring floats at the axis' largest coordinate. It is bounded
// below by a 2^-28 part of the extent (at most 0.4 mm in 100 km), which is also what doubles get: theirs
// is far finer than any measurement, and so is that of an axis along which everything is nearly zero. A
// power of two, so that such a float is a whole number of steps and comes back as it was.
double grid_scale(dew_type_t type, const double (&min)[3], const double (&max)[3])
{
  double extent = 0.0;
  double largest = 0.0;
  for (int i = 0; i < 3; i++)
  {
    extent = std::max(extent, max[i] - min[i]);
    largest = std::max({largest, std::abs(min[i]), std::abs(max[i])});
  }
  if (largest == 0.0)
    return std::ldexp(1.0, -12);
  const int finest = std::ilogb(extent > 0.0 ? extent : largest) - 28;
  int exponent = type == dew_type_r32 ? std::numeric_limits<int>::max() : finest;
  for (int i = 0; i < 3 && type == dew_type_r32; i++)
  {
    if (const double reach = std::max(std::abs(min[i]), std::abs(max[i])); reach > 0.0)
      exponent = std::min(exponent, std::max(std::ilogb(reach) - 23, finest));
  }
  // The octree's origin is 10000 units or more away, and positions are doubles relative to it: below
  // this they could not tell two steps apart.
  return std::ldexp(1.0, std::max(exponent, -39));
}

dew_converter_file_pre_init_info_t ply_pre_init(const char *filename, size_t filename_size, dew_error_t **error)
{
  dew_converter_file_pre_init_info_t ret = {};
  ply_file_t ply;
  if (!ply.open(filename, filename_size))
  {
    *error = ply.error();
    return ret;
  }
  // The header has neither the bounds nor the precision, and the converter needs both before it starts
  // (see dew_converter_file_pre_init_info_t::aabb_min), so the points are read once for them.
  const auto &xyz = ply.attributes().front();
  double min[3], max[3];
  std::fill_n(min, 3, std::numeric_limits<double>::max());
  std::fill_n(max, 3, std::numeric_limits<double>::lowest());
  uint64_t count = 0;
  while (ply.has_point())
  {
    for (size_t i = 0; i < 3; i++)
    {
      const double value = ply.values()[size_t(xyz.properties[i])];
      min[i] = std::min(min[i], value);
      max[i] = std::max(max[i], value);
    }
    count++;
    if (!ply.advance())
    {
      *error = ply.error();
      return ret;
    }
  }
  if (count == 0)
  {
    ply.fail("has no points with a position");
    *error = ply.error();
    return ret;
  }

  uint32_t point_size = 0;
  for (const auto &attribute : ply.attributes())
    point_size += uint32_t(size_for_format(attribute.type)) * uint32_t(attribute.properties.size());
  memcpy(ret.aabb_min, min, sizeof(min));
  ret.found_aabb_min = true;
  ret.approximate_point_count = count;
  ret.found_point_count = true;
  ret.approximate_point_size_bytes = uint8_t(std::min(point_size, uint32_t(255)));
  ret.input_file_size_bytes = ply.size();
  std::fill_n(ret.scale, 3, grid_scale(xyz.type, min, max));
  ret.found_scale = true;
  return ret;
}

void ply_init(const char *filename, size_t filename_size, dew_converter_header_t *header, dew_attributes_t *attributes, void **user_ptr, dew_error_t **error)
{
  auto ply = std::make_unique<ply_file_t>();
  if (!ply->open(filename, filename_size))
  {
    *error = ply->error();
    return;
  }
  header->point_count = ply->vertex_count();
  for (int i = 0; i < 3; i++)
  {
    // Positions are handed over as they are in the file. Their bounds are not known here, and for
    // floating point positions not asked for.
    header->offset[i] = 0.0;
    header->scale[i] = 1.0;
    header->min[i] = std::numeric_limits<double>::lowest();
    header->max[i] = std::numeric_limits<double>::max();
  }
  for (const auto &attribute : ply->attributes())
    dew_attributes_add_attribute(attributes, attribute.name.c_str(), uint32_t(attribute.name.size()), attribute.type, dew_components_t(attribute.properties.size()));
  *user_ptr = ply.release();
}

void ply_convert_data(void *user_ptr, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t max_points_to_convert, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done,
                      dew_error_t **error)
{
  auto &ply = *static_cast<ply_file_t *>(user_ptr);
  const auto &attributes = ply.attributes();
  uint32_t count = 0;
  for (; count < max_points_to_convert && ply.has_point(); count++)
  {
    for (size_t i = 0; i < attributes.size(); i++)
    {
      const auto &attribute = attributes[i];
      const size_t size = size_t(size_for_format(attribute.type));
      auto *target = static_cast<uint8_t *>(buffers[i].data) + size_t(count) * size * attribute.properties.size();
      for (int property : attribute.properties)
      {
        encode(attribute.type, ply.values()[size_t(property)], target);
        target += size;
      }
    }
    if (!ply.advance())
    {
      *error = ply.error();
      return;
    }
  }
  *points_read = count;
  *done = ply.has_point() ? 0 : 1;
}

void ply_destroy_user_ptr(void *user_ptr)
{
  delete static_cast<ply_file_t *>(user_ptr);
}

} // namespace

bool is_ply_file(const char *filename, size_t filename_size)
{
  const std::string name(filename, filename_size);
  if (name.size() >= 4)
  {
    std::string extension = name.substr(name.size() - 4);
    std::transform(extension.begin(), extension.end(), extension.begin(), [](char c) { return c >= 'A' && c <= 'Z' ? char(c - 'A' + 'a') : c; });
    if (extension == ".ply")
      return true;
  }
  const auto file = open_file(name);
  char start[4];
  return file && fread(start, 1, sizeof(start), file.get()) == sizeof(start) && memcmp(start, "ply", 3) == 0 && (start[3] == '\n' || start[3] == '\r');
}

dew_converter_file_convert_callbacks_t ply_callbacks()
{
  dew_converter_file_convert_callbacks_t ret;
  ret.pre_init = &ply_pre_init;
  ret.init = &ply_init;
  ret.convert_data = &ply_convert_data;
  ret.destroy_user_ptr = &ply_destroy_user_ptr;
  return ret;
}

} // namespace dew::converter
