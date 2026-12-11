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

// PLY files converted with the callbacks a converter starts out with, and read back with the query API.

#include <doctest/doctest.h>

#include <dew/access/query.h>
#include <dew/converter/converter.h>
#include <dew/core/default_attribute_names.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace
{

// Bytes of a binary PLY body, in either byte order.
struct body_t
{
  bool big_endian = false;
  std::string bytes;

  template <typename T>
  body_t &add(T value)
  {
    auto raw = std::bit_cast<std::array<char, sizeof(T)>>(value);
    if (big_endian != (std::endian::native == std::endian::big))
      std::reverse(raw.begin(), raw.end());
    bytes.append(raw.data(), raw.size());
    return *this;
  }
};

struct ply_path_t
{
  explicit ply_path_t(std::string a_name, const std::string &content)
    : name(std::move(a_name))
  {
    FILE *file = fopen(name.c_str(), "wb");
    REQUIRE(file != nullptr);
    REQUIRE(fwrite(content.data(), 1, content.size(), file) == content.size());
    fclose(file);
  }
  ~ply_path_t()
  {
    std::remove(name.c_str());
  }
  std::string name;
};

struct conversion_t
{
  uint64_t buffers_listed = 0;
  uint64_t buffers_total = 0;
  uint64_t decompressed_input_bytes = 0;
  dew_converter_conversion_status_t status = dew_conversion_status_error;
  std::string error;
};

const std::string k_dataset = "ply_test.dew";

uint64_t decompressed_input_bytes(dew_converter_t *converter)
{
  const std::string path = "ply_test_stats.json";
  dew_error_t *error = nullptr;
  REQUIRE(dew_converter_write_stats(converter, path.c_str(), uint32_t(path.size()), &error));
  std::string json(1 << 16, '\0');
  FILE *file = fopen(path.c_str(), "rb");
  REQUIRE(file != nullptr);
  json.resize(fread(json.data(), 1, json.size(), file));
  fclose(file);
  std::remove(path.c_str());
  const std::string key = "\"input_bytes\": ";
  const auto found = json.find(key);
  REQUIRE(found != std::string::npos);
  return std::strtoull(json.c_str() + found + key.size(), nullptr, 10);
}

// Each batch is handed over when the one before it is done.
conversion_t convert(const std::vector<std::vector<std::string>> &batches, uint32_t node_point_limit = 0, const dew_converter_file_convert_callbacks_t *reader = nullptr, uint64_t read_chunk_bytes = 1)
{
  std::remove(k_dataset.c_str());
  dew_error_t *create_error = nullptr;
  auto *converter = dew_converter_create(k_dataset.c_str(), k_dataset.size(), dew_open_file_semantics_truncate, &create_error);
  REQUIRE(converter != nullptr);
  conversion_t ret;
  if (node_point_limit)
    dew_converter_set_decompressed_cache_bytes(converter, 1);
  dew_converter_runtime_callbacks_t runtime{};
  runtime.error = [](void *user_ptr, const dew_error_t *error) {
    int code = 0;
    const char *message = nullptr;
    size_t size = 0;
    dew_error_get_info(error, &code, &message, &size);
    static_cast<conversion_t *>(user_ptr)->error.assign(message, size);
  };
  dew_converter_set_runtime_callbacks(converter, runtime, &ret);
  if (reader)
    dew_converter_set_file_converter_callbacks(converter, *reader);
  if (node_point_limit)
  {
    dew_converter_set_node_point_limit(converter, node_point_limit);
    dew_converter_set_read_chunk_bytes(converter, read_chunk_bytes);
  }
  // Otherwise the dataset is sealed after the first batch and takes no more.
  if (batches.size() > 1)
    dew_converter_set_mutable(converter, 1);
  for (const auto &batch : batches)
  {
    std::vector<dew_converter_str_buffer> names;
    for (const auto &name : batch)
      names.push_back({name.c_str(), uint32_t(name.size())});
    dew_converter_add_data_file(converter, names.data(), uint32_t(names.size()));
    dew_converter_wait_idle(converter);
  }
  ret.status = dew_converter_status(converter);
  ret.decompressed_input_bytes = decompressed_input_bytes(converter);
  dew_converter_stats_t stats{};
  if (dew_converter_get_compression_stats(converter, &stats))
  {
    ret.buffers_total = stats.total_buffer_count;
    for (uint32_t i = 0; i < stats.attribute_count; i++)
      ret.buffers_listed += stats.attributes[i].buffer_count;
  }
  dew_converter_destroy(converter);
  return ret;
}

using position_t = std::array<double, 3>;

struct attribute_t
{
  dew_type_t type = dew_type_u8;
  int components = 0;
  std::vector<uint8_t> data;

  template <typename T>
  [[nodiscard]] T at(size_t point, int component = 0) const
  {
    T value;
    memcpy(&value, data.data() + (point * size_t(components) + size_t(component)) * sizeof(T), sizeof(T));
    return value;
  }
};

// All points of the dataset at full resolution.
struct points_t
{
  std::vector<position_t> positions;
  std::map<std::string, attribute_t> attributes;

  [[nodiscard]] size_t find(const position_t &position) const
  {
    const auto found = std::find(positions.begin(), positions.end(), position);
    REQUIRE_MESSAGE(found != positions.end(), position[0], " ", position[1], " ", position[2]);
    return size_t(found - positions.begin());
  }
};

points_t read_back(const std::vector<const char *> &names)
{
  points_t ret;
  dew_error_t *error = nullptr;
  auto *dataset = dew_dataset_create(k_dataset.c_str(), uint32_t(k_dataset.size()), nullptr, 0, nullptr, nullptr, &error);
  REQUIRE(dataset != nullptr);
  REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);

  dew_region_request_t spec{};
  std::fill_n(spec.aabb_min, 3, -1e12);
  std::fill_n(spec.aabb_max, 3, 1e12);
  spec.lod_mode = dew_lod_full;
  spec.clip_mode = dew_clip_point;
  spec.position_format = dew_position_r64_absolute;
  spec.attribute_names = names.data();
  spec.attribute_count = uint32_t(names.size());
  auto *request = dew_dataset_request_region(dataset, &spec, &error);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
  dew_request_result_t result{};
  dew_request_get_result(request, &result);
  for (uint32_t i = 0; i < result.buffer_count; i++)
  {
    const auto &buffer = result.buffers[i];
    const auto *data = static_cast<const uint8_t *>(buffer.data);
    if (i == 0)
    {
      ret.positions.resize(size_t(result.point_count));
      memcpy(ret.positions.data(), data, ret.positions.size() * sizeof(position_t));
    }
    else
    {
      ret.attributes[std::string(buffer.name, buffer.name_size)] = {buffer.type, int(buffer.components), {data, data + buffer.size_bytes}};
    }
  }
  dew_request_release(request);
  dew_dataset_close(dataset);
  return ret;
}

const std::string k_header_end = "end_header\n";

} // namespace

TEST_CASE("ply: ascii points keep their positions, colours and scalars")
{
  // The blank after "end_header" and CRLF endings are what Windows tools write.
  const ply_path_t ply("ply_ascii.ply", "ply\r\nformat ascii 1.0\r\ncomment made by hand\r\nobj_info nothing\r\nelement vertex 3\r\n"
                                        "property float x\r\nproperty float y\r\nproperty float z\r\n"
                                        "property uchar red\r\nproperty uchar green\r\nproperty uchar blue\r\nproperty uchar alpha\r\n"
                                        "property float scalar_Intensity\r\nproperty int id\r\n"
                                        "element face 1\r\nproperty list uchar int vertex_indices\r\nend_header\r\n"
                                        "0.1 0.2 0.3 255 0 1 9 0.5 -7\r\n"
                                        "-1.5 2e0 +3 10 20 30 8 1.5 70000\r\n"
                                        "4 5 6 11 21 31 7 2.5 3\r\n"
                                        "3 0 1 2\r\n");
  const auto conversion = convert({{ply.name}});
  CHECK(conversion.error == "");
  REQUIRE(conversion.status == dew_conversion_status_completed);

  const auto points = read_back({"rgb", "alpha", "intensity", "id"});
  REQUIRE(points.positions.size() == 3);
  const size_t second = points.find({-1.5, 2.0, 3.0});
  const auto &rgb = points.attributes.at("rgb");
  CHECK(rgb.type == dew_type_u8);
  REQUIRE(rgb.components == 3);
  CHECK(rgb.at<uint8_t>(second, 0) == 10);
  CHECK(rgb.at<uint8_t>(second, 1) == 20);
  CHECK(rgb.at<uint8_t>(second, 2) == 30);
  CHECK(points.attributes.at("alpha").at<uint8_t>(second) == 8);
  CHECK(points.attributes.at("intensity").type == dew_type_r32);
  CHECK(points.attributes.at("intensity").at<float>(second) == 1.5f);
  CHECK(points.attributes.at("id").at<int32_t>(second) == 70000);

  // Not a whole number of steps of any grid this coarse data would get, but within a float's precision.
  const auto first = std::find_if(points.positions.begin(), points.positions.end(), [](const position_t &p) { return p[0] > 0.0 && p[0] < 1.0; });
  REQUIRE(first != points.positions.end());
  CHECK(std::abs((*first)[0] - 0.1) < 1e-6);
  CHECK(std::abs((*first)[2] - 0.3) < 1e-6);
}

TEST_CASE("ply: binary files of either byte order, around elements and lists that are not points")
{
  for (const bool big_endian : {false, true})
  {
    CAPTURE(big_endian);
    body_t body{big_endian, {}};
    // Before the points: two records of a list and a scalar.
    body.add(uint8_t(2)).add(int16_t(1)).add(int16_t(2)).add(1.0);
    body.add(uint8_t(0)).add(2.0);
    for (int i = 0; i < 4; i++)
    {
      body.add(uint16_t(1000 + i)).add(double(i) + 0.5).add(-double(i)).add(0.25);
      body.add(uint32_t(i)); // a list in the middle of a point
      for (int n = 0; n < i; n++)
        body.add(float(n));
      body.add(0.0f).add(0.0f).add(float(i)).add(int8_t(-i));
    }
    const ply_path_t ply("ply_binary.ply", std::string("ply\nformat ") + (big_endian ? "binary_big_endian" : "binary_little_endian") +
                                             " 1.0\nelement camera 2\nproperty list uchar short ids\nproperty double focus\nelement vertex 4\n"
                                             "property ushort ring\nproperty double x\nproperty double y\nproperty double z\nproperty list uint float extra\n"
                                             "property float nx\nproperty float ny\nproperty float nz\nproperty char label\n" +
                                             k_header_end + body.bytes);
    const auto conversion = convert({{ply.name}});
    CHECK(conversion.error == "");
    REQUIRE(conversion.status == dew_conversion_status_completed);

    const auto points = read_back({"ring", "normal", "label"});
    REQUIRE(points.positions.size() == 4);
    for (int i = 0; i < 4; i++)
    {
      const size_t point = points.find({i + 0.5, -double(i), 0.25});
      CHECK(points.attributes.at("ring").at<uint16_t>(point) == 1000 + i);
      CHECK(points.attributes.at("normal").at<float>(point, 2) == float(i));
      CHECK(points.attributes.at("label").at<int8_t>(point) == -i);
    }
  }
}

TEST_CASE("ply: a file of many nodes and chunks gives back every point once, less those without a position")
{
  // Organized, as a depth camera writes it: a whole grid, with NaN where nothing was measured.
  constexpr int side = 150;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  body_t body;
  size_t measured = 0;
  for (int y = 0; y < side; y++)
  {
    for (int x = 0; x < side; x++)
    {
      const bool missing = (x + y) % 7 == 0 || y >= side - 10; // the last chunks have nothing at all
      body.add(missing ? nan : float(x) * 0.37f - 20.0f).add(missing ? nan : float(y) * 0.37f - 20.0f).add(missing ? nan : 700.0f + float(x * y) * 0.01f);
      body.add(int32_t(y * side + x));
      measured += missing ? 0 : 1;
    }
  }
  const ply_path_t ply("ply_grid.ply", "ply\nformat binary_little_endian 1.0\nelement vertex " + std::to_string(side * side) +
                                         "\nproperty float x\nproperty float y\nproperty float z\nproperty int index\n" + k_header_end + body.bytes);
  const auto conversion = convert({{ply.name}}, 500);
  CHECK(conversion.error == "");
  REQUIRE(conversion.status == dew_conversion_status_completed);

  const auto points = read_back({"index"});
  REQUIRE(points.positions.size() == measured);
  std::vector<bool> seen(size_t(side) * side);
  double worst = 0.0;
  for (size_t i = 0; i < points.positions.size(); i++)
  {
    const int index = points.attributes.at("index").at<int32_t>(i);
    REQUIRE(!seen[size_t(index)]);
    seen[size_t(index)] = true;
    const int x = index % side, y = index / side;
    const position_t expected{double(float(x) * 0.37f - 20.0f), double(float(y) * 0.37f - 20.0f), double(700.0f + float(x * y) * 0.01f)};
    for (size_t n = 0; n < 3; n++)
      worst = std::max(worst, std::abs(points.positions[i][n] - expected[n]));
  }
  CHECK(worst < 4e-6); // finer than a float tells apart at 700
}

TEST_CASE("ply: points in no order are not unpacked over and over")
{
  constexpr uint32_t count = 200'000;
  constexpr uint32_t step = 77'773; // has no factor in common with count, so every index comes once
  body_t body;
  for (uint32_t i = 0; i < count; i++)
  {
    const uint32_t index = uint32_t(uint64_t(i) * step % count);
    body.add(float(index % 500)).add(float(index / 500)).add(float(index % 7)).add(int32_t(index));
  }
  const ply_path_t ply("ply_scattered.ply", "ply\nformat binary_little_endian 1.0\nelement vertex " + std::to_string(count) +
                                              "\nproperty float x\nproperty float y\nproperty float z\nproperty int index\n" + k_header_end + body.bytes);
  const auto conversion = convert({{ply.name}}, 1000, nullptr, 320'000); // ten chunks of twenty nodes each
  REQUIRE(conversion.status == dew_conversion_status_completed);
  CHECK(conversion.buffers_listed == conversion.buffers_total);
  MESSAGE("unpacked ", conversion.decompressed_input_bytes, " of ", body.bytes.size());
  CHECK(conversion.decompressed_input_bytes < 40 * body.bytes.size());

  const auto points = read_back({"index"});
  REQUIRE(points.positions.size() == count);
  std::vector<bool> seen(count);
  for (size_t i = 0; i < count; i++)
  {
    const auto index = uint32_t(points.attributes.at("index").at<int32_t>(i));
    REQUIRE(!seen[index]);
    seen[index] = true;
    REQUIRE(std::abs(points.positions[i][0] - double(index % 500)) < 1e-3);
    REQUIRE(std::abs(points.positions[i][1] - double(index / 500)) < 1e-3);
  }
}

TEST_CASE("ply: a stored piece may start on the last position of a node")
{
  constexpr uint32_t side = 16;
  constexpr int32_t far = 1 << 28; // makes the stored grid's step 1
  body_t body;
  for (uint32_t i = 0; i < side * side * side; i++)
    body.add(int32_t(i % side)).add(int32_t(i / side % side)).add(int32_t(i / side / side));
  body.add(far).add(far).add(far);
  const ply_path_t ply("ply_cube.ply", "ply\nformat binary_little_endian 1.0\nelement vertex " + std::to_string(side * side * side + 1) + "\nproperty int x\nproperty int y\nproperty int z\n" + k_header_end + body.bytes);
  for (uint32_t node_point_limit = 9; node_point_limit < 33; node_point_limit++)
  {
    CAPTURE(node_point_limit);
    REQUIRE(convert({{ply.name}}, node_point_limit, nullptr, 1 << 20).status == dew_conversion_status_completed);

    const auto points = read_back({});
    std::vector<bool> seen(side * side * side);
    REQUIRE(points.positions.size() == seen.size() + 1);
    for (const auto &position : points.positions)
    {
      if (position[0] == far)
        continue;
      const auto index = uint32_t(std::lround(position[0]) + side * (std::lround(position[1]) + side * std::lround(position[2])));
      REQUIRE(index < seen.size());
      REQUIRE(!seen[index]);
      seen[index] = true;
    }
  }
}

TEST_CASE("ply: very small and very large coordinates are stored as precisely as they are given")
{
  // In metres a few micrometres apart, and in millimetres far below the octree's usual origin.
  for (const auto &[scale, origin] : {std::pair<double, double>{1e-6, 0.0}, std::pair<double, double>{0.125, -250000.0}})
  {
    CAPTURE(origin);
    body_t body;
    for (int i = 0; i < 50; i++)
      body.add(origin + i * scale).add(origin - i * scale).add(i * scale);
    const ply_path_t ply("ply_range.ply", "ply\nformat binary_little_endian 1.0\nelement vertex 50\nproperty double x\nproperty double y\nproperty double z\n" + k_header_end + body.bytes);
    const auto conversion = convert({{ply.name}});
    CHECK(conversion.error == "");
    REQUIRE(conversion.status == dew_conversion_status_completed);
    auto points = read_back({});
    REQUIRE(points.positions.size() == 50);
    std::sort(points.positions.begin(), points.positions.end());
    for (int i = 0; i < 50; i++)
    {
      CHECK(std::abs(points.positions[size_t(i)][0] - (origin + i * scale)) < scale * 1e-3);
      CHECK(std::abs(points.positions[size_t(i)][1] - (origin - i * scale)) < scale * 1e-3);
    }
  }
}

TEST_CASE("ply: a later file below the dataset's range is an error, not garbage")
{
  const std::string header = "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\n" + k_header_end;
  const ply_path_t inside("ply_inside.ply", header + "1 2 3\n");
  const ply_path_t below("ply_below.ply", header + "-50000 2 3\n");
  const auto conversion = convert({{inside.name}, {below.name}});
  CHECK(conversion.status == dew_conversion_status_error);
  CHECK(conversion.error.find("range") != std::string::npos);

  // Known before the dataset is started, the same point moves its origin.
  const std::string two = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\n" + k_header_end;
  const ply_path_t both("ply_both.ply", two + "1 2 3\n-50000 2 3\n");
  const auto together = convert({{both.name}});
  CHECK(together.error == "");
  REQUIRE(together.status == dew_conversion_status_completed);
  const auto points = read_back({});
  REQUIRE(points.positions.size() == 2);
  (void)points.find({1.0, 2.0, 3.0});
  (void)points.find({-50000.0, 2.0, 3.0});
}

// Both fail after the file was opened, so it counts as read, and neither puts a point in the dataset: the
// LOD pass that the end of the read starts has no tree to work on.
TEST_CASE("converter: an input that fails before its first point ends the conversion with its error")
{
  dew_converter_file_convert_callbacks_t reader{};
  reader.pre_init = [](const char *, size_t, dew_error_t **) { return dew_converter_file_pre_init_info_t{}; };
  reader.init = [](const char *, size_t, dew_converter_header_t *header, dew_attributes_t *attributes, void **, dew_error_t **) {
    *header = {};
    header->point_count = 1;
    std::fill_n(header->scale, 3, 1.0);
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_r32, dew_components_3);
  };
  reader.destroy_user_ptr = [](void *) {};

  SUBCASE("the reader reports an error")
  {
    reader.convert_data = [](void *, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t, dew_blob_t *, uint32_t, uint32_t *points_read, uint8_t *done, dew_error_t **error) {
      *points_read = 0;
      *done = 1;
      *error = dew_error_create();
      dew_error_set_info(*error, 1, "broken on purpose", strlen("broken on purpose"));
    };
    const auto conversion = convert({{"input"}}, 0, &reader);
    CHECK(conversion.status == dew_conversion_status_error);
    CHECK(conversion.error == "broken on purpose");
  }
  SUBCASE("the points cannot be sorted")
  {
    reader.convert_data = [](void *, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done, dew_error_t **) {
      const float position[3] = {1.0f, std::numeric_limits<float>::quiet_NaN(), 3.0f};
      memcpy(buffers[0].data, position, sizeof(position));
      *points_read = 1;
      *done = 1;
    };
    const auto conversion = convert({{"input"}}, 0, &reader);
    CHECK(conversion.status == dew_conversion_status_error);
    CHECK(conversion.error == "A position is not a finite number.");
  }
}

TEST_CASE("ply: files that cannot be converted say why")
{
  const std::string xyz = "property float x\nproperty float y\nproperty float z\n";
  struct case_t
  {
    std::string content;
    const char *reason;
  };
  const case_t cases[] = {
    {"plywood\n", "does not start with"},
    {"ply\nformat ascii 1.0\nelement vertex 1\n" + xyz, "no end to its header"},
    {"ply\nelement vertex 1\n" + xyz + k_header_end + "1 2 3\n", "which format"},
    {"ply\nformat binary_middle_endian 1.0\n", "format that is not known"},
    {"ply\nformat ascii 1.0\nelement face 0\n" + k_header_end, "no vertex element"},
    {"ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\n" + k_header_end + "1 2\n", "has no z"},
    {"ply\nformat ascii 1.0\nelement vertex 1\nproperty quad x\n", "type that is not known"},
    {"ply\nformat ascii 1.0\nelement vertex 3\n" + xyz + k_header_end + "1 2 3\n4 5 6\n7 8\n", "at vertex 3 of 3"},
    {"ply\nformat ascii 1.0\nelement vertex 1\n" + xyz + k_header_end + "1 two 3\n", "at vertex 1 of 1"},
    {"ply\nformat binary_little_endian 1.0\nelement vertex 9\n" + xyz + k_header_end + "0123456789ab0123", "at vertex 2 of 9"},
    {"ply\nformat ascii 1.0\nelement vertex 2\n" + xyz + k_header_end + "nan nan nan\ninf 0 0\n", "no points"},
    {"ply\nformat ascii 1.0\nelement vertex 0\n" + xyz + k_header_end, "no points"},
  };
  for (const auto &bad : cases)
  {
    CAPTURE(bad.content);
    const ply_path_t ply("ply_bad.ply", bad.content);
    const auto conversion = convert({{ply.name}});
    CHECK(conversion.status == dew_conversion_status_error);
    CHECK_MESSAGE(conversion.error.find(bad.reason) != std::string::npos, conversion.error);
  }
  const auto conversion = convert({{"ply_that_is_not_there.ply"}});
  CHECK_MESSAGE(conversion.error.find("could not be opened") != std::string::npos, conversion.error);
}

TEST_CASE("ply: the reader is picked by what is in the file, and names that are taken are told apart")
{
  // A lone \r ends the header's lines, and the first byte of the data is a \n.
  body_t body;
  body.add(uint8_t('\n')).add(uint8_t(7)).add(1.0f).add(2.0f).add(3.0f);
  const ply_path_t ply("ply_without_extension", "ply\rformat binary_little_endian 1.0\relement vertex 1\rproperty uchar xyz\rproperty uchar original_order\r"
                                                "property float x\rproperty float y\rproperty float z\rend_header\r" +
                                                  body.bytes);
  const auto conversion = convert({{ply.name}});
  CHECK(conversion.error == "");
  REQUIRE(conversion.status == dew_conversion_status_completed);
  const auto points = read_back({"ply_xyz", "ply_original_order"});
  REQUIRE(points.positions.size() == 1);
  CHECK(points.positions[0] == position_t{1.0, 2.0, 3.0});
  CHECK(points.attributes.at("ply_xyz").at<uint8_t>(0) == '\n');
  CHECK(points.attributes.at("ply_original_order").at<uint8_t>(0) == 7);
}
