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
#include "input_dataset.hpp"

#include "blob_residency.hpp"
#include "compressor.hpp"
#include "format_util.hpp"
#include "index_format.hpp"
#include "input_data_source_registry.hpp"
#include "morton_tree_coordinate_transform.hpp"
#include "tree.hpp"

#include <dew/core/default_attribute_names.h>

#include <algorithm>
#include <charconv>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <span>

namespace dew::converter
{
namespace
{

// Small enough that many are read at once within the read budget, and large enough for a full read chunk.
constexpr uint64_t k_part_points = 4u << 20;

std::filesystem::path path_of(const std::string &filename)
{
#ifdef _WIN32
  // UTF-8, as the dataset's own files are named; a name that is not UTF-8 is in the system's code page.
  std::error_code error;
  if (std::filesystem::path path(std::u8string(filename.begin(), filename.end())); std::filesystem::exists(path, error))
    return path;
#endif
  return {filename};
}

dew_error_t broken(const std::string &filename, std::string_view what)
{
  return {1, fmt::format("{}: {}", filename, what)};
}

// The file read without an event loop: a part is read on a thread of the pool, which may wait.
class dataset_file_t
{
public:
  dew_error_t open(const std::string &filename)
  {
    _filename = filename;
    const auto path = path_of(filename);
    std::error_code error;
    _size = std::filesystem::file_size(path, error);
    _stream.open(path, std::ios::binary);
    if (error || !_stream)
      return broken(filename, "cannot be opened");
    return {};
  }

  [[nodiscard]] uint64_t size() const { return _size; }

  dew_error_t read(uint64_t offset, uint32_t size, void *target)
  {
    if (offset > _size || size > _size - offset)
      return broken(_filename, "is shorter than it should be");
    _stream.clear();
    _stream.seekg(std::streamoff(offset));
    if (!_stream.read(static_cast<char *>(target), std::streamsize(size)))
      return broken(_filename, "cannot be read");
    return {};
  }

  dew_error_t read_raw(const storage_location_t &location, std::unique_ptr<uint8_t[]> &out)
  {
    if (location.size == 0 || location.offset > _size || location.size > _size - location.offset)
      return broken(_filename, "is damaged, or shorter than it should be");
    out.reset(new uint8_t[location.size]);
    return read(location.offset, location.size, out.get());
  }

  dew_error_t read_blob(const storage_location_t &location, compression_result_t &out)
  {
    std::unique_ptr<uint8_t[]> stored;
    if (auto error = read_raw(location, stored); error.code != 0)
      return error;
    if (has_compression_magic(stored.get(), location.size))
    {
      out = decompress_any(stored.get(), location.size);
      if (out.error.code != 0)
        return broken(_filename, out.error.msg);
      return {};
    }
    out.data = std::move(stored);
    out.size = location.size;
    return {};
  }

private:
  std::string _filename;
  std::ifstream _stream;
  uint64_t _size = 0;
};

struct stored_index_t
{
  storage_location_t attribute_configs;
  storage_location_t tree_registry;
  index_extras_t extras;
  uint64_t fingerprint = 0;
};

dew_error_t read_index(const std::string &filename, dataset_file_t &file, stored_index_t &out, tree_registry_t &registry)
{
  if (auto error = file.open(filename); error.code != 0)
    return error;
  uint8_t buffer[k_serialized_index_size];
  const char *not_finished = "is not a dataset, or is from a conversion that was not finished";
  if (file.size() < sizeof(buffer))
    return broken(filename, not_finished);
  if (auto error = file.read(0, sizeof(buffer), buffer); error.code != 0)
    return error;
  storage_location_t free_blobs, stats, perf;
  if (deserialize_index(buffer, sizeof(buffer), free_blobs, out.attribute_configs, out.tree_registry, stats, perf, &out.extras).code != 0)
    return broken(filename, not_finished);
  std::unique_ptr<uint8_t[]> data;
  if (auto error = file.read_raw(out.tree_registry, data); error.code != 0)
    return error;
  // The two have the names and bounds of the inputs and the place of all that a commit writes. (FNV-1a)
  out.fingerprint = 0xcbf29ce484222325ull;
  for (const auto &bytes : {std::span<const uint8_t>(buffer), std::span<const uint8_t>(data.get(), out.tree_registry.size)})
  {
    for (const uint8_t byte : bytes)
      out.fingerprint = (out.fingerprint ^ byte) * 0x100000001b3ull;
  }
  if (auto error = tree_registry_deserialize(data, out.tree_registry.size, registry); error.code != 0)
    return broken(filename, error.msg);
  return {};
}

bool is_finished(const tree_registry_t &registry)
{
  morton::morton192_t everything;
  memset(&everything, 0xff, sizeof(everything));
  return !(registry.lod_watermark < everything);
}

dew_error_t sources_of(const std::string &filename, const tree_registry_t &registry, std::vector<std::string> &out)
{
  const auto &snapshot = registry.input_registry_snapshot;
  std::vector<std::string> names;
  if (!snapshot.empty() && !input_data_source_registry_t::read_names(snapshot.data(), uint32_t(snapshot.size()), names))
    return broken(filename, "has a damaged list of inputs");
  for (auto &name : names)
  {
    dataset_part_name_t part;
    out.emplace_back(parse_dataset_part_name(name, part) ? std::string(part.filename) : std::move(name));
  }
  std::ranges::sort(out);
  const auto duplicates = std::ranges::unique(out);
  out.erase(duplicates.begin(), duplicates.end());
  return {};
}

bool is_original_order(const dew_attribute_t &attribute)
{
  // Stored with its terminating zero counted.
  return std::string_view(attribute.name, strnlen(attribute.name, attribute.name_size)) == DEW_ATTRIBUTE_ORIGINAL_ORDER;
}

// What tells the attributes of one unit from another's: all but the width of the position, which is the
// unit's own affair.
std::string schema_of(const dew_attributes_t &attributes)
{
  std::string out;
  for (size_t i = 1; i < attributes.attributes.size(); i++)
  {
    const auto &a = attributes.attributes[i];
    out += fmt::format("{}:{}:{};", std::string_view(a.name, a.name_size), int(a.type), int(a.components));
  }
  return out;
}

// Cuts the octree into parts: the largest subtrees with no more than k_part_points in them. A part is a
// cell and not just a stretch of the curve because its minimum corner has to say where on the curve of
// another dataset, with another origin and scale, its points begin.
class partition_t
{
public:
  partition_t(input_dataset_t &dataset, dataset_file_t &file, tree_registry_t &registry, const blob_residency_t &residency)
    : _dataset(dataset)
    , _file(file)
    , _registry(registry)
    , _residency(residency)
    , _config_count(dataset.attributes.config_count())
  {
  }

  dew_error_t run()
  {
    if (_registry.locations.empty())
      return {};
    subtree_t all;
    auto error = visit_tree(_registry.root, all, 0);
    if (error.code == 0)
      flush(all);
    return error;
  }

private:
  struct leaf_t
  {
    dataset_part_t::run_t run;
    double min[3];
  };
  // What is below a node and not in a part yet: all of it, or nothing.
  struct subtree_t
  {
    std::vector<leaf_t> leaves;
    uint64_t point_count = 0;
    bool cut = false;
  };

  dew_error_t visit_tree(tree_id_t id, subtree_t &out, int depth) // NOLINT(*-no-recursion)
  {
    // A tree is five levels, and a position has 64 bits an axis.
    if (id.data >= _registry.locations.size() || depth > 14)
      return broken(_dataset.filename, "has a damaged octree");
    compression_result_t blob;
    if (auto error = _file.read_blob(_registry.locations[id.data], blob); error.code != 0)
      return error;
    tree_t tree;
    dew_error_t error;
    if (!tree_deserialize({blob.data, int(blob.size)}, tree, error))
      return broken(_dataset.filename, error.msg);
    if (tree.nodes[0].empty())
      return {};
    return visit(tree, 0, 0, out, depth);
  }

  dew_error_t visit(const tree_t &tree, int level, size_t skip, subtree_t &out, int depth) // NOLINT(*-no-recursion)
  {
    if (skip >= tree.nodes[level].size() || skip >= tree.data[level].size() || skip >= tree.skips[level].size())
      return broken(_dataset.filename, "has a damaged octree");
    if (auto error = take_points(tree, tree.data[level][skip], out); error.code != 0)
      return error;

    const uint8_t children = tree.nodes[level][skip];
    std::vector<subtree_t> below;
    size_t child = size_t(tree.skips[level][skip]);
    for (int i = 0; i < 8; i++)
    {
      if (!(children & (1 << i)))
        continue;
      auto &subtree = below.emplace_back();
      dew_error_t error;
      if (level < 4)
        error = visit(tree, level + 1, child, subtree, depth);
      else if (child < tree.sub_trees.size())
        error = visit_tree(tree.sub_trees[child], subtree, depth + 1);
      else
        error = broken(_dataset.filename, "has a damaged octree");
      if (error.code != 0)
        return error;
      child++;
    }
    for (auto &subtree : below)
    {
      out.point_count += subtree.point_count;
      out.cut = out.cut || subtree.cut;
    }
    out.cut = out.cut || out.point_count > k_part_points;
    for (auto &subtree : below)
    {
      if (out.cut)
        flush(subtree);
      else
        std::ranges::move(subtree.leaves, std::back_inserter(out.leaves));
    }
    return {};
  }

  // Only units of source points: a node above the leaves has a thinned copy of what is below it.
  dew_error_t take_points(const tree_t &tree, const points_collection_t &collection, subtree_t &out)
  {
    for (const auto &subset : collection.data)
    {
      if (!input_data_id_is_leaf(subset.input_id) || subset.count.data == 0)
        continue;
      if (!tree.storage_map.contains(subset.input_id))
        return broken(_dataset.filename, "has a damaged octree");
      auto [attributes_id, locations] = tree.storage_map.info(subset.input_id);
      if (attributes_id.data >= _config_count || locations.size() != _dataset.attributes.get(attributes_id).attributes.size())
        return broken(_dataset.filename, "has a damaged octree");
      for (const auto &location : locations)
      {
        const auto *entry = _residency.find(location.offset);
        if (entry && !_residency.has_local_bytes(*entry))
          return broken(_dataset.filename, "is the cache of a dataset in a bucket, and some of it is only there. Make a local copy of the bucket's with 'dew copy' and use that");
      }
      auto &leaf = out.leaves.emplace_back(leaf_t{{std::move(locations), attributes_id, subset.offset.data, subset.count.data}, {}});
      // The smallest cell that has all of the node's points.
      const auto mask = morton::morton_mask_create<uint64_t, 3>(morton::morton_lod(collection.min, collection.max));
      convert_morton_to_pos(_dataset.config.scale, _dataset.config.offset, morton::morton_and(collection.min, morton::morton_negate(mask)), leaf.min);
      out.point_count += subset.count.data;
    }
    return {};
  }

  // Units with other attributes make a part of their own: an input has one set of attributes, and a point
  // must not get one it did not have.
  void flush(subtree_t &subtree)
  {
    std::map<std::string, size_t> part_of;
    for (auto &leaf : subtree.leaves)
    {
      const auto [it, is_new] = part_of.try_emplace(schema_of(_dataset.attributes.get(leaf.run.attributes_id)), _dataset.parts.size());
      if (is_new)
      {
        auto &part = _dataset.parts.emplace_back();
        std::ranges::copy(leaf.min, part.min);
      }
      auto &part = _dataset.parts[it->second];
      for (int i = 0; i < 3; i++)
        part.min[i] = std::min(part.min[i], leaf.min[i]);
      part.point_count += leaf.run.count;
      _dataset.point_count += leaf.run.count;
      part.runs.push_back(std::move(leaf.run));
    }
    subtree.leaves.clear();
  }

  input_dataset_t &_dataset;
  dataset_file_t &_file;
  tree_registry_t &_registry;
  const blob_residency_t &_residency;
  const uint32_t _config_count;
};

dew_error_t load(const std::string &filename, input_dataset_t &out)
{
  dataset_file_t file;
  stored_index_t index;
  tree_registry_t registry;
  if (auto error = read_index(filename, file, index, registry); error.code != 0)
    return error;
  if (!is_finished(registry))
    return broken(filename, "is from a conversion that was not finished, or by a version that did not say. Convert its inputs again");
  out.filename = filename;
  out.fingerprint = index.fingerprint;
  out.config = registry.tree_config;
  out.file_size = file.size();
  if (auto error = sources_of(filename, registry, out.sources); error.code != 0)
    return error;
  std::unique_ptr<uint8_t[]> data;
  if (auto error = file.read_raw(index.attribute_configs, data); error.code != 0)
    return error;
  if (auto error = out.attributes.deserialize(data, index.attribute_configs.size); error.code != 0)
    return broken(filename, error.msg);
  blob_residency_t residency;
  if (index.extras.residency_table.size > 0)
  {
    if (auto error = file.read_raw(index.extras.residency_table, data); error.code != 0)
      return error;
    if (auto error = residency.deserialize(data.get(), index.extras.residency_table.size); error.code != 0)
      return broken(filename, error.msg);
  }
  if (auto error = partition_t(out, file, registry, residency).run(); error.code != 0)
    return error;
  if (out.point_count == 0)
    return broken(filename, "has no points");
  return {};
}

// ---- the parts' callbacks ------------------------------------------------------------------------

template <typename MORTON_T>
void decode(const uint8_t *data, uint32_t count, const morton::morton192_t &min, const tree_config_t &config, double *target)
{
  const auto *codes = reinterpret_cast<const MORTON_T *>(data);
  for (uint32_t i = 0; i < count; i++, target += 3)
  {
    morton::morton192_t world;
    convert_local_morton_to_world(codes[i], min, world);
    double position[3];
    convert_morton_to_pos(config.scale, config.offset, world, position);
    memcpy(target, position, sizeof(position));
  }
}

struct part_reader_t
{
  std::shared_ptr<input_dataset_t> dataset;
  const dataset_part_t *part = nullptr;
  dataset_file_t file;

  size_t next_run = 0;
  // The run that is being handed out.
  uint32_t given = 0;
  uint32_t count = 0;
  storage_header_t header;
  std::vector<compression_result_t> blobs;

  dew_error_t load_run()
  {
    const auto &run = part->runs[next_run];
    const auto &attributes = dataset->attributes.get(run.attributes_id).attributes;
    blobs.assign(run.locations.size(), {});
    for (size_t i = 0; i < run.locations.size(); i++)
    {
      if (is_original_order(attributes[i]))
        continue;
      if (auto error = file.read_blob(run.locations[i], blobs[i]); error.code != 0)
        return error;
    }
    dew_blob_t codes;
    dew_error_t error;
    if (!deserialize_points({blobs[0].data.get(), blobs[0].size}, header, codes, error))
      return broken(dataset->filename, error.msg);
    const uint64_t end = uint64_t(run.offset) + run.count;
    bool fits = end <= header.point_count && header.point_format.components == dew_components_1 && end * uint64_t(size_for_format(header.point_format.type)) <= codes.size;
    for (size_t i = 1; i < blobs.size(); i++)
      fits = fits && (is_original_order(attributes[i]) || end * uint64_t(size_for_format(attributes[i].type, attributes[i].components)) <= blobs[i].size);
    if (!fits)
      return broken(dataset->filename, "has fewer points in a node than it should");
    given = 0;
    count = run.count;
    next_run++;
    return {};
  }

  bool decode_positions(uint32_t from, uint32_t n, double *target) const
  {
    const auto *codes = blobs[0].data.get() + sizeof(storage_header_t) + size_t(from) * size_t(size_for_format(header.point_format.type));
    switch (header.point_format.type)
    {
    case dew_type_m32:
      decode<morton::morton32_t>(codes, n, header.morton_min, dataset->config, target);
      return true;
    case dew_type_m64:
      decode<morton::morton64_t>(codes, n, header.morton_min, dataset->config, target);
      return true;
    case dew_type_m128:
      decode<morton::morton128_t>(codes, n, header.morton_min, dataset->config, target);
      return true;
    case dew_type_m192:
      decode<morton::morton192_t>(codes, n, header.morton_min, dataset->config, target);
      return true;
    default:
      return false;
    }
  }
};

std::shared_ptr<input_dataset_t> open_part(const char *name, size_t name_size, const dataset_part_t *&part, dew_error_t **error)
{
  dew_error_t problem;
  std::shared_ptr<input_dataset_t> dataset;
  dataset_part_name_t parsed;
  if (!parse_dataset_part_name({name, name_size}, parsed))
    problem = {1, fmt::format("{}: a dataset is read by its parts, and this names none", std::string_view(name, name_size))};
  else
    dataset = open_input_dataset(std::string(parsed.filename), problem);
  if (dataset && (dataset->fingerprint != parsed.fingerprint || parsed.index >= dataset->parts.size()))
  {
    problem = broken(dataset->filename, "has changed since it was added");
    dataset.reset();
  }
  if (!dataset)
  {
    *error = new dew_error_t(std::move(problem));
    return {};
  }
  part = &dataset->parts[parsed.index];
  return dataset;
}

uint32_t point_size_of(input_dataset_t &dataset, const dataset_part_t &part)
{
  uint32_t size = 3 * sizeof(double);
  const auto &attributes = dataset.attributes.get(part.runs.front().attributes_id).attributes;
  for (size_t i = 1; i < attributes.size(); i++)
    size += uint32_t(size_for_format(attributes[i].type, attributes[i].components));
  return size;
}

dew_converter_file_pre_init_info_t part_pre_init(const char *name, size_t name_size, dew_error_t **error)
{
  dew_converter_file_pre_init_info_t ret = {};
  const dataset_part_t *part = nullptr;
  const auto dataset = open_part(name, name_size, part, error);
  if (!dataset)
    return ret;
  std::ranges::copy(part->min, ret.aabb_min);
  ret.found_aabb_min = 1;
  ret.approximate_point_count = part->point_count;
  ret.found_point_count = 1;
  ret.approximate_point_size_bytes = uint8_t(std::min(point_size_of(*dataset, *part), 255u));
  ret.input_file_size_bytes = uint64_t(double(dataset->file_size) * (double(part->point_count) / double(dataset->point_count)));
  std::fill_n(ret.scale, 3, dataset->config.scale);
  ret.found_scale = 1;
  return ret;
}

void part_init(const char *name, size_t name_size, dew_converter_header_t *header, dew_attributes_t *attributes, void **user_ptr, dew_error_t **error)
{
  auto reader = std::make_unique<part_reader_t>();
  reader->dataset = open_part(name, name_size, reader->part, error);
  if (!reader->dataset)
    return;
  if (auto problem = reader->file.open(reader->dataset->filename); problem.code != 0)
  {
    *error = new dew_error_t(std::move(problem));
    return;
  }
  header->point_count = reader->part->point_count;
  for (int i = 0; i < 3; i++)
  {
    // World coordinates, which the sorter rounds to the grid of the dataset they go into: on the same grid
    // that is the step they came from, on another the nearest.
    header->offset[i] = 0.0;
    header->scale[i] = 1.0;
    header->min[i] = std::numeric_limits<double>::lowest();
    header->max[i] = std::numeric_limits<double>::max();
  }
  dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_r64, dew_components_3);
  const auto &stored = reader->dataset->attributes.get(reader->part->runs.front().attributes_id).attributes;
  for (size_t i = 1; i < stored.size(); i++)
  {
    // The order in a chunk of a conversion that is long over.
    if (!is_original_order(stored[i]))
      dew_attributes_add_attribute(attributes, stored[i].name, stored[i].name_size, stored[i].type, stored[i].components);
  }
  *user_ptr = reader.release();
}

void part_convert_data(void *user_ptr, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t max_points_to_convert, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done,
                       dew_error_t **error)
{
  auto &reader = *static_cast<part_reader_t *>(user_ptr);
  uint32_t filled = 0;
  while (filled < max_points_to_convert)
  {
    if (reader.given == reader.count)
    {
      if (reader.next_run == reader.part->runs.size())
        break;
      if (auto problem = reader.load_run(); problem.code != 0)
      {
        *error = new dew_error_t(std::move(problem));
        return;
      }
    }
    const auto &run = reader.part->runs[reader.next_run - 1];
    const uint32_t from = run.offset + reader.given;
    const uint32_t n = std::min(max_points_to_convert - filled, reader.count - reader.given);
    if (!reader.decode_positions(from, n, static_cast<double *>(buffers[0].data) + size_t(filled) * 3))
    {
      *error = new dew_error_t(broken(reader.dataset->filename, "has positions of an unknown kind"));
      return;
    }
    const auto &attributes = reader.dataset->attributes.get(run.attributes_id).attributes;
    size_t buffer = 1;
    for (size_t i = 1; i < attributes.size(); i++)
    {
      if (is_original_order(attributes[i]))
        continue;
      const auto stride = size_t(size_for_format(attributes[i].type, attributes[i].components));
      memcpy(static_cast<uint8_t *>(buffers[buffer].data) + size_t(filled) * stride, reader.blobs[i].data.get() + size_t(from) * stride, size_t(n) * stride);
      buffer++;
    }
    reader.given += n;
    filled += n;
  }
  *points_read = filled;
  *done = reader.given == reader.count && reader.next_run == reader.part->runs.size() ? 1 : 0;
}

void part_destroy_user_ptr(void *user_ptr)
{
  delete static_cast<part_reader_t *>(user_ptr);
}

} // namespace

std::string input_dataset_t::part_name(size_t index) const
{
  return fmt::format("{}#{:016x}.{}", filename, fingerprint, index);
}

bool parse_dataset_part_name(std::string_view name, dataset_part_name_t &out)
{
  const auto mark = name.rfind('#');
  if (mark == std::string_view::npos || mark == 0 || name.size() < mark + 1 + 16 + 2 || name[mark + 17] != '.')
    return false;
  out.filename = name.substr(0, mark);
  const auto fingerprint = name.substr(mark + 1, 16);
  const auto index = name.substr(mark + 18);
  const auto read_fingerprint = std::from_chars(fingerprint.data(), fingerprint.data() + fingerprint.size(), out.fingerprint, 16);
  const auto read_index = std::from_chars(index.data(), index.data() + index.size(), out.index);
  return read_fingerprint.ec == std::errc() && read_fingerprint.ptr == fingerprint.data() + fingerprint.size() && read_index.ec == std::errc() && read_index.ptr == index.data() + index.size();
}

bool is_dataset_file(const std::string &filename)
{
  if (filename.size() >= 4)
  {
    std::string extension = filename.substr(filename.size() - 4);
    std::ranges::transform(extension, extension.begin(), [](char c) { return c >= 'A' && c <= 'Z' ? char(c - 'A' + 'a') : c; });
    if (extension == ".dew")
      return true;
  }
  std::ifstream file(path_of(filename), std::ios::binary);
  char start[4];
  return file.read(start, sizeof(start)) && (memcmp(start, "DEW", 4) == 0 || memcmp(start, "JLP", 4) == 0);
}

bool is_same_file(const std::string &a, const std::string &b)
{
  std::error_code error;
  return std::filesystem::equivalent(path_of(a), path_of(b), error) && !error;
}

dew_error_t read_dataset_origin(const std::string &filename, dataset_origin_t &out)
{
  dataset_file_t file;
  stored_index_t index;
  tree_registry_t registry;
  if (auto error = read_index(filename, file, index, registry); error.code != 0)
    return error;
  out.finished = is_finished(registry);
  out.fingerprint = index.fingerprint;
  return sources_of(filename, registry, out.sources);
}

std::shared_ptr<input_dataset_t> open_input_dataset(const std::string &filename, dew_error_t &error)
{
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<input_dataset_t>> open;
  // Held while the dataset is read, so that the parts of one that nobody has open do not all read it.
  std::unique_lock<std::mutex> lock(mutex);
  std::erase_if(open, [](const auto &entry) { return entry.second.expired(); });
  if (const auto it = open.find(filename); it != open.end())
  {
    if (auto dataset = it->second.lock())
      return dataset;
  }
  auto dataset = std::make_shared<input_dataset_t>();
  error = load(filename, *dataset);
  if (error.code != 0)
    return {};
  open[filename] = dataset;
  return dataset;
}

dew_converter_file_convert_callbacks_t dataset_part_callbacks()
{
  dew_converter_file_convert_callbacks_t ret;
  ret.pre_init = &part_pre_init;
  ret.init = &part_init;
  ret.convert_data = &part_convert_data;
  ret.destroy_user_ptr = &part_destroy_user_ptr;
  return ret;
}

} // namespace dew::converter
