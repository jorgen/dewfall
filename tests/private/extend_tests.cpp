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

// Adding points to a dataset that is finished: closed, sealed and complete.
//
// Two things are promised and tested here. What comes out is the dataset a conversion of all of the
// inputs would have made. And only what the new points change is written: the leaves that get points and
// the nodes above them, with the storage of what they replace going to the next that is written.
//
// Most of it is checked on the file itself, read with no converter or reader in between: snapshot_t is
// the committed state, and check() what has to hold in each of them.

#include <doctest/doctest.h>

#include "blob_manager.hpp"
#include "compressor.hpp"
#include "converter.hpp"
#include "dataset_types.hpp"
#include "decode.hpp"
#include "frustum.hpp"
#include "frustum_tree_walker.hpp"
#include "index_format.hpp"
#include "input_header.hpp"
#include "morton_tree_coordinate_transform.hpp"
#include "tree.hpp"

#include <dew/access/query.h>
#include <dew/converter/converter.h>
#include <dew/core/default_attribute_names.h>
#include <dew/core/format.h>

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

using namespace dew::core;

namespace
{

// ---- the input: a grid of points, described by its name ------------------------------------------

struct box_t
{
  int x, y, z;
  int nx, ny, nz;
  int step = 1;
  int seed = 0;
  bool extra = false; // has an attribute of its own
  bool fails = false; // the source gives an error when half of it is read

  [[nodiscard]] uint32_t count() const { return uint32_t(nx * ny * nz); }
  [[nodiscard]] std::array<int, 3> at(uint32_t i) const { return {x + int(i) % nx * step, y + int(i) / nx % ny * step, z + int(i) / (nx * ny) * step}; }
  [[nodiscard]] uint16_t intensity(uint32_t i) const { return uint16_t(i * 31u + uint32_t(seed) * 7919u + 1u); }
  [[nodiscard]] std::string name() const
  {
    char buffer[200];
    snprintf(buffer, sizeof(buffer), "%d %d %d %d %d %d %d %d %d %d", x, y, z, nx, ny, nz, step, seed, int(extra), int(fails));
    return buffer;
  }
  static box_t from(const char *name, size_t size)
  {
    box_t b{};
    int extra = 0, fails = 0;
    const std::string text(name, size);
    REQUIRE(sscanf(text.c_str(), "%d %d %d %d %d %d %d %d %d %d", &b.x, &b.y, &b.z, &b.nx, &b.ny, &b.nz, &b.step, &b.seed, &extra, &fails) == 10);
    b.extra = extra != 0;
    b.fails = fails != 0;
    return b;
  }
};

struct source_t
{
  box_t box;
  uint32_t emitted = 0;
};

// Called for each chunk a source is asked for, before it is read. For what has to happen in the middle.
std::function<void(const box_t &, uint32_t emitted)> g_on_chunk;

dew_converter_file_convert_callbacks_t box_callbacks()
{
  dew_converter_file_convert_callbacks_t callbacks{};
  callbacks.pre_init = [](const char *name, size_t size, dew_error_t **) {
    const auto box = box_t::from(name, size);
    dew_converter_file_pre_init_info_t info{};
    info.aabb_min[0] = box.x;
    info.aabb_min[1] = box.y;
    info.aabb_min[2] = box.z;
    info.found_aabb_min = 1;
    info.approximate_point_count = box.count();
    info.found_point_count = 1;
    info.approximate_point_size_bytes = 14;
    info.scale[0] = info.scale[1] = info.scale[2] = 1.0;
    info.found_scale = 1;
    return info;
  };
  callbacks.init = [](const char *name, size_t size, dew_converter_header_t *header, dew_attributes_t *attributes, void **user_ptr, dew_error_t **) {
    auto *source = new source_t{box_t::from(name, size)};
    const auto &box = source->box;
    header->point_count = box.count();
    const int from[3] = {box.x, box.y, box.z};
    const int n[3] = {box.nx, box.ny, box.nz};
    for (int i = 0; i < 3; i++)
    {
      header->offset[i] = 0.0;
      header->scale[i] = 1.0;
      header->min[i] = from[i];
      header->max[i] = from[i] + (n[i] - 1) * box.step;
    }
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_i32, dew_components_3);
    if (box.extra)
      dew_attributes_add_attribute(attributes, "extra", 5, dew_type_u8, dew_components_1);
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_INTENSITY, uint32_t(strlen(DEW_ATTRIBUTE_INTENSITY)), dew_type_u16, dew_components_1);
    *user_ptr = source;
  };
  callbacks.convert_data = [](void *user_ptr, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t max_points, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done, dew_error_t **error) {
    auto *source = static_cast<source_t *>(user_ptr);
    const auto &box = source->box;
    if (g_on_chunk)
      g_on_chunk(box, source->emitted);
    if (box.fails && source->emitted >= box.count() / 2)
    {
      *error = dew_error_create();
      dew_error_set_info(*error, 1, "broken on purpose", 17);
      return;
    }
    const uint32_t n = std::min(box.fails ? box.count() / 2 : box.count() - source->emitted, max_points);
    auto *xyz = static_cast<int32_t *>(buffers[0].data);
    auto *intensity = static_cast<uint16_t *>(buffers[box.extra ? 2 : 1].data);
    for (uint32_t i = 0; i < n; i++)
    {
      const auto p = box.at(source->emitted + i);
      std::copy(p.begin(), p.end(), xyz + size_t(i) * 3);
      intensity[i] = box.intensity(source->emitted + i);
      if (box.extra)
        static_cast<uint8_t *>(buffers[1].data)[i] = 77;
    }
    source->emitted += n;
    *points_read = n;
    *done = source->emitted >= box.count() ? 1 : 0;
  };
  callbacks.destroy_user_ptr = [](void *user_ptr) { delete static_cast<source_t *>(user_ptr); };
  return callbacks;
}

// ---- a converter ---------------------------------------------------------------------------------

constexpr uint32_t k_node_limit = 500;

struct messages_t
{
  std::mutex mutex;
  std::vector<std::string> errors;
  std::vector<std::string> warnings;
  std::function<void()> on_progress;

  [[nodiscard]] static bool contains(const std::vector<std::string> &messages, const char *text)
  {
    return std::ranges::any_of(messages, [text](const std::string &m) { return m.find(text) != std::string::npos; });
  }
};

struct session_t
{
  dew_converter_t *converter = nullptr;
  messages_t messages;

  explicit session_t(const std::string &path, dew_converter_open_file_semantics_t semantics = dew_open_file_semantics_open_existing, const std::string &destination = {})
  {
    dew_error_t *error = nullptr;
    converter = destination.empty() ? dew_converter_create(path.c_str(), path.size(), semantics, &error)
                                    : dew_converter_create_with_destination(path.c_str(), path.size(), destination.c_str(), destination.size(), nullptr, 0, semantics, &error);
    REQUIRE(converter != nullptr);
    dew_converter_set_file_converter_callbacks(converter, box_callbacks());
    dew_converter_runtime_callbacks_t callbacks{};
    callbacks.progress = [](void *user_ptr, float) {
      auto &m = *static_cast<messages_t *>(user_ptr);
      if (m.on_progress)
        m.on_progress();
    };
    callbacks.warning = [](void *user_ptr, const char *message) {
      auto &m = *static_cast<messages_t *>(user_ptr);
      std::unique_lock<std::mutex> lock(m.mutex);
      m.warnings.emplace_back(message);
    };
    callbacks.error = [](void *user_ptr, const dew_error_t *e) {
      auto &m = *static_cast<messages_t *>(user_ptr);
      int code = 0;
      const char *text = nullptr;
      size_t size = 0;
      dew_error_get_info(e, &code, &text, &size);
      std::unique_lock<std::mutex> lock(m.mutex);
      m.errors.emplace_back(text, size);
    };
    dew_converter_set_runtime_callbacks(converter, callbacks, &messages);
    if (semantics == dew_open_file_semantics_truncate)
    {
      dew_converter_set_node_point_limit(converter, k_node_limit);
      dew_converter_set_read_chunk_bytes(converter, 30 * 1024); // many chunks, each over many leaves
    }
  }
  ~session_t() { dew_converter_destroy(converter); }
  session_t(const session_t &) = delete;
  session_t &operator=(const session_t &) = delete;

  void add(const std::vector<box_t> &boxes)
  {
    std::vector<std::string> names;
    for (auto &box : boxes)
      names.push_back(box.name());
    std::vector<dew_converter_str_buffer> buffers;
    for (auto &name : names)
      buffers.push_back({name.c_str(), uint32_t(name.size())});
    dew_converter_add_data_file(converter, buffers.data(), uint32_t(buffers.size()));
  }
  bool add_and_wait(const std::vector<box_t> &boxes)
  {
    add(boxes);
    dew_converter_wait_idle(converter);
    return dew_converter_status(converter) == dew_conversion_status_completed;
  }
};

void convert(const std::string &path, const std::vector<box_t> &boxes)
{
  std::remove(path.c_str());
  session_t session(path, dew_open_file_semantics_truncate);
  REQUIRE(session.add_and_wait(boxes));
}

void extend(const std::string &path, const std::vector<box_t> &boxes)
{
  session_t session(path);
  const bool ok = session.add_and_wait(boxes);
  for (auto &error : session.messages.errors)
    MESSAGE(error);
  REQUIRE(ok);
}

// ---- what a reader gets --------------------------------------------------------------------------

using point_t = std::tuple<int, int, int, int>; // position and intensity

std::vector<point_t> points_of(const std::vector<box_t> &boxes)
{
  std::vector<point_t> out;
  for (auto &box : boxes)
  {
    for (uint32_t i = 0; i < box.count(); i++)
    {
      const auto p = box.at(i);
      out.emplace_back(p[0], p[1], p[2], box.intensity(i));
    }
  }
  std::ranges::sort(out);
  return out;
}

std::vector<point_t> query(const std::string &path, dew_lod_mode_t mode = dew_lod_full, int32_t lod = 0)
{
  dew_error_t *error = nullptr;
  auto *dataset = dew_dataset_create(path.c_str(), uint32_t(path.size()), nullptr, 0, nullptr, nullptr, &error);
  REQUIRE(dataset != nullptr);
  REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);
  const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY};
  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = -9999.0;
    spec.aabb_max[i] = 100000.0;
  }
  spec.lod_mode = mode;
  spec.lod = lod;
  spec.clip_mode = dew_clip_node;
  spec.attribute_names = attributes;
  spec.attribute_count = 1;
  spec.position_format = dew_position_r64_absolute;
  auto *request = dew_dataset_request_region(dataset, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  const double *positions = nullptr;
  const uint16_t *intensity = nullptr;
  for (uint32_t i = 0; i < result.buffer_count; i++)
  {
    if (strcmp(result.buffers[i].name, DEW_ATTRIBUTE_INTENSITY) == 0)
      intensity = static_cast<const uint16_t *>(result.buffers[i].data);
    else if (strcmp(result.buffers[i].name, DEW_ATTRIBUTE_XYZ) == 0)
      positions = static_cast<const double *>(result.buffers[i].data);
  }
  REQUIRE(positions != nullptr);
  REQUIRE(intensity != nullptr);
  std::vector<point_t> out;
  for (uint64_t i = 0; i < result.point_count; i++)
    out.emplace_back(int(std::lround(positions[i * 3])), int(std::lround(positions[i * 3 + 1])), int(std::lround(positions[i * 3 + 2])), int(intensity[i]));
  dew_request_release(request);
  dew_dataset_close(dataset);
  std::ranges::sort(out);
  return out;
}

bool has_attribute(const std::string &path, const char *attribute)
{
  dew_error_t *error = nullptr;
  auto *dataset = dew_dataset_create(path.c_str(), uint32_t(path.size()), nullptr, 0, nullptr, nullptr, &error);
  REQUIRE(dataset != nullptr);
  REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);
  bool found = false;
  for (uint32_t i = 0; i < dew_dataset_attribute_count(dataset); i++)
  {
    char name[64] = {};
    dew_dataset_get_attribute_name(dataset, i, name, sizeof(name));
    found = found || strcmp(name, attribute) == 0;
  }
  dew_dataset_close(dataset);
  return found;
}

// ---- the file itself -----------------------------------------------------------------------------

using range_t = std::pair<uint64_t, uint64_t>; // offset, end

bool overlaps(const range_t &a, const range_t &b)
{
  return a.first < b.second && b.first < a.second;
}

// Of two sorted lists of ranges, what of `a` is not in `b`.
std::vector<range_t> without(const std::vector<range_t> &a, const std::vector<range_t> &b)
{
  std::vector<range_t> out;
  for (auto [from, to] : a)
  {
    for (auto &r : b)
    {
      if (r.second <= from || r.first >= to)
        continue;
      if (r.first > from)
        out.emplace_back(from, r.first);
      from = r.second;
      if (from >= to)
        break;
    }
    if (from < to)
      out.emplace_back(from, to);
  }
  return out;
}

uint64_t bytes_in(const std::vector<range_t> &ranges)
{
  uint64_t n = 0;
  for (auto &r : ranges)
    n += r.second - r.first;
  return n;
}

struct node_key_t
{
  std::array<uint64_t, 3> min;
  int lod;
  auto operator<=>(const node_key_t &) const = default;
};

struct node_t
{
  bool interior;
  uint64_t point_count;
  uint32_t tree;
  std::vector<uint64_t> offsets; // of the node's blobs, all subsets
  bool left_out;
  dew::converter::node_id_t id;
  std::vector<node_key_t> children;
};

std::vector<uint8_t> read_file(const std::string &path)
{
  std::ifstream file(path, std::ios::binary);
  REQUIRE(file.good());
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

struct snapshot_t
{
  std::vector<uint8_t> bytes;
  tree_registry_t registry;
  std::map<node_key_t, node_t> nodes;
  std::vector<range_t> units;    // the blobs of every unit a tree refers to, sorted
  std::vector<range_t> metadata; // trees, registry and the rest
  std::vector<range_t> free;     // sorted
  uint64_t end = 0;              // what the allocator takes for the end of the file

  explicit snapshot_t(const std::string &path)
    : snapshot_t(read_file(path))
  {
  }
  explicit snapshot_t(std::vector<uint8_t> &&content)
    : bytes(std::move(content))
  {
    storage_location_t free_blobs, attributes, tree_registry, stats, perf;
    REQUIRE(bytes.size() > k_serialized_index_size);
    REQUIRE(deserialize_index(bytes.data(), k_serialized_index_size, free_blobs, attributes, tree_registry, stats, perf).code == 0);
    for (auto &location : {free_blobs, attributes, tree_registry, stats, perf})
      metadata.push_back(range_of(location));
    REQUIRE(tree_registry_deserialize(copy_unique(tree_registry), tree_registry.size, registry).code == 0);
    free_blob_manager_t manager;
    REQUIRE(manager.deserialize(copy_unique(free_blobs), free_blobs.size).code == 0);
    end = manager.get_file_size().data;
    // The pages with free space are only counted, so all of them are looked at.
    for (uint32_t page = 0; page <= end / free_blob_manager_t::FREE_BLOB_MANAGER_PAGE_SIZE && manager.get_pages_count(); page++)
    {
      REQUIRE(manager.get_pages_count() == 1); // these files are small
      for (size_t i = 0; i < manager.get_free_sections_count(); i++)
      {
        const auto section = manager.get_free_section(page, i);
        free.emplace_back(section.offset.data, section.offset.data + section.size.data);
      }
    }
    std::map<uint64_t, uint64_t> unique_units;
    for (uint32_t i = 0; i < uint32_t(registry.locations.size()); i++)
    {
      REQUIRE(registry.locations[i].size > 0);
      metadata.push_back(range_of(registry.locations[i]));
      registry.data[i] = std::make_unique<tree_t>();
      auto &tree = *registry.data[i];
      std::shared_ptr<uint8_t[]> buffer(copy_unique(registry.locations[i]).release());
      dew_error_t error;
      REQUIRE(tree_deserialize({buffer, int(registry.locations[i].size)}, tree, error));
      tree.storage_map.for_each([&](input_data_id_t, attributes_id_t, const std::vector<storage_location_t> &locations) {
        for (auto &location : locations)
          if (location.size)
            unique_units[location.offset] = location.offset + location.size;
      });
    }
    units.assign(unique_units.begin(), unique_units.end());
    std::ranges::sort(metadata);
    if (!registry.data.empty())
      walk(registry.root, 0, 0, registry.get(registry.root)->morton_min);
  }

  [[nodiscard]] std::vector<range_t> live() const
  {
    auto out = units;
    out.insert(out.end(), metadata.begin(), metadata.end());
    out.emplace_back(0, k_serialized_index_size);
    std::ranges::sort(out);
    return out;
  }

private:
  static range_t range_of(const storage_location_t &location) { return {location.offset, location.offset + location.size}; }
  [[nodiscard]] std::unique_ptr<uint8_t[]> copy_unique(const storage_location_t &location) const
  {
    REQUIRE(location.offset + location.size <= bytes.size());
    std::unique_ptr<uint8_t[]> out(new uint8_t[location.size]);
    memcpy(out.get(), bytes.data() + location.offset, location.size);
    return out;
  }
  void walk(tree_id_t tree_id, int level, uint32_t skip, const morton::morton192_t &min)
  {
    auto &tree = *registry.get(tree_id);
    const int lod = morton::morton_tree_level_to_lod(tree.magnitude, level);
    const uint8_t children = tree.nodes[level][skip];
    auto &collection = tree.data[level][skip];
    node_t node{children != 0, collection.point_count, tree_id.data, {}, points_left_out(collection), {tree_id, uint16_t(level), tree.node_ids[level][skip]}, {}};
    for (auto &subset : collection.data)
    {
      REQUIRE(tree.storage_map.contains(subset.input_id));
      for (auto &location : tree.storage_map.info(subset.input_id).second)
        node.offsets.push_back(location.offset);
    }
    std::ranges::sort(node.offsets);
    for (int i = 0; i < 8; i++)
    {
      auto child_min = min;
      morton::morton_set_child_mask(lod, uint8_t(i), child_min);
      if (children & (1 << i))
        node.children.push_back({{child_min.data[0], child_min.data[1], child_min.data[2]}, lod - 1});
    }
    // A tree's root and the parent's child it hangs from are different levels, so lod tells them apart.
    REQUIRE(nodes.emplace(node_key_t{{min.data[0], min.data[1], min.data[2]}, lod}, std::move(node)).second);
    uint32_t child_index = uint32_t(tree.skips[level][skip]);
    for (int i = 0; i < 8; i++)
    {
      if (!(children & (1 << i)))
        continue;
      auto child_min = min;
      morton::morton_set_child_mask(lod, uint8_t(i), child_min);
      if (level == 4)
        walk(tree.sub_trees[child_index], 0, 0, child_min);
      else
        walk(tree_id, level + 1, child_index, child_min);
      child_index++;
    }
  }
};

// The points of all leaves, read as a tree refers to them. The query above wants coarse levels to go down
// through, which a conversion that is not done has not.
std::vector<point_t> leaf_points(const snapshot_t &s)
{
  std::vector<point_t> out;
  const auto read = [&](const storage_location_t &location) {
    REQUIRE(location.offset + location.size <= s.bytes.size());
    std::vector<uint8_t> blob(s.bytes.begin() + int64_t(location.offset), s.bytes.begin() + int64_t(location.offset + location.size));
    if (!has_compression_magic(blob.data(), location.size))
      return blob;
    auto unpacked = decompress_any(blob.data(), location.size);
    REQUIRE(unpacked.error.code == 0);
    return std::vector<uint8_t>(unpacked.data.get(), unpacked.data.get() + unpacked.size);
  };
  for (auto &tree : s.registry.data)
  {
    for (int level = 0; level < 5; level++)
    {
      for (size_t i = 0; i < tree->nodes[level].size(); i++)
      {
        if (tree->nodes[level][i] != 0)
          continue;
        for (auto &subset : tree->data[level][i].data)
        {
          const auto locations = tree->storage_map.info(subset.input_id).second;
          REQUIRE(locations.size() == 2);
          auto points = read(locations[0]);
          const auto intensity = read(locations[1]);
          storage_header_t header;
          dew_blob_t codes;
          dew_error_t error;
          REQUIRE(deserialize_points({points.data(), uint32_t(points.size())}, header, codes, error));
          REQUIRE(uint64_t(subset.offset.data) + subset.count.data <= header.point_count);
          const uint32_t stride = uint32_t(size_for_format(header.point_format.type, header.point_format.components));
          std::vector<double> positions(size_t(subset.count.data) * 3);
          double origin[3];
          REQUIRE(dew::access::decode_positions(static_cast<const uint8_t *>(codes.data) + size_t(subset.offset.data) * stride, subset.count.data * stride, subset.count.data, header.point_format, header.morton_min,
                                                header.lod_span, s.registry.tree_config, dew::access::position_format_t::r64_absolute, positions.data(), positions.size() * sizeof(double), origin));
          for (uint32_t p = 0; p < subset.count.data; p++)
          {
            uint16_t value = 0;
            memcpy(&value, intensity.data() + (size_t(subset.offset.data) + p) * sizeof(value), sizeof(value));
            out.emplace_back(int(std::lround(positions[p * 3])), int(std::lround(positions[p * 3 + 1])), int(std::lround(positions[p * 3 + 2])), int(value));
          }
        }
      }
    }
  }
  std::ranges::sort(out);
  return out;
}

node_key_t root_of(const snapshot_t &s)
{
  const auto *root = s.registry.data[s.registry.root.data].get();
  return {{root->morton_min.data[0], root->morton_min.data[1], root->morton_min.data[2]}, morton::morton_magnitude_to_lod(root->magnitude)};
}

// The points drawn below a node, in place of it or on top.
uint64_t shown_below(const snapshot_t &s, const node_t &node) // NOLINT(*-no-recursion)
{
  uint64_t points = 0;
  for (auto &key : node.children)
  {
    const auto &child = s.nodes.at(key);
    points += child.left_out ? shown_below(s, child) : child.point_count;
  }
  return points;
}

// What has to hold in every committed state of a finished dataset.
void check(snapshot_t &s, bool sealed = true, uint32_t node_limit = k_node_limit)
{
  // Nothing lies on top of anything else, or in space that is free.
  const auto live = s.live();
  uint32_t bad = 0;
  for (size_t i = 1; i < live.size(); i++)
    bad += live[i].first < live[i - 1].second;
  for (auto &f : s.free)
    for (auto &l : live)
      bad += overlaps(f, l);
  CHECK(bad == 0);
  CHECK(live.back().second <= s.end);

  // Every node has points, or is a near copy that was left out. Leaves are in units of their own and within the limit.
  CHECK(!s.nodes.at(root_of(s)).left_out);
  uint32_t kept_copies = 0, empty = 0, shared = 0, over = 0;
  for (auto &[key, node] : s.nodes)
  {
    empty += node.point_count == 0 && !(node.left_out && node.interior && s.registry.has_left_out_nodes);
    const uint64_t percent = s.registry.tree_config.lod_leave_out_percent;
    // The root is kept whatever it is, and so is one that was the root before the dataset grew.
    if (node.interior && percent != 0 && key.lod % 5 != 4)
      kept_copies += node.point_count * 100 > shown_below(s, node) * percent;
    over += !node.interior && node.point_count > node_limit;
  }
  std::map<uint64_t, uint32_t> leaf_units;
  for (auto &tree : s.registry.data)
  {
    std::map<uint64_t, uint32_t> references;
    for (int level = 0; level < 5; level++)
    {
      for (size_t i = 0; i < tree->nodes[level].size(); i++)
      {
        auto &collection = tree->data[level][i];
        shared += tree->nodes[level][i] == 0 && !leaf_is_collapsed_shape(s.registry, collection);
        for (auto &subset : collection.data)
        {
          uint64_t id = 0;
          memcpy(&id, &subset.input_id, sizeof(id));
          references[id]++;
        }
      }
    }
    // The map holds what the nodes use, counted as often as they do, and nothing else.
    uint32_t wrong_counts = 0;
    tree->storage_map.for_each([&](input_data_id_t id, attributes_id_t, const std::vector<storage_location_t> &) {
      uint64_t key = 0;
      memcpy(&key, &id, sizeof(key));
      wrong_counts += references[key] != tree->storage_map.ref_count(id);
    });
    CHECK(wrong_counts == 0);
  }
  CHECK(empty == 0);
  CHECK(kept_copies == 0);
  CHECK(over == 0);
  if (sealed)
  {
    CHECK(shared == 0);
    CHECK(std::ranges::all_of(s.registry.tree_state, [](uint8_t state) { return state == uint8_t(tree_state_t::final); }));
  }
  uint32_t wrong_trees = 0;
  for (auto &[id, refs] : s.registry.chunk_tree_refs)
  {
    uint32_t trees = 0;
    for (auto &tree : s.registry.data)
      trees += tree->storage_map.contains(id);
    wrong_trees += trees != refs.tree_count;
  }
  CHECK(wrong_trees == 0);
}

bool is_finished(const snapshot_t &s)
{
  morton::morton192_t everything;
  memset(&everything, 0xff, sizeof(everything));
  return !(s.registry.lod_watermark < everything);
}

// The same nodes with as many points in each, coarse ones too: the tree does not tell how it came to be.
// `kept` is a node that may have points in `a` though it is left out in `b`: it was the root once.
void check_same_shape(const snapshot_t &a, const snapshot_t &b, const std::set<node_key_t> &kept = {})
{
  CHECK(a.nodes.size() == b.nodes.size());
  uint32_t different = 0;
  for (auto &[key, node] : a.nodes)
  {
    const auto other = b.nodes.find(key);
    if (other != b.nodes.end() && other->second.left_out && node.point_count > 0 && kept.contains(key))
      continue;
    different += other == b.nodes.end() || other->second.interior != node.interior || other->second.left_out != node.left_out || other->second.point_count != node.point_count;
  }
  CHECK(different == 0);
}

bool gets_points(const node_key_t &key, const snapshot_t &s, const std::vector<box_t> &boxes)
{
  morton::morton192_t min;
  std::copy(key.min.begin(), key.min.end(), min.data);
  const auto max = morton::create_max(key.lod, min);
  const auto &config = s.registry.tree_config;
  for (auto &box : boxes)
  {
    for (uint32_t i = 0; i < box.count(); i++)
    {
      const auto p = box.at(i);
      const double pos[3] = {double(p[0]), double(p[1]), double(p[2])};
      morton::morton192_t code;
      convert_pos_to_morton(config.scale, config.offset, pos, code);
      if (!(code < min) && !(max < code))
        return true;
    }
  }
  return false;
}

// Only the nodes that got points were written again, and all of them were.
void check_only_changed_were_written(const snapshot_t &before, const snapshot_t &after, const std::vector<box_t> &added)
{
  uint32_t kept = 0, rewritten = 0, moved_for_nothing = 0, left_stale = 0;
  std::vector<bool> tree_touched(before.registry.locations.size());
  for (auto &[key, node] : before.nodes)
  {
    const bool touched = gets_points(key, before, added);
    if (touched)
      tree_touched[node.tree] = true;
    const auto now = after.nodes.find(key);
    REQUIRE(now != after.nodes.end());
    const bool same = now->second.offsets == node.offsets && now->second.point_count == node.point_count;
    (touched ? rewritten : kept)++;
    moved_for_nothing += !touched && !same;
    left_stale += touched && now->second.offsets == node.offsets && !(node.left_out && now->second.left_out);
  }
  uint32_t trees_kept = 0;
  for (size_t i = 0; i < tree_touched.size(); i++)
  {
    if (tree_touched[i])
      continue;
    trees_kept++;
    CHECK(before.registry.locations[i].offset == after.registry.locations[i].offset);
  }
  MESSAGE("nodes kept ", kept, ", written again ", rewritten, "; trees kept ", trees_kept, " of ", tree_touched.size());
  CHECK(moved_for_nothing == 0);
  CHECK(left_stale == 0);
  CHECK(kept > 0);
  CHECK(rewritten > 0);
}

const box_t k_town{0, 0, 0, 64, 64, 8, 1, 1};
const box_t k_far_town{3000, 0, 0, 64, 64, 8, 1, 2};
const box_t k_corner{10, 10, 2, 12, 12, 4, 1, 3};     // on top of points of k_town
const box_t k_corner_again{8, 12, 1, 14, 9, 6, 1, 4}; // on top of both

} // namespace

TEST_CASE("extend: a sealed dataset takes more points, and only the changed nodes are written")
{
  const std::string path = "extend_overlap.dew", scratch = "extend_overlap_scratch.dew";
  convert(path, {k_town, k_far_town});
  snapshot_t before(path);
  check(before);
  REQUIRE(before.registry.data.size() > 3);

  extend(path, {k_corner});
  snapshot_t after(path);
  check(after);
  check_only_changed_were_written(before, after, {k_corner});
  CHECK(query(path) == points_of({k_town, k_far_town, k_corner}));

  convert(scratch, {k_town, k_far_town, k_corner});
  snapshot_t from_scratch(scratch);
  check_same_shape(after, from_scratch);

  // The coarse levels have the new points in them, not only the leaves.
  const auto corner = points_of({k_corner});
  const auto coarse = query(path, dew_lod_level, 2);
  CHECK(coarse.size() < points_of({k_town, k_far_town, k_corner}).size());
  CHECK(std::ranges::any_of(coarse, [&](const point_t &p) { return std::ranges::binary_search(corner, p); }));

  std::remove(path.c_str());
  std::remove(scratch.c_str());
}

TEST_CASE("extend: again and again, closed in between or not")
{
  const std::string path = "extend_twice.dew", scratch = "extend_twice_scratch.dew";
  const std::vector<box_t> all = {k_town, k_far_town, k_corner, k_corner_again, {3010, 5, 3, 20, 20, 3, 1, 5}, {30, 30, 0, 9, 9, 9, 2, 6}};
  convert(scratch, all);
  snapshot_t from_scratch(scratch);

  SUBCASE("closed in between")
  {
    convert(path, {all[0], all[1]});
    for (size_t i = 2; i < all.size(); i++)
    {
      extend(path, {all[i]});
      snapshot_t s(path);
      check(s);
    }
  }
  SUBCASE("in the session that converted, one after the other")
  {
    std::remove(path.c_str());
    session_t session(path, dew_open_file_semantics_truncate);
    REQUIRE(session.add_and_wait({all[0], all[1]}));
    for (size_t i = 2; i < all.size(); i++)
    {
      REQUIRE(session.add_and_wait({all[i]}));
      snapshot_t s(path);
      check(s);
    }
  }
  SUBCASE("in one session without waiting")
  {
    std::remove(path.c_str());
    session_t session(path, dew_open_file_semantics_truncate);
    REQUIRE(session.add_and_wait({all[0], all[1]}));
    for (size_t i = 2; i < all.size(); i++)
    {
      session.add({all[i]});
      // Some come while the pass of the one before is running.
      std::this_thread::sleep_for(std::chrono::milliseconds(15 * i));
    }
    dew_converter_wait_idle(session.converter);
    REQUIRE(dew_converter_status(session.converter) == dew_conversion_status_completed);
  }
  snapshot_t s(path);
  check(s);
  check_same_shape(s, from_scratch);
  CHECK(query(path) == points_of(all));
  std::remove(path.c_str());
  std::remove(scratch.c_str());
}

TEST_CASE("extend: points outside of the old root")
{
  const std::string path = "extend_outside.dew", scratch = "extend_outside_scratch.dew";
  convert(path, {k_town});
  const auto old_root = snapshot_t(path).registry.root.data;
  const box_t above{60000, 50000, 40000, 40, 40, 4, 1, 7};
  const box_t below{-9000, -8000, -20, 40, 40, 4, 1, 8};
  std::set<node_key_t> roots;
  for (auto &box : {above, below})
  {
    snapshot_t before(path);
    roots.insert(root_of(before));
    extend(path, {box});
    snapshot_t after(path);
    check(after);
    // The old nodes are all still there, with none of them in the way of the new points.
    uint32_t moved = 0;
    for (auto &[key, node] : before.nodes)
    {
      const auto now = after.nodes.find(key);
      REQUIRE(now != after.nodes.end());
      moved += now->second.offsets != node.offsets && !gets_points(key, before, {box});
    }
    CHECK(moved == 0);
  }
  snapshot_t after(path);
  CHECK(after.registry.root.data != old_root);
  CHECK(query(path) == points_of({k_town, above, below}));
  convert(scratch, {k_town, above, below});
  check_same_shape(after, snapshot_t(scratch), roots);
  std::remove(path.c_str());
  std::remove(scratch.c_str());
}

TEST_CASE("extend: a finished dataset stays mutable if it was")
{
  const std::string path = "extend_mutable.dew";
  std::remove(path.c_str());
  {
    session_t session(path, dew_open_file_semantics_truncate);
    dew_converter_set_mutable(session.converter, 1);
    REQUIRE(session.add_and_wait({k_town, k_far_town}));
  }
  snapshot_t before(path);
  extend(path, {k_corner});
  snapshot_t after(path);
  check(after, /*sealed=*/false);
  check_only_changed_were_written(before, after, {k_corner});
  CHECK(std::ranges::all_of(after.registry.tree_state, [](uint8_t state) { return state == uint8_t(tree_state_t::building); }));
  {
    session_t session(path);
    dew_converter_finalize(session.converter);
  }
  extend(path, {k_corner_again});
  snapshot_t sealed(path);
  check(sealed);
  CHECK(query(path) == points_of({k_town, k_far_town, k_corner, k_corner_again}));
  std::remove(path.c_str());
}

TEST_CASE("extend: what is added is all of it or nothing")
{
  const std::string path = "extend_fails.dew";
  convert(path, {k_town, k_far_town});
  const auto before = read_file(path);
  box_t broken{20, 20, 0, 40, 40, 5, 1, 9};
  broken.fails = true;
  {
    session_t session(path);
    CHECK(!session.add_and_wait({k_corner, broken, k_corner_again}));
    CHECK(messages_t::contains(session.messages.errors, "broken on purpose"));
    CHECK(messages_t::contains(session.messages.errors, "Nothing was added"));
    // And the converter does not go on from a state that is not the dataset's.
    session.add_and_wait({k_corner});
    CHECK(messages_t::contains(session.messages.errors, "Open it again"));
  }
  snapshot_t after(path);
  check(after);
  CHECK(memcmp(before.data(), after.bytes.data(), k_serialized_index_size) == 0);
  CHECK(query(path) == points_of({k_town, k_far_town}));

  extend(path, {k_corner});
  snapshot_t extended(path);
  check(extended);
  CHECK(query(path) == points_of({k_town, k_far_town, k_corner}));
  std::remove(path.c_str());
}

TEST_CASE("extend: a tree that cannot be read stops it, and the dataset is left alone")
{
  const std::string path = "extend_unreadable.dew";
  convert(path, {k_town, k_far_town});
  const auto live = snapshot_t(path).live();
  uint32_t failed = 0;
  {
    snapshot_t s(path);
    // The tree of a leaf the points go to, which is not the root: that one is read when the file is opened.
    for (auto &[key, node] : s.nodes)
    {
      if (node.interior || node.tree == s.registry.root.data || !gets_points(key, s, {k_corner}))
        continue;
      std::fstream file(path, std::ios::binary | std::ios::in | std::ios::out);
      const std::string garbage(s.registry.locations[node.tree].size, '\xff');
      file.seekp(std::streamoff(s.registry.locations[node.tree].offset));
      file.write(garbage.data(), std::streamsize(garbage.size()));
      failed++;
      break;
    }
  }
  REQUIRE(failed == 1);
  const auto damaged = read_file(path);
  {
    session_t session(path);
    CHECK(!session.add_and_wait({k_corner}));
    CHECK(!session.messages.errors.empty());
  }
  const auto after = read_file(path);
  uint32_t touched = 0;
  for (auto &[from, to] : live) // the index is one of them
    touched += to > after.size() || memcmp(damaged.data() + from, after.data() + from, to - from) != 0;
  CHECK(touched == 0);
  std::remove(path.c_str());
}

TEST_CASE("extend: attributes that are not what they should be stop it, and the dataset is left alone")
{
  // What is in their place can be unpacked, to two values. Every node has it, for the new points come on
  // top of a few of them.
  // The other way round, with the positions like that, there is nothing to make the coarse nodes of.
  size_t attribute = 0;
  const char *told = nullptr;
  SUBCASE("intensity")
  {
    attribute = 1;
    told = "fewer values than there are points";
  }
  SUBCASE("position")
  {
    attribute = 0;
    told = "are damaged";
  }
  const std::string path = "extend_short_attribute.dew";
  convert(path, {k_town, k_far_town});
  uint32_t overwritten = 0;
  {
    const snapshot_t s(path);
    std::fstream file(path, std::ios::binary | std::ios::in | std::ios::out);
    for (auto &tree : s.registry.data)
    {
      tree->storage_map.for_each([&](input_data_id_t, attributes_id_t, const std::vector<storage_location_t> &locations) {
        const compression_header_t two_values{{'P', 'C', 'M', 1}, compression_method_t::constant, 2, 1, 0, 4, 2};
        const uint16_t value = 7;
        REQUIRE(locations[attribute].size >= sizeof(two_values) + sizeof(value));
        file.seekp(std::streamoff(locations[attribute].offset));
        file.write(reinterpret_cast<const char *>(&two_values), sizeof(two_values));
        file.write(reinterpret_cast<const char *>(&value), sizeof(value));
        overwritten++;
      });
    }
  }
  REQUIRE(overwritten > 0);
  const auto damaged = read_file(path);
  {
    session_t session(path);
    CHECK(!session.add_and_wait({k_corner}));
    CHECK(messages_t::contains(session.messages.errors, told));
  }
  const auto after = read_file(path);
  REQUIRE(after.size() >= k_serialized_index_size);
  CHECK(memcmp(after.data(), damaged.data(), k_serialized_index_size) == 0);
  std::remove(path.c_str());
}

TEST_CASE("extend: the old dataset is readable until the new one is committed")
{
  const std::string path = "extend_interrupted.dew", torn = "extend_interrupted_torn.dew";
  convert(path, {k_town, k_far_town});
  extend(path, {k_corner}); // so that there is free space, which is what could be mistaken for more
  const snapshot_t before(path);
  REQUIRE(!before.free.empty());
  const auto live = before.live();

  // After every unit that is written, for as long as the index is the old one, nothing the old index leads
  // to is touched. That is every state a crash can leave behind.
  uint32_t looked = 0, touched = 0;
  std::vector<uint8_t> last;
  {
    session_t session(path);
    session.messages.on_progress = [&]() {
      auto now = read_file(path);
      if (memcmp(now.data(), before.bytes.data(), k_serialized_index_size) != 0)
        return;
      looked++;
      for (auto &[from, to] : live)
        touched += memcmp(now.data() + from, before.bytes.data() + from, to - from) != 0;
      last = std::move(now);
    };
    REQUIRE(session.add_and_wait({k_corner_again}));
  }
  MESSAGE("looked ", looked, " times");
  CHECK(looked > 5);
  CHECK(touched == 0);

  // The last of them, opened: the old dataset, which can be added to as if nothing had happened.
  {
    std::ofstream file(torn, std::ios::binary);
    file.write(reinterpret_cast<const char *>(last.data()), std::streamsize(last.size()));
  }
  CHECK(query(torn) == points_of({k_town, k_far_town, k_corner}));
  extend(torn, {k_corner_again});
  snapshot_t after(torn);
  check(after);
  CHECK(query(torn) == points_of({k_town, k_far_town, k_corner, k_corner_again}));
  check_same_shape(after, snapshot_t(path));
  std::remove(path.c_str());
  std::remove(torn.c_str());
}

TEST_CASE("convert: interrupted in the last pass, with every input in the trees")
{
  const std::string path = "convert_interrupted.dew", torn = "convert_interrupted_torn.dew";
  const box_t large{0, 0, 0, 160, 160, 8, 1, 1};
  const std::vector<box_t> all = {large, k_far_town};
  uint64_t point_count = 0;
  for (auto &box : all)
    point_count += box.count();

  // The far town is read once the first pass has begun, so that what this commits has all of the points and
  // is not finished. Whether it is in the trees in time is up to the threads.
  std::vector<uint8_t> interrupted;
  for (int attempt = 0; attempt < 20 && interrupted.empty(); attempt++)
  {
    std::remove(path.c_str());
    session_t session(path, dew_open_file_semantics_truncate);
    auto &in_a_pass = session.converter->processor.perf_stats().lod_phase;
    g_on_chunk = [&](const box_t &box, uint32_t) {
      for (int i = 0; box.x == k_far_town.x && !in_a_pass && i < 5000; i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    std::vector<uint8_t> last_index;
    session.messages.on_progress = [&]() {
      std::vector<uint8_t> index(k_serialized_index_size);
      std::ifstream file(path, std::ios::binary);
      if (!interrupted.empty() || !file.read(reinterpret_cast<char *>(index.data()), std::streamsize(index.size())) || index == last_index)
        return;
      last_index = index;
      storage_location_t free_blobs, attributes, tree_registry, stats, perf;
      if (deserialize_index(index.data(), k_serialized_index_size, free_blobs, attributes, tree_registry, stats, perf).code != 0)
        return;
      snapshot_t now(path);
      uint64_t in_leaves = 0;
      for (auto &[key, node] : now.nodes)
        in_leaves += node.interior ? 0 : node.point_count;
      if (in_leaves == point_count && !is_finished(now))
        interrupted = std::move(now.bytes);
    };
    const bool ok = session.add_and_wait(all);
    g_on_chunk = {};
    REQUIRE(ok);
  }
  REQUIRE(!interrupted.empty());
  {
    std::ofstream file(torn, std::ios::binary);
    file.write(reinterpret_cast<const char *>(interrupted.data()), std::streamsize(interrupted.size()));
  }

  // Done again as it was asked for the first time.
  {
    session_t session(torn);
    REQUIRE(session.add_and_wait(all));
  }
  snapshot_t after(torn);
  check(after);
  CHECK(is_finished(after));
  CHECK(leaf_points(after) == points_of(all));
  CHECK(query(torn) == points_of(all));
  check_same_shape(after, snapshot_t(path));
  std::remove(path.c_str());
  std::remove(torn.c_str());
}

namespace
{

const box_t k_wide{0, 0, 0, 90, 90, 6, 25, 5};

void convert_leaving_out(const std::string &path, const std::vector<box_t> &boxes, uint8_t percent)
{
  std::remove(path.c_str());
  session_t session(path, dew_open_file_semantics_truncate);
  dew_converter_set_lod_leave_out(session.converter, percent);
  REQUIRE(session.add_and_wait(boxes));
}

uint32_t count_left_out(const snapshot_t &s)
{
  return uint32_t(std::ranges::count_if(s.nodes, [](auto &n) { return n.second.left_out; }));
}

// The first word of the registry, which says who can read it.
std::string registry_format(const snapshot_t &s)
{
  storage_location_t free_blobs, attributes, tree_registry, stats, perf;
  REQUIRE(deserialize_index(s.bytes.data(), k_serialized_index_size, free_blobs, attributes, tree_registry, stats, perf).code == 0);
  return {reinterpret_cast<const char *>(s.bytes.data()) + tree_registry.offset, 4};
}

std::set<std::array<int, 3>> cells_of(const std::vector<point_t> &points, int edge)
{
  std::set<std::array<int, 3>> out;
  for (auto &[x, y, z, intensity] : points)
    out.insert({x / edge, y / edge, z / edge});
  return out;
}

} // namespace

TEST_CASE("left out: no point is lost, and only near copies go")
{
  const std::string path = "left_out.dew", all_levels = "left_out_all_levels.dew";
  const std::vector<box_t> boxes = {k_wide, k_town, k_far_town};
  convert(path, boxes);
  convert_leaving_out(all_levels, boxes, 0);
  snapshot_t s(path), all(all_levels);
  check(s);
  check(all);
  MESSAGE(count_left_out(s), " of ", s.nodes.size(), " nodes left out, ", bytes_in(all.units), " -> ", bytes_in(s.units), " bytes");
  CHECK(count_left_out(s) > 0);
  CHECK(count_left_out(all) == 0);
  CHECK(bytes_in(s.units) < bytes_in(all.units));
  CHECK(registry_format(s) == "TRG5");
  CHECK(registry_format(all) == "TRG4"); // as before, for every reader
  CHECK(leaf_points(s) == points_of(boxes));
  CHECK(query(path) == points_of(boxes));
  CHECK(query(all_levels) == points_of(boxes));

  // The same leaves, and nothing with children left out of its place in the tree.
  REQUIRE(s.nodes.size() == all.nodes.size());
  for (auto &[key, node] : s.nodes)
  {
    const auto &other = all.nodes.at(key);
    CHECK(node.interior == other.interior);
    if (!node.interior)
      CHECK(node.point_count == other.point_count);
  }

  // A coarse query is answered wherever there are points, at every level, and in no more than twice the points.
  uint32_t below_left_out = 0;
  for (int lod = 0; lod < 14; lod++)
  {
    CAPTURE(lod);
    const auto coarse = query(path, dew_lod_level, lod);
    const auto coarse_all = query(all_levels, dew_lod_level, lod);
    CHECK(coarse.size() < 2 * coarse_all.size() + 1);
    below_left_out += coarse.size() > coarse_all.size();
    const auto expected = points_of(boxes);
    CHECK(std::ranges::all_of(coarse, [&](const point_t &p) { return std::ranges::binary_search(expected, p); }));
    CHECK(cells_of(coarse, 128) == cells_of(coarse_all, 128));
  }
  CHECK(below_left_out > 0);
  std::remove(path.c_str());
  std::remove(all_levels.c_str());
}

TEST_CASE("left out: adding to a dataset makes only the nodes above the new points again")
{
  const std::string path = "left_out_extend.dew";
  convert(path, {k_wide, k_far_town});
  snapshot_t before(path);
  REQUIRE(count_left_out(before) > 4);
  const box_t added{30, 30, 1, 10, 10, 3, 1, 6};
  uint32_t above = 0, left_out_above = 0, left_out_elsewhere = 0;
  for (auto &[key, node] : before.nodes)
  {
    const bool touched = node.interior && gets_points(key, before, {added});
    left_out_above += touched && node.left_out;
    left_out_elsewhere += !touched && node.left_out;
  }
  REQUIRE(left_out_above > 0);
  REQUIRE(left_out_elsewhere > 0);

  uint64_t made = 0;
  {
    session_t session(path);
    REQUIRE(session.add_and_wait({added}));
    made = session.converter->processor.perf_stats().lod_workers;
  }
  snapshot_t after(path);
  check(after);
  for (auto &[key, node] : after.nodes)
    above += node.interior && gets_points(key, after, {added});
  CHECK(made == above);
  check_only_changed_were_written(before, after, {added});
  CHECK(query(path) == points_of({k_wide, k_far_town, added}));

  // Beside it all, so that the root changes and what is above is sampled through what an earlier session left out.
  const box_t beyond{9000, 9000, 0, 40, 40, 3, 20, 7};
  extend(path, {beyond});
  snapshot_t grown(path);
  check(grown);
  CHECK(query(path) == points_of({k_wide, k_far_town, added, beyond}));
  CHECK(cells_of(query(path, dew_lod_level, 30), 4096) == cells_of(points_of({k_wide, k_far_town, added, beyond}), 4096));
  std::remove(path.c_str());
}

TEST_CASE("left out: a dataset that has every level keeps to it when it is added to")
{
  const std::string path = "left_out_old.dew";
  convert_leaving_out(path, {k_wide}, 0);
  extend(path, {k_town});
  snapshot_t after(path);
  check(after);
  CHECK(count_left_out(after) == 0);
  CHECK(registry_format(after) == "TRG4");
  CHECK(query(path) == points_of({k_wide, k_town}));
  std::remove(path.c_str());
}

TEST_CASE("left out: what is drawn has no hole in it, from near and from far")
{
  using namespace dew::converter;
  const std::string path = "left_out_walk.dew";
  convert(path, {k_wide, k_town, k_far_town});
  snapshot_t s(path);
  REQUIRE(count_left_out(s) > 0);
  std::map<uint64_t, const node_t *> by_id;
  const auto id_of = [](const node_id_t &id) {
    uint64_t out = 0;
    memcpy(&out, &id, sizeof(out));
    return out;
  };
  for (auto &[key, node] : s.nodes)
    by_id[id_of(node.id)] = &node;

  session_t session(path);
  auto &processor = session.converter->processor;
  uint32_t opened = 0;
  for (double distance : {200000.0, 20000.0, 5000.0, 1500.0, 300.0})
  {
    CAPTURE(distance);
    lod_params_t params{};
    params.camera_position = {1100.0, 1100.0 - distance, distance};
    params.projection = glm::perspective(1.0, 1.0, 0.1, 1000000.0);
    params.screen_fraction_threshold = 0.3;
    const auto view = params.projection * glm::lookAt(params.camera_position, glm::dvec3(1100.0, 1100.0, 0.0), glm::dvec3(0.0, 0.0, 1.0));
    std::unique_ptr<frustum_tree_walker_t> walker;
    for (int i = 0; i < 2000; i++)
    {
      walker = std::make_unique<frustum_tree_walker_t>(view, params, std::vector<std::string>{DEW_ATTRIBUTE_XYZ, DEW_ATTRIBUTE_INTENSITY});
      processor.walk_tree(*walker);
      if (walker->m_trees_requested == 0 && !walker->m_new_nodes.point_subsets.empty())
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(walker->m_trees_requested == 0);
    std::set<uint64_t> drawn;
    for (auto &node : walker->m_new_nodes.point_subsets)
      drawn.insert(id_of(node.node));
    uint32_t wrong_parent = 0, holes = 0;
    for (auto &node : walker->m_new_nodes.point_subsets)
      wrong_parent += node.parent.level != UINT16_MAX && !drawn.contains(id_of(node.parent));
    dew::render::frustum_t frustum;
    frustum.update(view);
    const auto in_view = [&](const node_t &node) {
      const auto key = std::ranges::find_if(s.nodes, [&](auto &n) { return &n.second == &node; })->first;
      morton::morton192_t min;
      std::copy(key.min.begin(), key.min.end(), min.data);
      double from[3], to[3];
      convert_morton_to_pos(s.registry.tree_config.scale, s.registry.tree_config.offset, min, from);
      convert_morton_to_pos(s.registry.tree_config.scale, s.registry.tree_config.offset, morton::create_max(key.lod, min), to);
      return frustum.test_aabb({from[0], from[1], from[2]}, {to[0], to[1], to[2]}) != dew::render::frustum_intersection_t::outside;
    };
    // Below a node that was gone into, every child is drawn, or is left out and, if it is in view, has all of its own drawn.
    const std::function<bool(const node_t &)> is_drawn = [&](const node_t &node) {
      if (!node.left_out)
        return drawn.contains(id_of(node.id));
      if (!in_view(node))
        return true;
      opened++;
      return std::ranges::all_of(node.children, [&](const node_key_t &child) { return is_drawn(s.nodes.at(child)); });
    };
    for (auto &[parent, child] : walker->m_new_nodes.parent_child_edges)
      holes += !is_drawn(*by_id.at(id_of(child)));
    CHECK(wrong_parent == 0);
    CHECK(holes == 0);
    MESSAGE("from ", distance, " away ", drawn.size(), " nodes");
  }
  CHECK(opened > 0);
  std::remove(path.c_str());
}

TEST_CASE("extend: the storage of replaced nodes is used for new ones")
{
  const std::string path = "extend_reuse.dew";
  convert(path, {k_town, k_far_town});
  const snapshot_t first(path);

  std::unique_ptr<session_t> open;
  const auto add = [&](const box_t &box, bool same_session) {
    if (!open || !same_session)
    {
      open.reset();
      open = std::make_unique<session_t>(path);
    }
    REQUIRE(open->add_and_wait({box}));
  };
  bool same_session = false;
  SUBCASE("in the same session") { same_session = true; }
  SUBCASE("after the file was closed and opened") {}

  add(k_corner, same_session);
  snapshot_t second(path);
  check(second);
  // Every byte of the units nothing refers to any more is free. Only the end of the file can be short of
  // it, where free space is given up by ending sooner.
  const auto obsolete = without(first.units, second.units);
  REQUIRE(bytes_in(obsolete) > 0);
  auto accounted = second.free;
  accounted.emplace_back(second.end, UINT64_MAX);
  CHECK(bytes_in(without(obsolete, accounted)) == 0);
  // And while it was committed, none of it was used: those bytes are what they were.
  uint32_t overwritten = 0;
  for (auto &[from, to] : obsolete)
  {
    // The file can end before it, once the commit is done.
    const uint64_t there = std::min<uint64_t>(to, second.bytes.size());
    overwritten += there > from && memcmp(first.bytes.data() + from, second.bytes.data() + from, there - from) != 0;
  }
  CHECK(overwritten == 0);

  add(k_corner_again, same_session);
  open.reset();
  snapshot_t third(path);
  check(third);
  // New units, which are not in the second state, lie where units of the first were.
  const auto fresh = without(third.units, second.units);
  uint32_t reused = 0;
  for (auto &unit : fresh)
    reused += std::ranges::any_of(obsolete, [&](const range_t &r) { return overlaps(unit, r); });
  MESSAGE(bytes_in(obsolete), " bytes were free, ", reused, " of ", fresh.size(), " new blobs are in them");
  CHECK(reused > 0);
  CHECK(query(path) == points_of({k_town, k_far_town, k_corner, k_corner_again}));
  std::remove(path.c_str());
}

TEST_CASE("extend: a unit that several trees use is freed when the last of them lets go")
{
  // A chunk of the input is one unit, and every leaf its points fall in has a part of it, over many trees.
  // The trees below the done-morton watermark are given units of their own first, and the checkpoint of
  // that pass is where the rest still use the chunk. The second input holds the conversion there.
  const std::string path = "extend_shared.dew", middle = "extend_shared_middle.dew";
  std::remove(path.c_str());
  std::remove(middle.c_str());
  const box_t wide{0, 0, 0, 40, 40, 5, 25, 1};
  const box_t late{900, 900, 60, 30, 30, 4, 1, 2};
  std::atomic<bool> captured = false;
  g_on_chunk = [&](const box_t &box, uint32_t) {
    if (box.seed != late.seed || captured)
      return;
    for (int i = 0; i < 3000 && !captured; i++)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      std::error_code error;
      if (std::filesystem::file_size(path, error) < 1000 || error)
        continue;
      auto bytes = read_file(path);
      storage_location_t locations[5];
      if (deserialize_index(bytes.data(), k_serialized_index_size, locations[0], locations[1], locations[2], locations[3], locations[4]).code != 0)
        continue;
      std::ofstream(middle, std::ios::binary).write(reinterpret_cast<const char *>(bytes.data()), std::streamsize(bytes.size()));
      captured = true;
    }
  };
  convert(path, {wide, late});
  g_on_chunk = {};
  REQUIRE(captured);

  snapshot_t partly(middle);
  // Whose parts do not add up to the whole: someone had the rest and has let go of it.
  uint32_t partly_used = 0, readers = 0, freed_too_soon = 0;
  std::vector<range_t> still_used;
  for (auto &[id, refs] : partly.registry.chunk_tree_refs)
  {
    uint64_t used = 0;
    for (auto &tree : partly.registry.data)
    {
      if (!tree->storage_map.contains(id))
        continue;
      for (int level = 0; level < 5; level++)
        for (auto &collection : tree->data[level])
          for (auto &subset : collection.data)
            if (subset.input_id == id)
            {
              used += subset.count.data;
              readers++;
            }
      for (auto &location : tree->storage_map.info(id).second)
      {
        const range_t range{location.offset, location.offset + location.size};
        freed_too_soon += std::ranges::any_of(partly.free, [&](const range_t &f) { return overlaps(f, range); });
        if (used < refs.point_count)
          still_used.push_back(range);
      }
    }
    partly_used += used < refs.point_count;
  }
  MESSAGE(partly_used, " chunks are used in part, by ", readers, " leaves");
  REQUIRE(partly_used > 0);
  CHECK(freed_too_soon == 0);
  // What reads them gets the right points.
  auto expected = points_of({wide});
  auto got = leaf_points(partly);
  std::erase_if(got, [&](const point_t &p) { return !std::ranges::binary_search(expected, p); });
  CHECK(got == expected);

  // At the end nothing uses them, and they are not in the file any more.
  snapshot_t done(path);
  check(done);
  CHECK(done.registry.chunk_tree_refs.size() <= partly.registry.chunk_tree_refs.size() + 4);
  auto accounted = done.live();
  const auto dead = without(still_used, accounted);
  accounted = done.free;
  accounted.emplace_back(done.end, UINT64_MAX);
  CHECK(bytes_in(without(dead, accounted)) == 0);
  CHECK(query(path) == points_of({wide, late}));
  std::remove(path.c_str());
  std::remove(middle.c_str());
}

TEST_CASE("extend: adding to the same place does not grow the file by what is replaced")
{
  const std::string path = "extend_growth.dew";
  convert(path, {k_town, k_far_town});
  std::vector<box_t> all = {k_town, k_far_town};
  uint64_t replaced = 0;
  std::vector<uint64_t> slack;
  snapshot_t last(path);
  const uint64_t first_end = last.end, first_live = bytes_in(last.live());
  for (int round = 0; round < 12; round++)
  {
    // Few points in many leaves: what is replaced is far more than what is new.
    const box_t box{round, 0, 0, 8, 8, 2, 8, 20 + round};
    extend(path, {box});
    all.push_back(box);
    snapshot_t now(path);
    check(now);
    replaced += bytes_in(without(last.live(), now.live()));
    slack.push_back(now.end - bytes_in(now.live()));
    last = std::move(now);
  }
  const uint64_t live = bytes_in(last.live());
  MESSAGE("live ", first_live, " -> ", live, ", file ", first_end, " -> ", last.end, ", replaced on the way ", replaced);
  REQUIRE(replaced > 3 * live); // so the file would be past the limit below if it added up
  // An add needs room for its chunks and the new units before the old ones are let go of, so there is
  // always about one dataset's worth of slack here, where all of it changes. It does not add up.
  CHECK(last.end < 3 * live);
  CHECK(slack.back() < 2 * *std::max_element(slack.begin(), slack.begin() + 4));
  CHECK(query(path) == points_of(all));
  std::remove(path.c_str());
}

TEST_CASE("convert: the coarse nodes are written where the chunks of the input were")
{
  // Every chunk is replaced by the units of its leaves. If that space were free only after the last
  // checkpoint, the file would be the size of both for good.
  const std::string path = "convert_packed.dew";
  std::vector<box_t> boxes;
  for (int i = 0; i < 6; i++)
    boxes.push_back(box_t{i * 6000, 0, 0, 220, 220, 6, 25, 1 + i});
  // Nodes of a size that the points are most of the file, and not what is noted about each.
  constexpr uint32_t node_limit = 10000;
  std::remove(path.c_str());
  {
    session_t session(path, dew_open_file_semantics_truncate);
    dew_converter_set_node_point_limit(session.converter, node_limit);
    dew_converter_set_read_chunk_bytes(session.converter, 600 * 1024);
    REQUIRE(session.add_and_wait(boxes));
  }
  snapshot_t done(path);
  check(done, true, node_limit);
  const uint64_t live = bytes_in(done.live());
  MESSAGE("in use ", live, " of ", done.end, ", free ", bytes_in(done.free));
  REQUIRE(live > (2u << 20));
  CHECK(done.end - live < live / 3); // nearly half of it without
  CHECK(done.bytes.size() <= done.end);
  CHECK(query(path) == points_of(boxes));
  std::remove(path.c_str());
}

TEST_CASE("extend: inputs that are there already are not added twice")
{
  const std::string path = "extend_again.dew";
  convert(path, {k_town});
  {
    session_t session(path);
    REQUIRE(session.add_and_wait({k_town, k_corner, k_corner}));
    CHECK(messages_t::contains(session.messages.warnings, "2 of 3 inputs"));
    const auto before = read_file(path);
    REQUIRE(session.add_and_wait({k_town, k_corner}));
    CHECK(read_file(path) == before);
  }
  CHECK(query(path) == points_of({k_town, k_corner}));
  std::remove(path.c_str());
}

TEST_CASE("extend: only the attributes the dataset has, if asked for")
{
  const std::string path = "extend_attributes.dew";
  convert(path, {k_town});
  auto with_extra = k_corner;
  with_extra.extra = true;
  bool known_only = false;
  SUBCASE("only those") { known_only = true; }
  SUBCASE("all") {}
  {
    session_t session(path);
    dew_converter_set_known_attributes_only(session.converter, known_only);
    REQUIRE(session.add_and_wait({with_extra}));
    CHECK(messages_t::contains(session.messages.warnings, "'extra'") == known_only);
  }
  CHECK(has_attribute(path, "extra") != known_only);
  snapshot_t after(path);
  check(after);
  CHECK(query(path) == points_of({k_town, k_corner}));
  std::remove(path.c_str());
}

TEST_CASE("extend: points the dataset has no room for are refused")
{
  const std::string path = "extend_below_origin.dew";
  convert(path, {k_town});
  const auto before = read_file(path);
  {
    session_t session(path);
    CHECK(!session.add_and_wait({k_corner, {-20000, 0, 0, 10, 10, 10}}));
    CHECK(messages_t::contains(session.messages.errors, "Nothing was added"));
    CHECK(read_file(path) == before);
    // Refused before anything was read, so the converter is as good as it was.
    session.add({k_corner});
    dew_converter_wait_idle(session.converter);
  }
  CHECK(query(path) == points_of({k_town, k_corner}));
  std::remove(path.c_str());
}

TEST_CASE("extend: a dataset that was uploaded is refused")
{
  const std::string cache = "extend_uploaded.dew", bucket = "extend_uploaded_bucket";
  std::remove(cache.c_str());
  std::filesystem::remove_all(bucket);
  {
    session_t session(cache, dew_open_file_semantics_truncate, "dir://" + bucket);
    REQUIRE(session.add_and_wait({k_town}));
  }
  const auto before = read_file(cache);
  const auto objects = [&] { return std::distance(std::filesystem::recursive_directory_iterator(bucket), std::filesystem::recursive_directory_iterator()); };
  const auto objects_before = objects();
  std::string url = cache, destination;
  SUBCASE("the cache, by itself") {}
  SUBCASE("the cache, with its destination") { destination = "dir://" + bucket; }
  {
    session_t session(url, dew_open_file_semantics_open_existing, destination);
    session.add_and_wait({k_corner});
    CHECK(dew_converter_status(session.converter) == dew_conversion_status_error);
    CHECK(messages_t::contains(session.messages.errors, "Cannot add"));
  }
  CHECK(objects() == objects_before);
  CHECK(query("dir://" + bucket) == points_of({k_town}));
  if (destination.empty())
    CHECK(read_file(cache) == before);
  std::remove(cache.c_str());
  std::filesystem::remove_all(bucket);
}

TEST_CASE("convert: over a file that is there, with the same input")
{
  // What the old file held, that it has this input among it, is not to be taken for the new one's.
  const std::string path = "extend_over.dew";
  convert(path, {k_town, k_corner});
  {
    session_t session(path, dew_open_file_semantics_truncate);
    REQUIRE(session.add_and_wait({k_town}));
  }
  snapshot_t s(path);
  check(s);
  CHECK(query(path) == points_of({k_town}));
  std::remove(path.c_str());
}

TEST_CASE("convert: no more is read than the writes keep up with")
{
  const std::string path = "convert_read_ahead_test.dew";
  std::remove(path.c_str());
  std::vector<box_t> boxes;
  for (int i = 0; i < 40; i++)
    boxes.push_back({.x = i * 50, .y = 0, .z = 0, .nx = 40, .ny = 40, .nz = 10, .seed = i});

  std::atomic<int> begun{0};
  g_on_chunk = [&](const box_t &, uint32_t emitted) { begun += emitted == 0; };
  std::atomic<bool> writes{false};
  int begun_without_writes = 0;
  {
    session_t session(path, dew_open_file_semantics_truncate);
    session.converter->processor.set_read_ahead_bytes(1 << 20); // some five of the boxes
    // It is called on the thread that writes, which gets no further.
    session.messages.on_progress = [&] {
      while (!writes)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    session.add(boxes);
    for (int before = -1; begun == 0 || before != begun;)
    {
      before = begun;
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    begun_without_writes = begun;
    writes = true;
    dew_converter_wait_idle(session.converter);
    CHECK(dew_converter_status(session.converter) == dew_conversion_status_completed);
  }
  g_on_chunk = nullptr;
  MESSAGE("begun without writes: " << begun_without_writes);
  CHECK(begun_without_writes < 20);
  CHECK(begun == 40);
  CHECK(query(path) == points_of(boxes));
  std::remove(path.c_str());
}
