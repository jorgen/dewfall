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

// End-to-end coverage of the public query API, against a dataset this test converts itself.
//
// The invariant that matters most here is the LOD one: a full-resolution query must return the
// SOURCE point count, not a larger number. Interior LOD nodes are subsampled copies of their
// descendants, so a walk that emitted every level it passed through would return 2-3x the points
// and still look entirely plausible. That is what "query returns exactly the converted point count"
// below is guarding.

#include <doctest/doctest.h>

#include <dew/access/query.h>

#include "dataset_impl.hpp"
#include <dew/converter/converter.h>
#include <dew/core/default_attribute_names.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace
{

constexpr uint32_t k_grid = 24; // 24^3 = 13824 points
constexpr uint32_t k_point_count = k_grid * k_grid * k_grid;
constexpr double k_spacing = 1.0;

struct source_points_t
{
  std::vector<int32_t> xyz;      // interleaved, LAS-style integer coordinates
  std::vector<uint16_t> intensity;
};

source_points_t make_source()
{
  source_points_t out;
  out.xyz.reserve(k_point_count * 3);
  out.intensity.reserve(k_point_count);
  for (uint32_t z = 0; z < k_grid; z++)
    for (uint32_t y = 0; y < k_grid; y++)
      for (uint32_t x = 0; x < k_grid; x++)
      {
        out.xyz.push_back(int32_t(x));
        out.xyz.push_back(int32_t(y));
        out.xyz.push_back(int32_t(z));
        out.intensity.push_back(uint16_t(x + y * 8));
      }
  return out;
}

source_points_t g_source;
uint32_t g_emitted = 0;

dew_converter_file_pre_init_info_t pre_init(const char *, size_t, dew_error_t **)
{
  dew_converter_file_pre_init_info_t info{};
  info.approximate_point_count = k_point_count;
  info.found_point_count = 1;
  info.approximate_point_size_bytes = 16;
  info.scale[0] = info.scale[1] = info.scale[2] = k_spacing;
  info.found_scale = 1;
  return info;
}

void init(const char *, size_t, dew_converter_header_t *header, dew_attributes_t *attributes, void **, dew_error_t **)
{
  header->point_count = k_point_count;
  for (int i = 0; i < 3; i++)
  {
    header->offset[i] = 0.0;
    header->scale[i] = k_spacing;
    header->min[i] = 0.0;
    header->max[i] = double(k_grid - 1) * k_spacing;
  }
  dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_i32, dew_components_3);
  dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_INTENSITY, uint32_t(strlen(DEW_ATTRIBUTE_INTENSITY)), dew_type_u16, dew_components_1);
  g_emitted = 0;
}

void convert_data(void *, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t max_points, dew_blob_t *buffers, uint32_t buffer_count, uint32_t *points_read, uint8_t *done, dew_error_t **)
{
  const uint32_t remaining = k_point_count - g_emitted;
  const uint32_t n = remaining < max_points ? remaining : max_points;
  if (buffer_count >= 1)
    memcpy(buffers[0].data, g_source.xyz.data() + size_t(g_emitted) * 3, size_t(n) * 3 * sizeof(int32_t));
  if (buffer_count >= 2)
    memcpy(buffers[1].data, g_source.intensity.data() + g_emitted, size_t(n) * sizeof(uint16_t));
  g_emitted += n;
  *points_read = n;
  *done = g_emitted >= k_point_count ? 1 : 0;
}

// Convert the synthetic grid into `path`, once per test run.
bool build_dataset(const char *path)
{
  g_source = make_source();
  // A leftover truncated file from an interrupted run makes dew_converter_create fail outright, so
  // start from nothing rather than relying on truncate semantics.
  std::remove(path);
  dew_error_t *error = nullptr;
  auto *converter = dew_converter_create(path, strlen(path), dew_open_file_semantics_truncate, &error);
  if (!converter)
  {
    if (error)
      dew_error_destroy(error);
    return false;
  }
  dew_converter_file_convert_callbacks_t callbacks{};
  callbacks.pre_init = pre_init;
  callbacks.init = init;
  callbacks.convert_data = convert_data;
  dew_converter_set_file_converter_callbacks(converter, callbacks);
  // Force real subdivision. The default limit (200k) would swallow the whole grid into one node,
  // which would make the full-resolution point-count assertion below trivially true -- there would be
  // no interior LOD nodes for a bad walk to double-count.
  dew_converter_set_node_point_limit(converter, 900);

  // Surface conversion failures instead of leaving a truncated file for the query to trip over.
  static std::string conversion_error;
  conversion_error.clear();
  dew_converter_runtime_callbacks_t runtime{};
  runtime.error = [](void *, const dew_error_t *e) {
    int code = 0; const char *msg = nullptr; size_t len = 0;
    dew_error_get_info(e, &code, &msg, &len);
    conversion_error.assign(msg ? msg : "", len);
  };
  dew_converter_set_runtime_callbacks(converter, runtime, nullptr);

  dew_converter_str_buffer name{"synthetic", 9};
  dew_converter_add_data_file(converter, &name, 1);
  dew_converter_wait_idle(converter);
  const bool ok = dew_converter_status(converter) == dew_conversion_status_completed && conversion_error.empty();
  if (!ok)
    fprintf(stderr, "CONVERSION FAILED status=%d error=%s\n", int(dew_converter_status(converter)), conversion_error.c_str());
  dew_converter_destroy(converter);
  return ok;
}

struct dataset_handle_t
{
  explicit dataset_handle_t(const char *path)
  {
    dew_error_t *error = nullptr;
    handle = dew_dataset_create(path, uint32_t(strlen(path)), nullptr, 0, nullptr, nullptr, &error);
    if (error)
      dew_error_destroy(error);
    // Opening is deferred now: the handle comes back `opening` and settles on its own loop.
    if (handle)
      dew_dataset_wait_ready(handle, -1);
  }
  ~dataset_handle_t()
  {
    if (handle)
      dew_dataset_close(handle);
  }
  dew_dataset_t *handle = nullptr;
};

const char *k_path = "access_query_test.dew";

// Element width for a dew_type_t, so a test can check a buffer holds exactly point_count entries.
uint32_t size_for_format_bytes(dew_type_t type)
{
  switch (type)
  {
  case dew_type_u8:
  case dew_type_i8:
    return 1;
  case dew_type_u16:
  case dew_type_i16:
    return 2;
  case dew_type_u32:
  case dew_type_i32:
  case dew_type_r32:
    return 4;
  default:
    return 8;
  }
}

} // namespace

TEST_CASE("access: a full-resolution box query returns exactly the converted point count")
{
  REQUIRE(build_dataset(k_path));
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);
  REQUIRE(dew_dataset_state(dataset.handle) == dew_dataset_ready);

  dew_dataset_info_t info{};
  dew_dataset_get_info(dataset.handle, &info);
  MESSAGE("dataset aabb: [" << info.aabb_min[0] << "," << info.aabb_min[1] << "," << info.aabb_min[2] << "] - ["
                            << info.aabb_max[0] << "," << info.aabb_max[1] << "," << info.aabb_max[2] << "] scale " << info.scale);

  // A box covering everything, at full resolution.
  const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY};
  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = -1.0;
    spec.aabb_max[i] = double(k_grid) + 1.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.attribute_names = attributes;
  spec.attribute_count = 1;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_node;

  dew_error_t *error = nullptr;
  auto *request = dew_dataset_request_region(dataset.handle, &spec, &error);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);

  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  MESSAGE("points: " << result.point_count << " over " << result.node_count << " nodes");

  // THE load-bearing assertion. Emitting a node and its ancestors would inflate this well past the
  // source count while every individual point still looked valid.
  REQUIRE(result.point_count == k_point_count);
  REQUIRE(result.buffer_count == 2);
  REQUIRE(result.buffers[0].size_bytes == uint64_t(k_point_count) * 3 * sizeof(double));
  REQUIRE(result.buffers[1].size_bytes == uint64_t(k_point_count) * sizeof(uint16_t));

  dew_request_release(request);
}

TEST_CASE("access: decoded positions land inside the dataset bounds and on the source grid")
{
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);
  REQUIRE(dew_dataset_state(dataset.handle) == dew_dataset_ready);

  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = -1.0;
    spec.aabb_max[i] = double(k_grid) + 1.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_node;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);

  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  const auto *positions = static_cast<const double *>(result.buffers[0].data);

  // Every point must sit on the integer grid the source used, within half a scale step. This is what
  // catches a wrong cell origin or a lost high-order morton bit -- both of which would still produce
  // plausible-looking coordinates.
  for (uint64_t i = 0; i < result.point_count; i++)
  {
    for (int c = 0; c < 3; c++)
    {
      const double v = positions[i * 3 + size_t(c)];
      REQUIRE(v >= -0.5);
      REQUIRE(v <= double(k_grid - 1) + 0.5);
      REQUIRE(std::fabs(v - std::round(v)) < 0.5 * k_spacing);
    }
  }
  dew_request_release(request);
}

TEST_CASE("access: point clipping returns only the points inside the box")
{
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  // A sub-box of the grid: x,y,z in [4, 12] inclusive -> 9^3 points.
  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = 4.0 - 0.25;
    spec.aabb_max[i] = 12.0 + 0.25;
  }
  spec.lod_mode = dew_lod_full;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_point;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);

  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  MESSAGE("clipped points: " << result.point_count << " (expected " << 9 * 9 * 9 << ")");
  REQUIRE(result.point_count == 9 * 9 * 9);

  const auto *positions = static_cast<const double *>(result.buffers[0].data);
  for (uint64_t i = 0; i < result.point_count; i++)
  {
    for (int c = 0; c < 3; c++)
    {
      REQUIRE(positions[i * 3 + size_t(c)] >= spec.aabb_min[c]);
      REQUIRE(positions[i * 3 + size_t(c)] <= spec.aabb_max[c]);
    }
  }
  dew_request_release(request);
}

// Sorted codes of one width, a box, and the points clip_to_box keeps of everything: searching must lead
// to the same points in the same order, whatever the width of the codes and wherever the box lies.
template <typename MORTON_T>
static void check_runs(dew_type_t type, int lod_span, uint32_t seed, bool kept_spare = false)
{
  using namespace dew::access;
  tree_config_t config;
  config.scale = 0.001;
  config.offset[0] = config.offset[1] = config.offset[2] = -100.0;

  uint64_t state = seed * 7919 + 17;
  const auto next = [&state]() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
  };
  const uint64_t size = uint64_t(1) << (lod_span + 1);
  const uint64_t cell[3] = {size * 3, size * 5, size * 2};
  morton::morton192_t header_min;
  morton::encode(cell, header_min);

  // Half of it along a sloping plane, as ground is, and a few points many times over.
  std::vector<morton::morton192_t> world(5000);
  for (size_t i = 0; i < world.size(); i++)
  {
    uint64_t p[3] = {next() % size, next() % size, next() % size};
    if (i % 2)
      p[2] = (p[0] + p[1]) / 2;
    if (i % 100 == 3)
      p[0] = p[1] = p[2] = size / 2;
    for (int c = 0; c < 3; c++)
      p[c] += cell[c];
    morton::encode(p, world[i]);
  }
  std::sort(world.begin(), world.end(), [](const auto &a, const auto &b) { return a < b; });
  std::vector<MORTON_T> codes(world.size());
  for (size_t i = 0; i < world.size(); i++)
    morton::morton_downcast(world[i], codes[i]);
  if (kept_spare)
  {
    // As LOD nodes were written once: some codes have the bits above the whole levels, and they are sorted with them.
    if constexpr (sizeof(MORTON_T) == 8)
    {
      REQUIRE((header_min.data[0] >> 63) == 1);
      for (size_t i = 0; i < codes.size(); i += 1 + i % 3)
        codes[i].data[0] |= uint64_t(1) << 63;
      std::sort(codes.begin(), codes.end(), [](const auto &a, const auto &b) { return a < b; });
    }
  }

  const point_format_t format{type, dew_components_1};
  const uint32_t count = uint32_t(codes.size());
  std::vector<double> all(size_t(count) * 3);
  double origin[3];
  REQUIRE(decode_positions(codes.data(), count * uint32_t(sizeof(MORTON_T)), count, format, header_min, lod_span, config, position_format_t::r64_absolute, all.data(), all.size() * 8, origin));

  uint64_t selected = 0;
  uint64_t inside = 0;
  for (int round = 0; round < 60; round++)
  {
    double lo[3];
    double hi[3];
    for (int c = 0; c < 3; c++)
    {
      const double from = double(cell[c]) + double(next() % (size + size / 2)) - double(size / 4);
      const double wide = double(next() % size) / (1 + round % 8);
      lo[c] = from * config.scale + config.offset[c];
      hi[c] = (from + wide) * config.scale + config.offset[c];
    }
    if (round % 5 == 4) // a tile of a map: all heights
    {
      lo[2] = -1e30;
      hi[2] = 1e30;
    }
    std::vector<double> expected;
    for (uint32_t i = 0; i < count; i++)
    {
      const double *p = &all[size_t(i) * 3];
      if (p[0] >= lo[0] && p[0] <= hi[0] && p[1] >= lo[1] && p[1] <= hi[1] && p[2] >= lo[2] && p[2] <= hi[2])
        expected.insert(expected.end(), p, p + 3);
    }

    std::vector<point_run_t> runs;
    const uint32_t total = select_runs(codes.data(), count, format, header_min, lod_span, config, lo, hi, runs);
    std::vector<double> found;
    uint32_t sum = 0;
    uint32_t after = 0;
    for (const auto &run : runs)
    {
      REQUIRE(run.count > 0);
      REQUIRE(run.first >= after);
      REQUIRE(run.first + run.count <= count);
      after = run.first + run.count;
      sum += run.count;
      found.insert(found.end(), all.begin() + size_t(run.first) * 3, all.begin() + size_t(after) * 3);
    }
    REQUIRE(sum == total);
    const uint32_t kept = clip_to_box(found.data(), position_format_t::r64_absolute, origin, config.scale, total, lo, hi, nullptr, 0);
    found.resize(size_t(kept) * 3);
    REQUIRE(found == expected);
    selected += total;
    inside += kept;
  }
  // And it has to have been worth it: far fewer than everything, every time.
  CHECK(selected < uint64_t(count) * 60 / 2);
  CHECK(inside > 0);
}

TEST_CASE("access: a box in sorted codes is found by searching, for every width of code")
{
  using namespace dew::core;
  for (uint32_t seed = 1; seed <= 4; seed++)
  {
    check_runs<morton::morton32_t>(dew_type_m32, 9, seed);
    check_runs<morton::morton64_t>(dew_type_m64, 12, seed);
    check_runs<morton::morton64_t>(dew_type_m64, 19, seed);
    check_runs<morton::morton64_t>(dew_type_m64, 20, seed, true);
    check_runs<morton::morton128_t>(dew_type_m128, 26, seed);
    check_runs<morton::morton192_t>(dew_type_m192, 26, seed);
  }
}

TEST_CASE("access: codes in no order at all are kept, and it ends")
{
  using namespace dew::core;
  std::vector<morton::morton64_t> codes(1000);
  for (size_t i = 0; i < codes.size(); i++)
    codes[i].data[0] = (i * 7919) % 1000 * 1000;
  const double lo[3] = {5, 5, 5};
  const double hi[3] = {20, 20, 20};
  tree_config_t config{};
  config.scale = 1;
  std::vector<dew::access::point_run_t> runs;
  const uint32_t total = dew::access::select_runs(codes.data(), uint32_t(codes.size()), {dew_type_m64, dew_components_1}, {}, 19, config, lo, hi, runs);
  CHECK(total <= uint32_t(codes.size()));
}

TEST_CASE("access: many overlapping requests at once each get their own box")
{
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);
  struct one_t
  {
    dew_request_t *request;
    int from[3];
    int size;
  };
  std::vector<one_t> all;
  const char *names[1] = {DEW_ATTRIBUTE_INTENSITY};
  for (int i = 0; i < 48; i++)
  {
    one_t one{nullptr, {i % 13, (i * 5) % 14, (i * 7) % 15}, 3 + i % 6};
    dew_region_request_t spec{};
    for (int c = 0; c < 3; c++)
    {
      spec.aabb_min[c] = one.from[c] - 0.25;
      spec.aabb_max[c] = one.from[c] + one.size - 1 + 0.25;
    }
    spec.lod_mode = dew_lod_full;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = dew_clip_point;
    spec.attribute_names = names;
    spec.attribute_count = 1;
    one.request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
    REQUIRE(one.request != nullptr);
    all.push_back(one);
  }
  for (auto &one : all)
  {
    REQUIRE(dew_request_wait(one.request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(one.request, &result) == 1);
    REQUIRE(result.point_count == uint64_t(one.size * one.size * one.size));
    const auto *positions = static_cast<const double *>(result.buffers[0].data);
    const auto *intensity = static_cast<const uint16_t *>(result.buffers[1].data);
    for (uint64_t i = 0; i < result.point_count; i++)
      REQUIRE(int(intensity[i]) == int(std::lround(positions[i * 3])) + int(std::lround(positions[i * 3 + 1])) * 8);
    dew_request_release(one.request);
  }
}

TEST_CASE("access: a dataset closes with requests at every stage of their work")
{
  for (int round = 0; round < 40; round++)
  {
    dataset_handle_t dataset(k_path);
    REQUIRE(dataset.handle != nullptr);
    std::vector<dew_request_t *> requests;
    for (int i = 0; i < 12; i++)
    {
      dew_region_request_t spec{};
      for (int c = 0; c < 3; c++)
      {
        spec.aabb_min[c] = -1;
        spec.aabb_max[c] = 10 + i;
      }
      spec.lod_mode = dew_lod_full;
      spec.position_format = dew_position_r64_absolute;
      spec.clip_mode = dew_clip_point;
      requests.push_back(dew_dataset_request_region(dataset.handle, &spec, nullptr));
    }
    if (round % 4)
      (void)dew_request_wait(requests[size_t(round % 12)], round % 4 - 1);
    for (auto *request : requests)
      dew_request_release(request);
  }
}

TEST_CASE("access: node-granular clipping is a superset of point clipping")
{
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  auto query = [&](dew_clip_mode_t mode) {
    dew_region_request_t spec{};
    for (int i = 0; i < 3; i++)
    {
      spec.aabb_min[i] = 4.0;
      spec.aabb_max[i] = 12.0;
    }
    spec.lod_mode = dew_lod_full;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = mode;
    auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
    REQUIRE(request != nullptr);
    REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(request, &result) == 1);
    const uint64_t count = result.point_count;
    dew_request_release(request);
    return count;
  };

  const uint64_t node_points = query(dew_clip_node);
  const uint64_t point_points = query(dew_clip_point);
  MESSAGE("node-clipped " << node_points << " vs point-clipped " << point_points);
  REQUIRE(point_points <= node_points);
  REQUIRE(point_points == 9 * 9 * 9);
}

TEST_CASE("access: copy-out matches the borrowed buffer, and refuses a short destination")
{
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY};
  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = 0.0;
    spec.aabb_max[i] = 4.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.attribute_names = attributes;
  spec.attribute_count = 1;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_point;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);

  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  REQUIRE(result.point_count > 0);

  const uint64_t size = dew_request_attribute_size(request, 1);
  REQUIRE(size == result.buffers[1].size_bytes);

  std::vector<uint8_t> copy(size);
  REQUIRE(dew_request_copy_attribute(request, 1, copy.data(), copy.size(), nullptr) == size);
  REQUIRE(memcmp(copy.data(), result.buffers[1].data, size) == 0);

  // A destination that cannot hold the result must fail rather than truncate.
  dew_error_t *error = nullptr;
  std::vector<uint8_t> tiny(size / 2);
  REQUIRE(dew_request_copy_attribute(request, 1, tiny.data(), tiny.size(), &error) == 0);
  REQUIRE(error != nullptr);
  dew_error_destroy(error);

  dew_request_release(request);
}

TEST_CASE("access: completions are delivered through a shared pump, on the polling thread")
{
  // Delivery goes through the pump so a callback never runs on whichever internal thread finished
  // the work. With a SHARED pump, dew_dataset_poll must refuse (draining one subsystem of a shared
  // pump is the partial drain that loses wakeups) -- dew_pump_poll is the way in.
  dew_pump_t *pump = dew_pump_create();
  struct wake_state_t
  {
    std::atomic<int> wakes{0};
    std::mutex mutex;
    std::condition_variable cond;
    void fire()
    {
      {
        std::unique_lock<std::mutex> lock(mutex);
        wakes.fetch_add(1, std::memory_order_acq_rel);
      }
      cond.notify_all();
    }
    void wait_for_wake_beyond(int baseline)
    {
      std::unique_lock<std::mutex> lock(mutex);
      cond.wait(lock, [this, baseline] { return wakes.load(std::memory_order_acquire) > baseline; });
    }
  } wake;
  dew_pump_set_wake_callback(
    pump, [](void *ctx) { static_cast<wake_state_t *>(ctx)->fire(); }, &wake);

  dew_error_t *error = nullptr;
  auto *dataset = dew_dataset_create(k_path, uint32_t(strlen(k_path)), nullptr, 0, nullptr, pump, &error);
  REQUIRE(dataset != nullptr);
  REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);

  struct done_state_t
  {
    std::atomic<int> calls{0};
    dew_request_status_t status = dew_request_pending;
  } done;

  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = 0.0;
    spec.aabb_max[i] = 4.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_node;
  spec.done = [](dew_request_t *, dew_request_status_t status, void *ctx) {
    auto *state = static_cast<done_state_t *>(ctx);
    state->status = status;
    state->calls.fetch_add(1, std::memory_order_acq_rel);
  };
  spec.done_user_ptr = &done;

  // Opening is itself a pump event now -- reaching `ready` is something a host waits for -- so drain
  // it before submitting. This is not tidying: the wake is ARMED ONCE, so until a poll rearms it
  // every later fire is coalesced away. A host that never polls after a wake simply stops being
  // woken, which is the contract, and skipping this poll makes the test wait forever.
  dew_pump_poll(pump);
  const int wakes_after_open = wake.wakes.load();

  auto *request = dew_dataset_request_region(dataset, &spec, nullptr);
  REQUIRE(request != nullptr);

  // Submit returns without doing the work: the request is genuinely pending, and the wake arrives
  // later, from the dataset's own thread.
  wake.wait_for_wake_beyond(wakes_after_open);

  // The wake only SIGNALS. Nothing has been delivered, because delivery happens on the host thread
  // from a poll -- never on whichever internal thread finished the work.
  REQUIRE(done.calls.load() == 0);
  REQUIRE(dew_pump_pending_count(pump) == 1);

  // A shared pump means the per-dataset poll is off limits.
  REQUIRE(dew_dataset_poll(dataset) == 0);
  REQUIRE(done.calls.load() == 0);

  REQUIRE(dew_pump_poll(pump) == 1);
  REQUIRE(done.calls.load() == 1);
  REQUIRE(done.status == dew_request_completed);

  // Exactly once: waiting afterwards must not deliver it a second time.
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
  REQUIRE(done.calls.load() == 1);

  dew_request_release(request);
  dew_dataset_close(dataset);
  dew_pump_destroy(pump);
}

TEST_CASE("access: dew_request_wait delivers the callback when nothing polls")
{
  // The other delivery route: a caller that just waits should not have to poll as well. Exactly-once
  // still holds -- the pump drain and the wait both hold the request, and only one may call back.
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  std::atomic<int> calls{0};
  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = 0.0;
    spec.aabb_max[i] = 4.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_node;
  spec.done = [](dew_request_t *, dew_request_status_t, void *ctx) { static_cast<std::atomic<int> *>(ctx)->fetch_add(1, std::memory_order_acq_rel); };
  spec.done_user_ptr = &calls;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
  REQUIRE(calls.load() == 1);

  // A private pump: polling now finds the request already delivered and must not repeat it.
  dew_dataset_poll(dataset.handle);
  REQUIRE(calls.load() == 1);

  dew_request_release(request);
}

TEST_CASE("access: a submitted request is genuinely pending")
{
  // The property the whole coroutine change exists for. When submit ran the work inline this was
  // unobservable -- every request was already terminal by the time the caller held it, and every
  // dew_request_pending branch in the API was dead code.
  //
  // Submit many requests without waiting: at least one must still be running. A single request could
  // in principle finish before we look (small dataset, warm cache), so assert over a batch rather
  // than making the test a race.
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  constexpr int count = 32;
  std::vector<dew_request_t *> requests;
  int seen_pending = 0;
  for (int i = 0; i < count; i++)
  {
    dew_region_request_t spec{};
    for (int c = 0; c < 3; c++)
    {
      spec.aabb_min[c] = -1.0;
      spec.aabb_max[c] = double(k_grid) + 1.0;
    }
    spec.lod_mode = dew_lod_full;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = dew_clip_point;
    auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
    REQUIRE(request != nullptr);
    if (dew_request_status(request) == dew_request_pending)
      seen_pending++;
    requests.push_back(request);
  }
  MESSAGE("still pending immediately after submit: " << seen_pending << "/" << count);
  REQUIRE(seen_pending > 0);

  // And they all still finish correctly.
  for (auto *request : requests)
  {
    REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(request, &result) == 1);
    REQUIRE(result.point_count == k_point_count);
    dew_request_release(request);
  }
}

TEST_CASE("access: a wait that times out reports pending, not failure")
{
  // OpenVDS returns a bool here, so false means either "timed out" or "was cancelled" and the caller
  // cannot tell. Returning the status makes it unambiguous.
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  dew_region_request_t spec{};
  for (int c = 0; c < 3; c++)
  {
    spec.aabb_min[c] = -1.0;
    spec.aabb_max[c] = double(k_grid) + 1.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_point;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);
  // Zero timeout: either it has already finished, or we get pending back -- never a bogus failure.
  const auto immediate = dew_request_wait(request, 0);
  REQUIRE((immediate == dew_request_pending || immediate == dew_request_completed));

  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
  dew_request_release(request);
}

TEST_CASE("access: results are byte-identical however many decode threads run")
{
  // Decode happens on the pool, so several nodes are decoded at once. If a node wrote straight into
  // the shared concatenated buffers, the output order would depend on thread scheduling and this
  // would differ run to run. Staging per node and appending in walk order is what prevents it -- and
  // a reordering bug would still produce a plausible-looking point cloud, so only a byte comparison
  // catches it.
  auto run = [](uint32_t threads) {
    dew_dataset_options_t options{};
    options.decode_threads = threads;
    dew_error_t *error = nullptr;
    auto *dataset = dew_dataset_create(k_path, uint32_t(strlen(k_path)), nullptr, 0, &options, nullptr, &error);
    REQUIRE(dataset != nullptr);
    REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);

    const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY};
    dew_region_request_t spec{};
    for (int i = 0; i < 3; i++)
    {
      spec.aabb_min[i] = -1.0;
      spec.aabb_max[i] = double(k_grid) + 1.0;
    }
    spec.lod_mode = dew_lod_full;
    spec.attribute_names = attributes;
    spec.attribute_count = 1;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = dew_clip_node;

    auto *request = dew_dataset_request_region(dataset, &spec, nullptr);
    REQUIRE(request != nullptr);
    REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(request, &result) == 1);

    std::vector<uint8_t> xyz(static_cast<const uint8_t *>(result.buffers[0].data), static_cast<const uint8_t *>(result.buffers[0].data) + result.buffers[0].size_bytes);
    std::vector<uint8_t> intensity(static_cast<const uint8_t *>(result.buffers[1].data), static_cast<const uint8_t *>(result.buffers[1].data) + result.buffers[1].size_bytes);
    const uint64_t count = result.point_count;
    dew_request_release(request);
    dew_dataset_close(dataset);
    return std::tuple{count, xyz, intensity};
  };

  const auto inline_decode = run(1);
  const auto parallel_decode = run(8);
  REQUIRE(std::get<0>(inline_decode) == k_point_count);
  REQUIRE(std::get<0>(parallel_decode) == std::get<0>(inline_decode));
  REQUIRE(std::get<1>(parallel_decode) == std::get<1>(inline_decode));
  REQUIRE(std::get<2>(parallel_decode) == std::get<2>(inline_decode));
}

TEST_CASE("access: attribute buffers stay aligned with the positions across mixed nodes")
{
  // Every buffer must hold exactly point_count elements. Resolving an attribute's stride lazily from
  // the first node that happens to carry it leaves any earlier node contributing nothing, which
  // silently shortens the attribute array and shifts it against xyz -- values that still look
  // entirely valid, just attached to the wrong points.
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY};
  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = -1.0;
    spec.aabb_max[i] = double(k_grid) + 1.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.attribute_names = attributes;
  spec.attribute_count = 1;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_node;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);

  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  REQUIRE(result.node_count > 1); // pointless unless the walk really produced several nodes
  for (uint32_t i = 0; i < result.buffer_count; i++)
  {
    const auto &buffer = result.buffers[i];
    const uint64_t stride = uint64_t(size_for_format_bytes(buffer.type)) * uint32_t(buffer.components);
    REQUIRE(buffer.size_bytes == result.point_count * stride);
  }

  // The per-node segmentation must tile the whole result exactly, with no gaps or overlaps.
  uint64_t expected_first = 0;
  for (uint32_t i = 0; i < result.node_count; i++)
  {
    REQUIRE(result.nodes[i].first_point == expected_first);
    expected_first += result.nodes[i].point_count;
  }
  REQUIRE(expected_first == result.point_count);

  dew_request_release(request);
}

TEST_CASE("access: reads are genuinely overlapped, not merely coroutine-shaped")
{
  // The whole point of batching. Every other test here passes just as happily against a serial
  // engine -- they assert results, and the results are identical either way. This one measures the
  // read schedule: max_reads_in_flight controls how many blob reads are outstanding at once, so a
  // query issued with a budget of 1 must never exceed one in flight, and the same query with a
  // budget of 16 must exceed it. Wall-clock would be far too noisy to show this on a local file.
  //
  // The counter tracks cache MISSES, so each run needs its own dataset with a cold cache.
  auto peak_for_budget = [](uint32_t budget) {
    dew_dataset_options_t options{};
    options.max_reads_in_flight = budget;
    options.decode_threads = 4;
    dew_error_t *error = nullptr;
    auto *dataset = dew_dataset_create(k_path, uint32_t(strlen(k_path)), nullptr, 0, &options, nullptr, &error);
    REQUIRE(dataset != nullptr);
    REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);

    const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY};
    dew_region_request_t spec{};
    for (int i = 0; i < 3; i++)
    {
      spec.aabb_min[i] = -1.0;
      spec.aabb_max[i] = double(k_grid) + 1.0;
    }
    spec.lod_mode = dew_lod_full;
    spec.attribute_names = attributes;
    spec.attribute_count = 1;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = dew_clip_node;

    auto *request = dew_dataset_request_region(dataset, &spec, nullptr);
    REQUIRE(request != nullptr);
    REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(request, &result) == 1);
    REQUIRE(result.point_count == k_point_count);
    const int peak = static_cast<dew::access::dataset_impl_t *>(dataset)->reader->peak_reads_in_flight();
    dew_request_release(request);
    dew_dataset_close(dataset);
    return peak;
  };

  const int serial_peak = peak_for_budget(1);
  const int batched_peak = peak_for_budget(16);
  MESSAGE("peak reads in flight: budget 1 -> " << serial_peak << ", budget 16 -> " << batched_peak);

  // The budget is a target, not a cap: a node's position blob and its one attribute blob are always
  // issued together, so even a budget of 1 reaches 2. What must NOT happen is more than one node's
  // worth being outstanding.
  REQUIRE(serial_peak <= 2);
  // ...and with room for several nodes, several nodes' reads really are in flight together. This is
  // the assertion that fails against a serial engine, where the peak would stay at one node's worth
  // no matter how large the budget.
  REQUIRE(batched_peak > serial_peak);
  REQUIRE(batched_peak >= 8);
}

TEST_CASE("access: request status is idempotent and survives release-after-cancel")
{
  dataset_handle_t dataset(k_path);
  REQUIRE(dataset.handle != nullptr);

  dew_region_request_t spec{};
  for (int i = 0; i < 3; i++)
  {
    spec.aabb_min[i] = 0.0;
    spec.aabb_max[i] = 2.0;
  }
  spec.lod_mode = dew_lod_full;
  spec.position_format = dew_position_r64_absolute;
  spec.clip_mode = dew_clip_node;

  auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
  REQUIRE(request != nullptr);

  // Submit no longer runs the work, so wait for a terminal status first -- reading it straight after
  // submit would be racing the engine.
  const auto terminal = dew_request_wait(request, -1);
  REQUIRE(terminal != dew_request_pending);

  // Unlike OpenVDS, observing a terminal status does not consume the request: it stays readable, and
  // readable from more than one thread, until dew_request_release.
  for (int i = 0; i < 100; i++)
    REQUIRE(dew_request_status(request) == terminal);

  dew_request_cancel(request);
  REQUIRE(dew_request_status(request) == terminal); // cancelling a finished request changes nothing
  dew_request_release(request);
}

// A leaf of few points, or one, is stored with only the low bits of its codes; what is above them is in the node's
// header. The LOD nodes over it have to be given all of them, or its points turn up somewhere else in those.
namespace
{
constexpr uint32_t k_lone_points = 200;
uint32_t g_lone_emitted = 0;

// A dense block, and points far from it and from each other: each of those ends up in a leaf of its own.
void lone_point(uint32_t index, int32_t (&xyz)[3])
{
  if (index >= k_lone_points)
  {
    index -= k_lone_points;
    xyz[0] = int32_t(index % k_grid);
    xyz[1] = int32_t(index / k_grid % k_grid);
    xyz[2] = int32_t(index / k_grid / k_grid);
    return;
  }
  uint32_t random = index * 2654435761u + 12345u;
  for (int32_t &value : xyz)
  {
    random = random * 1664525u + 1013904223u;
    value = int32_t(random >> 4);
  }
}

constexpr uint32_t k_lone_total = k_lone_points + k_point_count;
} // namespace

TEST_CASE("access: the points of a small leaf are in the same place at every level of detail")
{
  const char *path = "access_lone_points_test.dew";
  std::remove(path);
  dew_error_t *error = nullptr;
  auto *converter = dew_converter_create(path, strlen(path), dew_open_file_semantics_truncate, &error);
  REQUIRE(converter);
  dew_converter_file_convert_callbacks_t callbacks{};
  callbacks.pre_init = [](const char *, size_t, dew_error_t **) {
    dew_converter_file_pre_init_info_t info{};
    info.approximate_point_count = k_lone_total;
    info.found_point_count = 1;
    info.approximate_point_size_bytes = 12;
    info.scale[0] = info.scale[1] = info.scale[2] = k_spacing;
    info.found_scale = 1;
    return info;
  };
  callbacks.init = [](const char *, size_t, dew_converter_header_t *header, dew_attributes_t *attributes, void **, dew_error_t **) {
    header->point_count = k_lone_total;
    for (int i = 0; i < 3; i++)
    {
      header->offset[i] = 0.0;
      header->scale[i] = k_spacing;
      header->min[i] = 0.0;
      header->max[i] = double(1u << 28);
    }
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_i32, dew_components_3);
    g_lone_emitted = 0;
  };
  callbacks.convert_data = [](void *, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t max_points, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done, dew_error_t **) {
    const uint32_t n = std::min(k_lone_total - g_lone_emitted, max_points);
    auto *out = static_cast<int32_t *>(buffers[0].data);
    for (uint32_t i = 0; i < n; i++)
    {
      int32_t xyz[3];
      lone_point(g_lone_emitted + i, xyz);
      memcpy(out + size_t(i) * 3, xyz, sizeof(xyz));
    }
    g_lone_emitted += n;
    *points_read = n;
    *done = g_lone_emitted >= k_lone_total ? 1 : 0;
  };
  dew_converter_set_file_converter_callbacks(converter, callbacks);
  dew_converter_set_node_point_limit(converter, 20);
  dew_converter_str_buffer name{"lone", 4};
  dew_converter_add_data_file(converter, &name, 1);
  dew_converter_wait_idle(converter);
  REQUIRE(dew_converter_status(converter) == dew_conversion_status_completed);
  dew_converter_destroy(converter);

  std::set<std::array<int64_t, 3>> source;
  for (uint32_t i = 0; i < k_lone_total; i++)
  {
    int32_t xyz[3];
    lone_point(i, xyz);
    source.insert({xyz[0], xyz[1], xyz[2]});
  }

  dataset_handle_t dataset(path);
  REQUIRE(dataset.handle != nullptr);
  REQUIRE(dew_dataset_state(dataset.handle) == dew_dataset_ready);
  dew_dataset_info_t info{};
  dew_dataset_get_info(dataset.handle, &info);
  uint64_t checked = 0;
  for (int lod = 0; lod <= info.root_lod; lod++)
  {
    dew_region_request_t spec{};
    for (int i = 0; i < 3; i++)
    {
      spec.aabb_min[i] = -1e10;
      spec.aabb_max[i] = 1e10;
    }
    spec.lod_mode = dew_lod_level;
    spec.lod = lod;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = dew_clip_node;
    auto *request = dew_dataset_request_region(dataset.handle, &spec, &error);
    REQUIRE(request != nullptr);
    REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(request, &result) == 1);
    const auto *positions = static_cast<const double *>(result.buffers[0].data);
    uint64_t misplaced = 0;
    for (uint64_t i = 0; i < result.point_count; i++)
      misplaced += !source.contains({std::llround(positions[i * 3]), std::llround(positions[i * 3 + 1]), std::llround(positions[i * 3 + 2])});
    CAPTURE(lod);
    CAPTURE(result.point_count);
    CHECK(misplaced == 0);
    checked += result.point_count;
    dew_request_release(request);
  }
  CHECK(checked > k_lone_total);
  std::remove(path);
}

// Ground that slopes. The first code of a node is low and the last one high, and on a slope the high points may be
// west of the low ones: those two are then no corners of a box round the node's points.
namespace
{
constexpr int32_t k_slope_side = 160;
constexpr uint32_t k_slope_total = uint32_t(k_slope_side * k_slope_side);
uint32_t g_slope_emitted = 0;
int g_slope_way = 0;

std::array<int32_t, 3> slope_point(uint32_t index)
{
  const auto x = int32_t(index % uint32_t(k_slope_side));
  const auto y = int32_t(index / uint32_t(k_slope_side));
  const int32_t along = g_slope_way & 1 ? k_slope_side - 1 - x : x;
  const int32_t across = g_slope_way & 2 ? k_slope_side - 1 - y : y;
  return {x, y, along + across / 2};
}
} // namespace

TEST_CASE("access: a box on a slope has all of its points, whichever way it slopes")
{
  for (g_slope_way = 0; g_slope_way < 4; g_slope_way++)
  {
    CAPTURE(g_slope_way);
    const char *path = "access_slope_test.dew";
    std::remove(path);
    dew_error_t *error = nullptr;
    auto *converter = dew_converter_create(path, strlen(path), dew_open_file_semantics_truncate, &error);
    REQUIRE(converter);
    dew_converter_file_convert_callbacks_t callbacks{};
    callbacks.pre_init = [](const char *, size_t, dew_error_t **) {
      dew_converter_file_pre_init_info_t info{};
      info.approximate_point_count = k_slope_total;
      info.found_point_count = 1;
      info.approximate_point_size_bytes = 12;
      info.scale[0] = info.scale[1] = info.scale[2] = 1.0;
      info.found_scale = 1;
      return info;
    };
    callbacks.init = [](const char *, size_t, dew_converter_header_t *header, dew_attributes_t *attributes, void **, dew_error_t **) {
      header->point_count = k_slope_total;
      for (int i = 0; i < 3; i++)
      {
        header->offset[i] = 0.0;
        header->scale[i] = 1.0;
        header->min[i] = 0.0;
        header->max[i] = double(k_slope_side * 2);
      }
      dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_i32, dew_components_3);
      g_slope_emitted = 0;
    };
    callbacks.convert_data = [](void *, const dew_converter_header_t *, const dew_attribute_t *, uint32_t, uint32_t max_points, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done, dew_error_t **) {
      const uint32_t n = std::min(k_slope_total - g_slope_emitted, max_points);
      for (uint32_t i = 0; i < n; i++)
      {
        const auto xyz = slope_point(g_slope_emitted + i);
        memcpy(static_cast<int32_t *>(buffers[0].data) + size_t(i) * 3, xyz.data(), sizeof(xyz));
      }
      g_slope_emitted += n;
      *points_read = n;
      *done = g_slope_emitted >= k_slope_total ? 1 : 0;
    };
    dew_converter_set_file_converter_callbacks(converter, callbacks);
    dew_converter_set_node_point_limit(converter, 300);
    dew_converter_str_buffer name{"slope", 5};
    dew_converter_add_data_file(converter, &name, 1);
    dew_converter_wait_idle(converter);
    REQUIRE(dew_converter_status(converter) == dew_conversion_status_completed);
    dew_converter_destroy(converter);

    dataset_handle_t dataset(path);
    REQUIRE(dataset.handle != nullptr);
    REQUIRE(dew_dataset_state(dataset.handle) == dew_dataset_ready);
    uint64_t lacking = 0;
    uint64_t outside = 0;
    for (int32_t y = 0; y < k_slope_side; y += 13)
    {
      for (int32_t x = 0; x < k_slope_side; x += 13)
      {
        dew_region_request_t spec{};
        spec.aabb_min[0] = x - 0.25;
        spec.aabb_min[1] = y - 0.25;
        spec.aabb_min[2] = -1.0;
        spec.aabb_max[0] = x + 9.25;
        spec.aabb_max[1] = y + 9.25;
        spec.aabb_max[2] = double(k_slope_side * 2);
        spec.lod_mode = dew_lod_full;
        spec.position_format = dew_position_r64_absolute;
        spec.clip_mode = dew_clip_point;
        auto *request = dew_dataset_request_region(dataset.handle, &spec, &error);
        REQUIRE(request != nullptr);
        REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
        dew_request_result_t result{};
        REQUIRE(dew_request_get_result(request, &result) == 1);
        const auto *positions = static_cast<const double *>(result.buffers[0].data);
        uint64_t inside = 0;
        for (uint64_t i = 0; i < result.point_count; i++)
          inside += positions[i * 3] > spec.aabb_min[0] && positions[i * 3] < spec.aabb_max[0] && positions[i * 3 + 1] > spec.aabb_min[1] && positions[i * 3 + 1] < spec.aabb_max[1];
        const auto expected = uint64_t(std::min(10, k_slope_side - x)) * uint64_t(std::min(10, k_slope_side - y));
        lacking += expected - std::min(inside, expected);
        outside += result.point_count - inside;
        dew_request_release(request);
      }
    }
    CHECK(lacking == 0);
    CHECK(outside == 0);
    std::remove(path);
  }
}

TEST_CASE("convert: a dropped attribute is not stored, and those round it keep their values")
{
  // The dropped one is in the middle and wider than its neighbour, so a buffer that ended up under
  // the wrong name would have other values or another size.
  static const char *k_dropped_path = "access_drop_test.dew";
  g_source = make_source();
  std::remove(k_dropped_path);
  auto *converter = dew_converter_create(k_dropped_path, strlen(k_dropped_path), dew_open_file_semantics_truncate, nullptr);
  REQUIRE(converter != nullptr);
  dew_converter_file_convert_callbacks_t callbacks{};
  callbacks.pre_init = pre_init;
  callbacks.init = [](const char *name, size_t size, dew_converter_header_t *header, dew_attributes_t *attributes, void **user, dew_error_t **error)
  {
    dew_attributes_t both;
    init(name, size, header, &both, user, error);
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ)), dew_type_i32, dew_components_3);
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_GPS_TIME, uint32_t(strlen(DEW_ATTRIBUTE_GPS_TIME)), dew_type_r64, dew_components_1);
    dew_attributes_add_attribute(attributes, DEW_ATTRIBUTE_INTENSITY, uint32_t(strlen(DEW_ATTRIBUTE_INTENSITY)), dew_type_u16, dew_components_1);
  };
  callbacks.convert_data = [](void *user, const dew_converter_header_t *header, const dew_attribute_t *attributes, uint32_t attribute_count, uint32_t most, dew_blob_t *buffers, uint32_t buffer_count, uint32_t *read, uint8_t *done, dew_error_t **error)
  {
    // The file's converter still sees everything it named.
    if (attribute_count != 3 || buffer_count != 3 || buffers[1].size < uint64_t(most) * sizeof(double))
    {
      *read = 0;
      *done = 1;
      return;
    }
    memset(buffers[1].data, 0xab, buffers[1].size);
    dew_blob_t two[] = {buffers[0], buffers[2]};
    convert_data(user, header, attributes, 2, most, two, 2, read, done, error);
  };
  dew_converter_set_file_converter_callbacks(converter, callbacks);
  dew_converter_set_node_point_limit(converter, 900);
  CHECK(dew_converter_drop_attribute(converter, DEW_ATTRIBUTE_XYZ, uint32_t(strlen(DEW_ATTRIBUTE_XYZ))) == 0);
  CHECK(dew_converter_drop_attribute(converter, DEW_ATTRIBUTE_GPS_TIME, uint32_t(strlen(DEW_ATTRIBUTE_GPS_TIME))) == 1);
  CHECK(dew_converter_drop_attribute(converter, "not there", 9) == 1);
  dew_converter_str_buffer file{"synthetic", 9};
  dew_converter_add_data_file(converter, &file, 1);
  dew_converter_wait_idle(converter);
  REQUIRE(dew_converter_status(converter) == dew_conversion_status_completed);
  dew_converter_destroy(converter);

  {
    dataset_handle_t dataset(k_dropped_path);
    REQUIRE(dataset.handle != nullptr);
    REQUIRE(dew_dataset_state(dataset.handle) == dew_dataset_ready);
    for (uint32_t i = 0; i < dew_dataset_attribute_count(dataset.handle); i++)
    {
      char name[64]{};
      dew_dataset_get_attribute_name(dataset.handle, i, name, sizeof(name));
      CHECK(std::string(name) != DEW_ATTRIBUTE_GPS_TIME);
    }
    const char *names[] = {DEW_ATTRIBUTE_INTENSITY};
    dew_region_request_t spec{};
    for (int i = 0; i < 3; i++)
    {
      spec.aabb_min[i] = -1.0;
      spec.aabb_max[i] = double(k_grid) + 1.0;
    }
    spec.lod_mode = dew_lod_full;
    spec.attribute_names = names;
    spec.attribute_count = 1;
    spec.position_format = dew_position_r64_absolute;
    spec.clip_mode = dew_clip_node;
    auto *request = dew_dataset_request_region(dataset.handle, &spec, nullptr);
    REQUIRE(request != nullptr);
    REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
    dew_request_result_t result{};
    REQUIRE(dew_request_get_result(request, &result) == 1);
    REQUIRE(result.point_count == k_point_count);
    const auto *positions = static_cast<const double *>(result.buffers[0].data);
    const auto *intensity = static_cast<const uint16_t *>(result.buffers[1].data);
    uint64_t wrong = 0;
    for (uint64_t i = 0; i < result.point_count; i++)
      wrong += intensity[i] != uint16_t(std::lround(positions[i * 3]) + std::lround(positions[i * 3 + 1]) * 8);
    CHECK(wrong == 0);
    dew_request_release(request);
  }
  std::remove(k_dropped_path);
}
