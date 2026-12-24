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

// Datasets as input: merged into a new one, or added to one that is finished.
//
// What comes out has to be the dataset a conversion of all of the original inputs would have made, point for
// point with every attribute. The original inputs are clouds in memory, which the datasets are converted
// from with callbacks of the test's own. The merging itself is done with the converter's built-in ones.

#include <doctest/doctest.h>

#include "index_format.hpp"
#include "input_dataset.hpp"
#include "tree.hpp"

#include <dew/access/query.h>
#include <dew/converter/converter.h>
#include <dew/core/default_attribute_names.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <tuple>
#include <vector>

using namespace dew::core;

namespace
{

constexpr const char *k_gps_time = "gps_time";
constexpr const char *k_extra = "extra";

struct cloud_t
{
  std::vector<std::array<int32_t, 3>> positions; // in steps of scale from offset
  double scale = 0.01;
  double offset[3] = {};
  bool extra = false;    // an attribute only some have
  bool no_color = false;
  bool wide_extra = false; // the same one, of another type

  [[nodiscard]] double at(size_t i, int axis) const { return double(positions[i][size_t(axis)]) * scale + offset[axis]; }
  // Every value says which point it belongs to.
  [[nodiscard]] uint16_t intensity(size_t i) const { return uint16_t(i * 31 + seed * 7919); }
  [[nodiscard]] double gps_time(size_t i) const { return double(seed) * 1e6 + double(i) * 0.125; }
  [[nodiscard]] std::array<uint16_t, 3> rgb(size_t i) const { return {uint16_t(i), uint16_t(i >> 3), uint16_t(seed)}; }
  [[nodiscard]] uint8_t extra_of(size_t i) const { return uint8_t(i % 250 + 1); }
  uint32_t seed = 0;
};

std::map<std::string, cloud_t> g_clouds;

// Points strewn over a box, more of them in one corner so that the octree is of uneven depth.
void make_cloud(const std::string &name, uint32_t seed, uint32_t count, std::array<double, 3> from, std::array<double, 3> size, const std::function<void(cloud_t &)> &change = {})
{
  cloud_t cloud;
  cloud.seed = seed;
  if (change)
    change(cloud);
  std::mt19937 random(seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for (uint32_t i = 0; i < count; i++)
  {
    auto &p = cloud.positions.emplace_back();
    const double shrink = i % 4 == 0 ? 0.05 : 1.0;
    for (size_t n = 0; n < 3; n++)
      p[n] = int32_t(std::lround((from[n] + unit(random) * size[n] * shrink - cloud.offset[n]) / cloud.scale));
  }
  g_clouds[name] = std::move(cloud);
}

struct cloud_reader_t
{
  const cloud_t *cloud;
  size_t given = 0;
};

dew_converter_file_convert_callbacks_t cloud_callbacks()
{
  dew_converter_file_convert_callbacks_t callbacks{};
  callbacks.pre_init = [](const char *name, size_t size, dew_error_t **) {
    const auto &cloud = g_clouds.at(std::string(name, size));
    dew_converter_file_pre_init_info_t info{};
    for (int n = 0; n < 3; n++)
    {
      info.aabb_min[n] = 1e30;
      for (size_t i = 0; i < cloud.positions.size(); i++)
        info.aabb_min[n] = std::min(info.aabb_min[n], cloud.at(i, n));
      info.scale[n] = cloud.scale;
    }
    info.found_aabb_min = info.found_scale = info.found_point_count = 1;
    info.approximate_point_count = cloud.positions.size();
    info.approximate_point_size_bytes = 30;
    return info;
  };
  callbacks.init = [](const char *name, size_t size, dew_converter_header_t *header, dew_attributes_t *attributes, void **user_ptr, dew_error_t **) {
    const auto &cloud = g_clouds.at(std::string(name, size));
    header->point_count = cloud.positions.size();
    for (int n = 0; n < 3; n++)
    {
      header->offset[n] = 0.0;
      header->scale[n] = 1.0;
      header->min[n] = -1e30;
      header->max[n] = 1e30;
    }
    const auto add = [attributes](const char *attribute, dew_type_t type, dew_components_t components) { dew_attributes_add_attribute(attributes, attribute, uint32_t(strlen(attribute)), type, components); };
    add(DEW_ATTRIBUTE_XYZ, dew_type_r64, dew_components_3);
    add(DEW_ATTRIBUTE_INTENSITY, dew_type_u16, dew_components_1);
    if (cloud.extra)
      add(k_extra, cloud.wide_extra ? dew_type_u32 : dew_type_u8, dew_components_1);
    add(k_gps_time, dew_type_r64, dew_components_1);
    if (!cloud.no_color)
      add(DEW_ATTRIBUTE_RGB, dew_type_u16, dew_components_3);
    *user_ptr = new cloud_reader_t{&cloud};
  };
  callbacks.convert_data = [](void *user_ptr, const dew_converter_header_t *, const dew_attribute_t *attributes, uint32_t attribute_count, uint32_t max_points, dew_blob_t *buffers, uint32_t, uint32_t *points_read, uint8_t *done,
                              dew_error_t **) {
    auto &reader = *static_cast<cloud_reader_t *>(user_ptr);
    const auto &cloud = *reader.cloud;
    const auto n = uint32_t(std::min<size_t>(max_points, cloud.positions.size() - reader.given));
    for (uint32_t a = 0; a < attribute_count; a++)
    {
      const std::string name(attributes[a].name, attributes[a].name_size);
      const auto put = [&, target = static_cast<uint8_t *>(buffers[a].data)](uint32_t i, const auto &value) { memcpy(target + size_t(i) * sizeof(value), &value, sizeof(value)); };
      for (uint32_t i = 0; i < n; i++)
      {
        const size_t p = reader.given + i;
        if (name == DEW_ATTRIBUTE_XYZ)
          put(i, std::array<double, 3>{cloud.at(p, 0), cloud.at(p, 1), cloud.at(p, 2)});
        else if (name == DEW_ATTRIBUTE_INTENSITY)
          put(i, cloud.intensity(p));
        else if (name == k_gps_time)
          put(i, cloud.gps_time(p));
        else if (name == DEW_ATTRIBUTE_RGB)
          put(i, cloud.rgb(p));
        else if (cloud.wide_extra)
          put(i, uint32_t(cloud.extra_of(p)));
        else
          put(i, cloud.extra_of(p));
      }
    }
    reader.given += n;
    *points_read = n;
    *done = reader.given == cloud.positions.size() ? 1 : 0;
  };
  callbacks.destroy_user_ptr = [](void *user_ptr) { delete static_cast<cloud_reader_t *>(user_ptr); };
  return callbacks;
}

struct result_t
{
  bool ok = false;
  std::vector<std::string> errors;
  std::vector<std::string> warnings;
  uint32_t input_files = 0;

  [[nodiscard]] static bool contains(const std::vector<std::string> &messages, const char *text)
  {
    return std::ranges::any_of(messages, [text](const std::string &m) { return m.find(text) != std::string::npos; });
  }
};

struct options_t
{
  bool clouds = false; // the inputs are clouds, and not files
  bool add = false;    // to what is there
  bool known_only = false;
  uint32_t node_points = 500;
  uint64_t chunk_bytes = 60 * 1024;
};

result_t convert(const std::string &path, const std::vector<std::string> &inputs, const options_t &options)
{
  struct messages_t
  {
    std::mutex mutex;
    result_t result;
  } messages;
  dew_error_t *error = nullptr;
  auto *converter = dew_converter_create(path.c_str(), path.size(), options.add ? dew_open_file_semantics_open_existing : dew_open_file_semantics_truncate, &error);
  REQUIRE(converter != nullptr);
  if (options.clouds)
    dew_converter_set_file_converter_callbacks(converter, cloud_callbacks());
  dew_converter_runtime_callbacks_t callbacks{};
  callbacks.warning = [](void *user_ptr, const char *message) {
    auto &m = *static_cast<messages_t *>(user_ptr);
    std::unique_lock<std::mutex> lock(m.mutex);
    m.result.warnings.emplace_back(message);
  };
  callbacks.error = [](void *user_ptr, const dew_error_t *e) {
    auto &m = *static_cast<messages_t *>(user_ptr);
    int code = 0;
    const char *text = nullptr;
    size_t size = 0;
    dew_error_get_info(e, &code, &text, &size);
    std::unique_lock<std::mutex> lock(m.mutex);
    m.result.errors.emplace_back(text, size);
  };
  dew_converter_set_runtime_callbacks(converter, callbacks, &messages);
  if (!options.add)
  {
    dew_converter_set_node_point_limit(converter, options.node_points);
    dew_converter_set_read_chunk_bytes(converter, options.chunk_bytes);
  }
  if (options.known_only)
    dew_converter_set_known_attributes_only(converter, 1);
  std::vector<dew_converter_str_buffer> buffers;
  for (auto &input : inputs)
    buffers.push_back({input.c_str(), uint32_t(input.size())});
  dew_converter_add_data_file(converter, buffers.data(), uint32_t(buffers.size()));
  dew_converter_wait_idle(converter);
  messages.result.ok = dew_converter_status(converter) == dew_conversion_status_completed;
  dew_converter_stats_t stats{};
  if (dew_converter_get_compression_stats(converter, &stats))
    messages.result.input_files = stats.input_file_count;
  dew_converter_destroy(converter);
  return std::move(messages.result);
}

void make_dataset(const std::string &path, const std::vector<std::string> &clouds)
{
  std::remove(path.c_str());
  REQUIRE(convert(path, clouds, {.clouds = true}).ok);
}

// position in millimetres, intensity, gps time, colour, extra
using point_t = std::tuple<std::array<int64_t, 3>, uint16_t, double, std::array<uint16_t, 3>, uint32_t>;

struct region_t
{
  double min[3] = {-1e7, -1e7, -1e7};
  double max[3] = {1e8, 1e8, 1e8};
};

std::vector<point_t> query(const std::string &path, const region_t &region = {})
{
  dew_error_t *error = nullptr;
  auto *dataset = dew_dataset_create(path.c_str(), uint32_t(path.size()), nullptr, 0, nullptr, nullptr, &error);
  REQUIRE(dataset != nullptr);
  REQUIRE(dew_dataset_wait_ready(dataset, -1) == dew_dataset_ready);
  const char *attributes[] = {DEW_ATTRIBUTE_INTENSITY, k_gps_time, DEW_ATTRIBUTE_RGB, k_extra};
  dew_region_request_t spec{};
  memcpy(spec.aabb_min, region.min, sizeof(region.min));
  memcpy(spec.aabb_max, region.max, sizeof(region.max));
  spec.lod_mode = dew_lod_full;
  spec.clip_mode = dew_clip_point;
  spec.attribute_names = attributes;
  spec.attribute_count = 4;
  spec.position_format = dew_position_r64_absolute;
  auto *request = dew_dataset_request_region(dataset, &spec, nullptr);
  REQUIRE(request != nullptr);
  REQUIRE(dew_request_wait(request, -1) == dew_request_completed);
  dew_request_result_t result{};
  REQUIRE(dew_request_get_result(request, &result) == 1);
  std::vector<point_t> out(result.point_count);
  for (uint32_t b = 0; b < result.buffer_count; b++)
  {
    const auto &buffer = result.buffers[b];
    const auto each = [&]<typename T>(T, const auto &put) {
      for (uint64_t i = 0; i < result.point_count && buffer.data; i++)
      {
        T value;
        memcpy(&value, static_cast<const uint8_t *>(buffer.data) + i * sizeof(T), sizeof(T));
        put(out[i], value);
      }
    };
    const std::string name = buffer.name;
    if (name == DEW_ATTRIBUTE_XYZ)
      each(std::array<double, 3>{}, [](point_t &p, const std::array<double, 3> &v) { std::ranges::transform(v, std::get<0>(p).begin(), [](double c) { return int64_t(std::llround(c * 1000.0)); }); });
    else if (name == DEW_ATTRIBUTE_INTENSITY)
      each(uint16_t{}, [](point_t &p, uint16_t v) { std::get<1>(p) = v; });
    else if (name == k_gps_time)
      each(double{}, [](point_t &p, double v) { std::get<2>(p) = v; });
    else if (name == DEW_ATTRIBUTE_RGB)
      each(std::array<uint16_t, 3>{}, [](point_t &p, const std::array<uint16_t, 3> &v) { std::get<3>(p) = v; });
    else if (name == k_extra && buffer.type == dew_type_u32)
      each(uint32_t{}, [](point_t &p, uint32_t v) { std::get<4>(p) = v; });
    else if (name == k_extra)
      each(uint8_t{}, [](point_t &p, uint8_t v) { std::get<4>(p) = v; });
  }
  dew_request_release(request);
  dew_dataset_close(dataset);
  std::ranges::sort(out);
  return out;
}

std::vector<point_t> points_of(const std::vector<std::string> &clouds)
{
  std::vector<point_t> out;
  for (auto &name : clouds)
  {
    const auto &cloud = g_clouds.at(name);
    for (size_t i = 0; i < cloud.positions.size(); i++)
    {
      std::array<int64_t, 3> position;
      for (int n = 0; n < 3; n++)
        position[size_t(n)] = std::llround(cloud.at(i, n) * 1000.0);
      out.emplace_back(position, cloud.intensity(i), cloud.gps_time(i), cloud.no_color ? std::array<uint16_t, 3>{} : cloud.rgb(i), cloud.extra ? cloud.extra_of(i) : 0);
    }
  }
  std::ranges::sort(out);
  return out;
}

// The whole of both, and boxes of them, which go through the tree and not only the leaves.
void check_same(const std::string &path, const std::string &expected)
{
  const auto all = query(path);
  CHECK(all.size() == query(expected).size());
  CHECK(all == query(expected));
  for (const region_t &region : {region_t{{0, 0, 0}, {30, 30, 5}}, region_t{{40, 10, -5}, {130, 60, 9}}, region_t{{205, 0, 0}, {240, 90, 4}}})
    CHECK(query(path, region) == query(expected, region));
}

std::vector<char> read_file(const std::string &path)
{
  std::ifstream file(path, std::ios::binary);
  REQUIRE(file.good());
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// The clouds most cases use: two side by side, two over both of them, one apart from the rest.
void make_clouds()
{
  g_clouds.clear();
  make_cloud("west", 1, 20000, {0, 0, 0}, {100, 100, 10});
  make_cloud("east", 2, 20000, {100, 0, 0}, {100, 100, 10});
  make_cloud("over", 3, 15000, {50, 20, -3}, {100, 50, 20});
  make_cloud("far", 4, 9000, {4000, -3000, 100}, {50, 50, 10});
}

struct files_t
{
  std::vector<std::string> names;
  ~files_t()
  {
    std::error_code error;
    for (auto &name : names)
      std::filesystem::remove(name, error);
  }
};

} // namespace

TEST_CASE("merge: datasets into a new one are what their inputs would have made")
{
  const files_t files{{"merge_a.dew", "merge_b.dew", "merge_out.dew", "merge_direct.dew"}};
  make_clouds();
  make_dataset("merge_a.dew", {"west", "far"});
  make_dataset("merge_b.dew", {"east", "over"}); // which lies over west, too
  const auto a = read_file("merge_a.dew"), b = read_file("merge_b.dew");

  const auto result = convert("merge_out.dew", {"merge_a.dew", "merge_b.dew"}, {});
  for (auto &error : result.errors)
    MESSAGE(error);
  REQUIRE(result.ok);
  CHECK(result.input_files == 2);
  make_dataset("merge_direct.dew", {"west", "far", "east", "over"});
  CHECK(query("merge_out.dew") == points_of({"west", "far", "east", "over"}));
  check_same("merge_out.dew", "merge_direct.dew");

  CHECK(read_file("merge_a.dew") == a);
  CHECK(read_file("merge_b.dew") == b);

  // And what comes out is a dataset like any other, to be merged in turn.
  const files_t more{{"merge_again.dew"}};
  make_dataset("merge_a.dew", {"west"});
  REQUIRE(convert("merge_again.dew", {"merge_out.dew"}, {.node_points = 3000}).ok);
  CHECK(query("merge_again.dew") == points_of({"west", "far", "east", "over"}));
}

TEST_CASE("merge: a dataset is added to a finished one, in place")
{
  const files_t files{{"merge_into.dew", "merge_from.dew", "merge_direct.dew"}};
  make_clouds();
  make_dataset("merge_into.dew", {"west", "far"});
  make_dataset("merge_from.dew", {"east", "over"});
  const auto from = read_file("merge_from.dew");
  REQUIRE(convert("merge_into.dew", {"merge_from.dew"}, {.add = true}).ok);
  make_dataset("merge_direct.dew", {"west", "far", "east", "over"});
  check_same("merge_into.dew", "merge_direct.dew");
  CHECK(query("merge_into.dew") == points_of({"west", "far", "east", "over"}));
  CHECK(read_file("merge_from.dew") == from);
}

TEST_CASE("merge: datasets of another scale, and another origin")
{
  const files_t files{{"merge_fine.dew", "merge_coarse.dew", "merge_low.dew", "merge_out.dew"}};
  make_clouds();
  make_cloud("fine", 5, 12000, {20, 20, 0}, {90, 40, 10}, [](cloud_t &c) {
    c.scale = 0.001;
    c.offset[0] = 17.0002;
  });
  make_cloud("low", 6, 8000, {-25000, 10, 0}, {40, 40, 10}); // below where a dataset begins if nobody says otherwise
  make_dataset("merge_fine.dew", {"fine"});
  make_dataset("merge_coarse.dew", {"west"});
  make_dataset("merge_low.dew", {"low"});

  // The finest scale is the new dataset's, so nothing is rounded.
  REQUIRE(convert("merge_out.dew", {"merge_coarse.dew", "merge_fine.dew", "merge_low.dew"}, {}).ok);
  CHECK(query("merge_out.dew") == [] {
    make_dataset("merge_fine.dew", {"west", "fine", "low"});
    return query("merge_fine.dew");
  }());

  // Into the coarser one, positions are rounded to its steps and no further.
  make_dataset("merge_fine.dew", {"fine"});
  const auto result = convert("merge_coarse.dew", {"merge_fine.dew"}, {.add = true});
  REQUIRE(result.ok);
  CHECK(result_t::contains(result.warnings, "finer scale"));
  auto by_time = query("merge_coarse.dew");
  auto expected = points_of({"west", "fine"});
  const auto time = [](const point_t &p) { return std::get<2>(p); };
  std::ranges::sort(by_time, {}, time);
  std::ranges::sort(expected, {}, time);
  REQUIRE(by_time.size() == expected.size());
  int64_t furthest = 0;
  uint32_t other_attributes = 0;
  for (size_t i = 0; i < expected.size(); i++)
  {
    for (size_t n = 0; n < 3; n++)
      furthest = std::max(furthest, std::abs(std::get<0>(by_time[i])[n] - std::get<0>(expected[i])[n]));
    std::get<0>(by_time[i]) = std::get<0>(expected[i]);
    other_attributes += by_time[i] != expected[i];
  }
  CHECK(furthest <= 6); // half a step of a centimetre, which the finer dataset has rounded before
  CHECK(other_attributes == 0);

  // Nothing can lie below a dataset's origin, which it keeps.
  const auto before = read_file("merge_coarse.dew");
  const auto refused = convert("merge_coarse.dew", {"merge_low.dew"}, {.add = true});
  CHECK(!refused.ok);
  CHECK(result_t::contains(refused.errors, "merge_low.dew: has points below"));
  CHECK(read_file("merge_coarse.dew") == before);
}

TEST_CASE("merge: datasets with other attributes")
{
  const files_t files{{"merge_a.dew", "merge_b.dew", "merge_out.dew"}};
  make_clouds();
  bool wide = false;
  SUBCASE("of one type") {}
  SUBCASE("of two") { wide = true; }
  make_cloud("extra", 7, 14000, {10, 10, 0}, {120, 60, 10}, [](cloud_t &c) { c.extra = true; });
  make_cloud("grey", 8, 9000, {150, 10, 0}, {90, 60, 10}, [wide](cloud_t &c) {
    c.no_color = true;
    c.extra = c.wide_extra = wide;
  });
  make_dataset("merge_a.dew", {"west"});
  make_dataset("merge_b.dew", {"extra", "grey"}); // so one of these has them mixed already
  if (!wide)
  {
    REQUIRE(convert("merge_out.dew", {"merge_a.dew", "merge_b.dew"}, {}).ok);
    CHECK(query("merge_out.dew") == points_of({"west", "extra", "grey"}));
  }
  else
  {
    // How two types of one name are stored is the converter's affair, but it is the same either way.
    REQUIRE(convert("merge_out.dew", {"merge_b.dew"}, {}).ok);
    CHECK(query("merge_out.dew").size() == points_of({"extra", "grey"}).size());
  }

  const auto result = convert("merge_a.dew", {"merge_b.dew"}, {.add = true, .known_only = true});
  REQUIRE(result.ok);
  CHECK(result_t::contains(result.warnings, "no attribute 'extra'"));
  auto expected = points_of({"west", "extra", "grey"});
  for (auto &p : expected)
    std::get<4>(p) = 0;
  std::ranges::sort(expected);
  CHECK(query("merge_a.dew") == expected);
}

TEST_CASE("merge: a dataset the size of several parts")
{
  const files_t files{{"merge_big.dew", "merge_out.dew"}};
  g_clouds.clear();
  // Dense in one place and thin in another, and more than is read as one input.
  make_cloud("dense", 9, 5000000, {0, 0, 0}, {300, 300, 30});
  make_cloud("thin", 10, 200000, {-2000, -2000, 0}, {6000, 6000, 30});
  std::remove("merge_big.dew");
  REQUIRE(convert("merge_big.dew", {"dense", "thin"}, {.clouds = true, .node_points = 40000, .chunk_bytes = 8 << 20}).ok);
  dew_error_t error;
  {
    const auto dataset = dew::converter::open_input_dataset("merge_big.dew", error);
    REQUIRE(dataset != nullptr);
    CHECK(dataset->parts.size() > 3);
    CHECK(dataset->point_count == 5200000);
    MESSAGE(dataset->parts.size(), " parts");
    CHECK(dataset->sources == std::vector<std::string>{"dense", "thin"});
  }
  const auto result = convert("merge_out.dew", {"merge_big.dew"}, {.node_points = 60000, .chunk_bytes = 8 << 20});
  REQUIRE(result.ok);
  CHECK(result.input_files == 1);
  CHECK(query("merge_out.dew") == points_of({"dense", "thin"}));
}

TEST_CASE("merge: what is there already is not added again")
{
  const files_t files{{"merge_into.dew", "merge_from.dew", "merge_copy.dew", "merge_outer.dew"}};
  make_clouds();
  make_dataset("merge_into.dew", {"west"});
  make_dataset("merge_from.dew", {"east", "over"});
  REQUIRE(convert("merge_into.dew", {"merge_from.dew"}, {.add = true}).ok);
  const auto merged = points_of({"west", "east", "over"});
  REQUIRE(query("merge_into.dew") == merged);

  SUBCASE("the same dataset")
  {
    const auto result = convert("merge_into.dew", {"merge_from.dew"}, {.add = true});
    CHECK(result.ok);
    CHECK(result_t::contains(result.warnings, "1 of 1 inputs"));
  }
  SUBCASE("the same dataset by another name")
  {
    std::filesystem::copy_file("merge_from.dew", "merge_copy.dew", std::filesystem::copy_options::overwrite_existing);
    const auto result = convert("merge_into.dew", {"merge_copy.dew"}, {.add = true});
    CHECK(result.ok);
    CHECK(result_t::contains(result.warnings, "1 of 1 inputs"));
  }
  SUBCASE("what it was made from")
  {
    const auto result = convert("merge_into.dew", {"east", "over"}, {.clouds = true, .add = true});
    CHECK(result.ok);
    CHECK(result_t::contains(result.warnings, "2 of 2 inputs"));
  }
  SUBCASE("another dataset made from the same")
  {
    make_dataset("merge_copy.dew", {"over", "west"});
    const auto result = convert("merge_into.dew", {"merge_copy.dew"}, {.add = true});
    CHECK(result.ok);
    CHECK(result_t::contains(result.warnings, "all in the dataset already"));
  }
  SUBCASE("the same dataset in another")
  {
    REQUIRE(convert("merge_outer.dew", {"merge_from.dew"}, {}).ok);
    const auto result = convert("merge_into.dew", {"merge_outer.dew"}, {.add = true});
    CHECK(result.ok);
    CHECK(result_t::contains(result.warnings, "all in the dataset already"));
  }
  SUBCASE("the same dataset, with more in it")
  {
    REQUIRE(convert("merge_from.dew", {"far"}, {.clouds = true, .add = true}).ok);
    const auto result = convert("merge_into.dew", {"merge_from.dew"}, {.add = true});
    CHECK(result.ok);
    CHECK(result_t::contains(result.warnings, "has changed since it was added: 1 of its 3 inputs"));
  }
  CHECK(query("merge_into.dew") == merged);
}

TEST_CASE("merge: a dataset with some inputs in common is added, with a warning")
{
  const files_t files{{"merge_into.dew", "merge_from.dew"}};
  make_clouds();
  make_dataset("merge_into.dew", {"west", "over"});
  make_dataset("merge_from.dew", {"east", "over"});
  const auto result = convert("merge_into.dew", {"merge_from.dew"}, {.add = true});
  CHECK(result.ok);
  CHECK(result_t::contains(result.warnings, "1 of the 2 inputs"));
  CHECK(query("merge_into.dew") == points_of({"west", "over", "east", "over"}));
}

TEST_CASE("merge: a dataset is not an input of itself")
{
  const files_t files{{"merge_self.dew", "merge_from.dew"}};
  make_clouds();
  make_dataset("merge_self.dew", {"west"});
  make_dataset("merge_from.dew", {"east"});
  const auto before = read_file("merge_self.dew");
  const auto spelled = (std::filesystem::absolute(".") / "." / "merge_self.dew").string();
  for (const std::string &name : {std::string("merge_self.dew"), std::string("./merge_self.dew"), spelled})
  {
    const auto result = convert("merge_self.dew", {"merge_from.dew", name}, {.add = true});
    CHECK(!result.ok);
    CHECK(result_t::contains(result.errors, "cannot be an input of it"));
    CHECK(result_t::contains(result.errors, "Nothing was added"));
    CHECK(read_file("merge_self.dew") == before);
  }
  CHECK(dew::converter::is_same_file("merge_self.dew", spelled));
  CHECK(!dew::converter::is_same_file("merge_self.dew", "merge_from.dew"));
  CHECK(!dew::converter::is_same_file("merge_self.dew", "merge_not_there.dew"));
}

TEST_CASE("merge: an input that is unfinished or broken leaves the dataset as it was")
{
  const files_t files{{"merge_into.dew", "merge_from.dew", "merge_good.dew"}};
  make_clouds();
  make_dataset("merge_into.dew", {"west"});
  make_dataset("merge_good.dew", {"far"});
  make_dataset("merge_from.dew", {"east", "over"});
  auto bytes = read_file("merge_from.dew");
  const char *expected = nullptr;
  bool index_kept = true;
  SUBCASE("nothing committed yet")
  {
    std::fill_n(bytes.begin(), 128, char(0));
    expected = "merge_from.dew: is not a dataset, or is from a conversion that was not finished";
  }
  SUBCASE("interrupted")
  {
    // The state of a checkpoint on the way: readable, and short of what lies above the watermark.
    storage_location_t locations[5];
    REQUIRE(deserialize_index(reinterpret_cast<const uint8_t *>(bytes.data()), k_serialized_index_size, locations[0], locations[1], locations[2], locations[3], locations[4]).code == 0);
    const auto &location = locations[2];
    std::unique_ptr<uint8_t[]> data(new uint8_t[location.size]);
    memcpy(data.get(), bytes.data() + location.offset, location.size);
    tree_registry_t registry;
    REQUIRE(tree_registry_deserialize(data, location.size, registry).code == 0);
    registry.lod_watermark.data[2] = 0;
    const auto changed = tree_registry_serialize(registry);
    REQUIRE(uint32_t(changed.size) == location.size);
    memcpy(bytes.data() + location.offset, changed.data.get(), location.size);
    expected = "merge_from.dew: is from a conversion that was not finished";
  }
  SUBCASE("cut short")
  {
    bytes.resize(bytes.size() / 2);
    expected = "merge_from.dew";
  }
  SUBCASE("empty")
  {
    bytes.clear();
    expected = "merge_from.dew: is not a dataset";
  }
  SUBCASE("not there")
  {
    expected = "merge_from.dew: cannot be opened";
    index_kept = false;
  }
  SUBCASE("points damaged")
  {
    // The first units in the file are the points, or the space of chunks that have been let go of.
    dew_error_t error;
    const auto dataset = dew::converter::open_input_dataset("merge_from.dew", error);
    REQUIRE(dataset != nullptr);
    const auto &location = dataset->parts.back().runs.back().locations.back();
    std::fill_n(bytes.begin() + std::ptrdiff_t(location.offset) + 16, location.size - 16, char(0xee));
    expected = "merge_from.dew";
  }
  if (index_kept)
    std::ofstream("merge_from.dew", std::ios::binary).write(bytes.data(), std::streamsize(bytes.size()));
  else
    std::remove("merge_from.dew");

  const auto points = query("merge_into.dew");
  const auto result = convert("merge_into.dew", {"merge_good.dew", "merge_from.dew"}, {.add = true});
  CHECK(!result.ok);
  CHECK(result_t::contains(result.errors, expected));
  CHECK(result_t::contains(result.errors, "Nothing was added"));
  CHECK(query("merge_into.dew") == points);
  // And it can still be added to.
  REQUIRE(convert("merge_into.dew", {"merge_good.dew"}, {.add = true}).ok);
  CHECK(query("merge_into.dew") == points_of({"west", "far"}));
}

TEST_CASE("merge: datasets and other files in one conversion")
{
  const files_t files{{"merge_a.dew", "merge_b.ply", "merge_out.dew"}};
  make_clouds();
  make_dataset("merge_a.dew", {"west"});
  {
    std::ofstream ply("merge_b.ply", std::ios::binary);
    ply << "ply\nformat ascii 1.0\nelement vertex 3\nproperty double x\nproperty double y\nproperty double z\nproperty ushort intensity\nend_header\n1 2 3 4\n5 6 7 8\n500 600 7 9\n";
  }
  REQUIRE(convert("merge_out.dew", {"merge_a.dew", "merge_b.ply"}, {}).ok);
  auto all = query("merge_out.dew");
  CHECK(all.size() == 20003);
  CHECK(std::ranges::any_of(all, [](const point_t &p) { return std::get<0>(p) == std::array<int64_t, 3>{500000, 600000, 7000} && std::get<1>(p) == 9; }));
  std::erase_if(all, [](const point_t &p) { return std::get<2>(p) == 0.0; });
  CHECK(all == query("merge_a.dew"));
}
