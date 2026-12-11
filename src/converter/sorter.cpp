/************************************************************************
** dewfall - point cloud management software.
** Copyright (C) 2021  Jørgen Lind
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
#include "sorter.hpp"
#include "attributes_configs.hpp"
#include "error.hpp"
#include "input_header.hpp"
#include "morton.hpp"
#include "morton_tree_coordinate_transform.hpp"

#include <dew/core/default_attribute_names.h>

#include "type_from_type.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <type_traits>
#include <vector>

#include <fmt/printf.h>

#include <assert.h>

namespace dew::converter
{
using namespace dew::core;
template <typename T>
struct vec_t
{
  T data[3];
};

template <typename T1, size_t C1, typename T2, size_t C2>
  typename std::enable_if < C2<C1>::type assert_morton_downcast(uint32_t point_count, const morton::morton_t<T1, C1> *source_morton)
{
  T1 mask[C1 - C2];
  for (int i = 0; i < int(C1 - C2); i++)
  {
    mask[i] = source_morton[0].data[C2 + i];
  }
  for (uint32_t i = 0; i < point_count; i++)
  {
    for (int j = 0; j < int(C1 - C2); j++)
    {
      assert(source_morton[i].data[C2 + j] == mask[j]);
    }
  }
}

template <typename T1, size_t C1, typename T2, size_t C2>
typename std::enable_if<C1 <= C2>::type assert_morton_downcast(uint32_t point_count, const morton::morton_t<T1, C1> *source_morton)
{
  (void)point_count;
  (void)source_morton;
}

template <typename INDEX_T, typename T1, size_t C1, typename T2, size_t C2>
typename std::enable_if<(sizeof(morton::morton_t<T1, C1>) > sizeof(morton::morton_t<T2, C2>))>::type downcast_point_buffer(const INDEX_T *indecies_begin, const std::unique_ptr<uint8_t[]> &source, uint32_t source_size,
                                                                                                                           std::unique_ptr<uint8_t[]> &target, uint32_t &target_size)
{
  uint32_t point_count = source_size / sizeof(morton::morton_t<T1, C1>);
  target_size = point_count * sizeof(morton::morton_t<T2, C2>);
  target.reset(new uint8_t[target_size]);
  const morton::morton_t<T1, C1> *source_morton = reinterpret_cast<const morton::morton_t<T1, C1> *>(source.get());
  morton::morton_t<T2, C2> *target_morton = reinterpret_cast<morton::morton_t<T2, C2> *>(target.get());

#ifndef NDEBUG
  assert_morton_downcast<T1, C1, T2, C2>(point_count, source_morton);
#endif

  for (uint32_t i = 0; i < point_count; i++)
  {
    morton::morton_downcast(source_morton[indecies_begin[i]], target_morton[i]);
  }
}

template <typename INDEX_T, typename T1, size_t C1, typename T2, size_t C2>
typename std::enable_if<(sizeof(morton::morton_t<T1, C1>) <= sizeof(morton::morton_t<T2, C2>))>::type downcast_point_buffer(const INDEX_T *indecies_begin, const std::unique_ptr<uint8_t[]> &source, uint32_t source_size,
                                                                                                                            std::unique_ptr<uint8_t[]> &target, uint32_t &target_size)
{
  (void)indecies_begin;
  (void)source;
  (void)source_size;
  (void)target;
  (void)target_size;
}

bool fuzzy_comp(const int (&a)[3], const int (&b)[3])
{
  for (int i = 0; i < 3; i++)
  {
    int n = a[i];
    int m = b[i];
    if (m < n)
      std::swap(n, m);
    if (n < m - 1)
      return false;
    if (m > n + 1)
      return false;
  }
  return true;
}

template <typename index_iterator, typename value_iterator>
void reorder_into_target(uint32_t count, const index_iterator indecies, const value_iterator value, value_iterator target)
{
  for (uint64_t i = 0; i < count; i++)
  {
    target[i] = value[indecies[i]];
  }
}

template <typename order_iterator, typename value_iterator>
void reorderVectorInPlace(order_iterator indecies_begin, order_iterator indecies_end, value_iterator values)
{
  size_t count = indecies_end - indecies_begin;
  std::vector<bool> visited(count, false);

  for (size_t i = 0; i < count; ++i)
  {
    // If it's already visited, skip
    if (visited[i])
      continue;

    auto nextIndex = indecies_begin[i];
    auto valueToPlace = values[i];

    while (!visited[nextIndex])
    {
      visited[nextIndex] = true;

      // Swap the value to place with the value at the target index
      auto temp = values[nextIndex];
      values[nextIndex] = valueToPlace;
      valueToPlace = temp;

      nextIndex = indecies_begin[nextIndex];
    }
  }
}

template <typename INDEX_T, size_t C, typename T>
void reorder_buffer_two(uint32_t count, const INDEX_T *indecies_begin, const void *source, std::unique_ptr<uint8_t[]> &target, uint32_t &target_size)
{
  using copy_t = std::array<T, C>;
  const copy_t *source_data = reinterpret_cast<const copy_t *>(source);
  target_size = count * sizeof(copy_t);
  target.reset(new uint8_t[target_size]);
  copy_t *target_data = reinterpret_cast<copy_t *>(target.get());
  for (uint32_t i = 0; i < count; i++)
  {
    memcpy(target_data + i, source_data + indecies_begin[i], sizeof(copy_t));
  }
}

template <typename INDEX_T, size_t C, typename T>
void reorder_buffer_two_into(uint32_t count, const INDEX_T *indecies_begin, const void *source, uint8_t *target)
{
  using copy_t = std::array<T, C>;
  const copy_t *source_data = reinterpret_cast<const copy_t *>(source);
  copy_t *target_data = reinterpret_cast<copy_t *>(target);
  for (uint32_t i = 0; i < count; i++)
  {
    memcpy(target_data + i, source_data + indecies_begin[i], sizeof(copy_t));
  }
}

template <typename INDEX_T, size_t C>
void reorder_buffer_one(uint32_t count, const INDEX_T *indecies_begin, std::pair<dew_type_t, dew_components_t> format, const void *source, std::unique_ptr<uint8_t[]> &target, uint32_t &target_size)
{
  switch (format.first)
  {
  case dew_type_u8:
    reorder_buffer_two<INDEX_T, C, uint8_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_i8:
    reorder_buffer_two<INDEX_T, C, int8_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_u16:
    reorder_buffer_two<INDEX_T, C, uint16_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_i16:
    reorder_buffer_two<INDEX_T, C, int16_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_u32:
    reorder_buffer_two<INDEX_T, C, uint32_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_i32:
    reorder_buffer_two<INDEX_T, C, int32_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_m32:
    reorder_buffer_two<INDEX_T, C, morton::morton32_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_r32:
    reorder_buffer_two<INDEX_T, C, float>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_u64:
    reorder_buffer_two<INDEX_T, C, uint64_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_i64:
    reorder_buffer_two<INDEX_T, C, int64_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_m64:
    reorder_buffer_two<INDEX_T, C, morton::morton64_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_r64:
    reorder_buffer_two<INDEX_T, C, double>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_m128:
    reorder_buffer_two<INDEX_T, C, morton::morton128_t>(count, indecies_begin, source, target, target_size);
    break;
  case dew_type_m192:
    reorder_buffer_two<INDEX_T, C, morton::morton192_t>(count, indecies_begin, source, target, target_size);
    break;
  }
}

template <typename INDEX_T, size_t C>
void reorder_buffer_one_into(uint32_t count, const INDEX_T *indecies_begin, std::pair<dew_type_t, dew_components_t> format, const void *source, uint8_t *target)
{
  switch (format.first)
  {
  case dew_type_u8:
    reorder_buffer_two_into<INDEX_T, C, uint8_t>(count, indecies_begin, source, target);
    break;
  case dew_type_i8:
    reorder_buffer_two_into<INDEX_T, C, int8_t>(count, indecies_begin, source, target);
    break;
  case dew_type_u16:
    reorder_buffer_two_into<INDEX_T, C, uint16_t>(count, indecies_begin, source, target);
    break;
  case dew_type_i16:
    reorder_buffer_two_into<INDEX_T, C, int16_t>(count, indecies_begin, source, target);
    break;
  case dew_type_u32:
    reorder_buffer_two_into<INDEX_T, C, uint32_t>(count, indecies_begin, source, target);
    break;
  case dew_type_i32:
    reorder_buffer_two_into<INDEX_T, C, int32_t>(count, indecies_begin, source, target);
    break;
  case dew_type_m32:
    reorder_buffer_two_into<INDEX_T, C, morton::morton32_t>(count, indecies_begin, source, target);
    break;
  case dew_type_r32:
    reorder_buffer_two_into<INDEX_T, C, float>(count, indecies_begin, source, target);
    break;
  case dew_type_u64:
    reorder_buffer_two_into<INDEX_T, C, uint64_t>(count, indecies_begin, source, target);
    break;
  case dew_type_i64:
    reorder_buffer_two_into<INDEX_T, C, int64_t>(count, indecies_begin, source, target);
    break;
  case dew_type_m64:
    reorder_buffer_two_into<INDEX_T, C, morton::morton64_t>(count, indecies_begin, source, target);
    break;
  case dew_type_r64:
    reorder_buffer_two_into<INDEX_T, C, double>(count, indecies_begin, source, target);
    break;
  case dew_type_m128:
    reorder_buffer_two_into<INDEX_T, C, morton::morton128_t>(count, indecies_begin, source, target);
    break;
  case dew_type_m192:
    reorder_buffer_two_into<INDEX_T, C, morton::morton192_t>(count, indecies_begin, source, target);
    break;
  }
}

template <typename INDEX_T>
static void reorder_buffer(uint32_t count, const INDEX_T *indecies_begin, std::pair<dew_type_t, dew_components_t> format, const void *source, std::unique_ptr<uint8_t[]> &target, uint32_t &target_size)
{
  switch (format.second)
  {
  case dew_components_1:
    reorder_buffer_one<INDEX_T, 1>(count, indecies_begin, format, source, target, target_size);
    break;
  case dew_components_2:
    reorder_buffer_one<INDEX_T, 2>(count, indecies_begin, format, source, target, target_size);
    break;
  case dew_components_3:
    reorder_buffer_one<INDEX_T, 3>(count, indecies_begin, format, source, target, target_size);
    break;
  case dew_components_4:
    reorder_buffer_one<INDEX_T, 4>(count, indecies_begin, format, source, target, target_size);
    break;
  case dew_components_4x4:
    reorder_buffer_one<INDEX_T, 16>(count, indecies_begin, format, source, target, target_size);
    break;
  }
}

template <typename INDEX_T>
static void reorder_buffer_into(uint32_t count, const INDEX_T *indecies_begin, std::pair<dew_type_t, dew_components_t> format, const void *source, uint8_t *target)
{
  switch (format.second)
  {
  case dew_components_1:
    reorder_buffer_one_into<INDEX_T, 1>(count, indecies_begin, format, source, target);
    break;
  case dew_components_2:
    reorder_buffer_one_into<INDEX_T, 2>(count, indecies_begin, format, source, target);
    break;
  case dew_components_3:
    reorder_buffer_one_into<INDEX_T, 3>(count, indecies_begin, format, source, target);
    break;
  case dew_components_4:
    reorder_buffer_one_into<INDEX_T, 4>(count, indecies_begin, format, source, target);
    break;
  case dew_components_4x4:
    reorder_buffer_one_into<INDEX_T, 16>(count, indecies_begin, format, source, target);
    break;
  }
}

template <typename T>
void point_to_world(const dew_converter_header_t &public_header, const vec_t<T> &point, double (&pos)[3])
{
  for (int i = 0; i < 3; i++)
    pos[i] = double(point.data[i]) * public_header.scale[i] + public_header.offset[i];
}

// The bounds of a chunk's floating point positions. False if one of them is not finite.
template <typename T>
bool find_bounds(const dew_converter_header_t &public_header, const points_t &points, double (&min)[3], double (&max)[3])
{
  std::fill_n(min, 3, std::numeric_limits<double>::max());
  std::fill_n(max, 3, std::numeric_limits<double>::lowest());
  const auto *point_data = reinterpret_cast<const vec_t<T> *>(points.buffers.buffers[0].data);
  for (uint64_t i = 0; i < points.header.point_count; i++)
  {
    double pos[3];
    point_to_world(public_header, point_data[i], pos);
    for (int n = 0; n < 3; n++)
    {
      if (!std::isfinite(pos[n]))
        return false;
      min[n] = std::min(min[n], pos[n]);
      max[n] = std::max(max[n], pos[n]);
    }
  }
  return true;
}

template <typename T, typename INDEX_T, typename MT, size_t C>
void convert_and_sort_morton(const tree_config_t &tree_config, attributes_configs_t &attributes_config, const dew_converter_header_t &public_header, points_t &points, double smallest_scale, dew_type_t type, dew_error_t &error, bool store_original_order)
{
  (void)error;
  auto &header = points.header;
  auto count = header.point_count;
  auto buffer_size = uint32_t(sizeof(morton::morton_t<MT, C>) * count);
  std::unique_ptr<uint8_t[]> world_morton_unique_ptr(new uint8_t[buffer_size]);
  morton::morton_t<MT, C> *morton_begin = reinterpret_cast<morton::morton_t<MT, C> *>(world_morton_unique_ptr.get());
  // Both fill loops below are `for (i = 0; i < count; i++)`, so an empty batch
  // leaves this untouched -- and it is read unconditionally by the
  // morton::encode(tmp, base_morton) after them. count == 0 is a supported case
  // (see the guard on first/last further down), so zero it. For count > 0 every
  // element is overwritten, making this identical to the previous behaviour.
  uint64_t tmp[3] = {};
  const vec_t<T> *point_data = reinterpret_cast<const vec_t<T> *>(points.buffers.buffers[0].data);

  const bool scale_is_same = std::is_integral_v<T> && smallest_scale == public_header.scale[0] && smallest_scale == public_header.scale[1] && smallest_scale == public_header.scale[2];

  if (scale_is_same)
  {
    double inv_scale = 1 / smallest_scale;

    int64_t local_offset_diff[3];
    local_offset_diff[0] = -int64_t(public_header.offset[0] * inv_scale) + int64_t(tree_config.offset[0] * inv_scale);
    local_offset_diff[1] = -int64_t(public_header.offset[1] * inv_scale) + int64_t(tree_config.offset[1] * inv_scale);
    local_offset_diff[2] = -int64_t(public_header.offset[2] * inv_scale) + int64_t(tree_config.offset[2] * inv_scale);

    for (uint64_t i = 0; i < count; i++)
    {
      auto &point = point_data[i];
      tmp[0] = int64_t(point.data[0]) - local_offset_diff[0];
      tmp[1] = int64_t(point.data[1]) - local_offset_diff[1];
      tmp[2] = int64_t(point.data[2]) - local_offset_diff[2];
      morton::encode(tmp, morton_begin[i]);
    }
  }
  else if constexpr (std::is_floating_point_v<T>)
  {
    for (uint64_t i = 0; i < count; i++)
    {
      double pos[3];
      point_to_world(public_header, point_data[i], pos);
      // The same rounding as the bounds that picked MT, and as the pre-init minimum the done-morton
      // watermark is derived from: a point must not land below either.
      for (int n = 0; n < 3; n++)
        tmp[n] = uint64_t(round((pos[n] - tree_config.offset[n]) / smallest_scale));
      morton::encode(tmp, morton_begin[i]);
    }
  }
  else
  {
    double inv_scale = 1 / smallest_scale;
    for (uint64_t i = 0; i < count; i++)
    {
      auto &point = point_data[i];
      tmp[0] = int64_t((double(point.data[0] * public_header.scale[0]) + public_header.offset[0] - tree_config.offset[0]) * inv_scale);
      tmp[1] = int64_t((double(point.data[1] * public_header.scale[1]) + public_header.offset[1] - tree_config.offset[1]) * inv_scale);
      tmp[2] = int64_t((double(point.data[2] * public_header.scale[2]) + public_header.offset[2] - tree_config.offset[2]) * inv_scale);
      morton::encode(tmp, morton_begin[i]);
    }
  }
  std::unique_ptr<uint8_t[]> indecies(new uint8_t[sizeof(INDEX_T) * count]);
  INDEX_T *indecies_begin = reinterpret_cast<INDEX_T *>(indecies.get());
  INDEX_T *indecies_end = indecies_begin + count;
  std::iota(indecies_begin, indecies_end, INDEX_T(0));

  std::sort(indecies_begin, indecies_end, [morton_begin](INDEX_T a, INDEX_T b) { return morton_begin[a] < morton_begin[b]; });

  morton::morton192_t base_morton;
  morton::encode(tmp, base_morton);

  morton::morton_t<MT, C> first{};
  morton::morton_t<MT, C> last{};
  if (count > 0)
  {
    first = morton_begin[indecies_begin[0]];
    last = morton_begin[indecies_begin[count - 1]];
    // first == last is valid: a single point, or all points quantizing to the same Morton cell
    // (common for coarse formats / duplicate points). Only first > last would be a real defect.
    assert(first <= last);
  }
  // An empty batch (count == 0) yields an empty sorted buffer; guard the first/last lookup, which would
  // otherwise index indecies_begin[-1] and crash.
  points.header.lod_span = morton::morton_lod(first, last);
  dew_type_t new_type = morton_type_from_lod(points.header.lod_span);
  std::unique_ptr<uint8_t[]> new_data;
  uint32_t new_buffer_size = 0;
  if (new_type == dew_type_m32 && sizeof(morton::morton_t<MT, C>) > sizeof(morton::morton32_t))
    downcast_point_buffer<INDEX_T, MT, C, uint32_t, 1>(indecies_begin, world_morton_unique_ptr, buffer_size, new_data, new_buffer_size);
  else if (new_type == dew_type_m64 && sizeof(morton::morton_t<MT, C>) > sizeof(morton::morton64_t))
    downcast_point_buffer<INDEX_T, MT, C, uint64_t, 1>(indecies_begin, world_morton_unique_ptr, buffer_size, new_data, new_buffer_size);
  else if (new_type == dew_type_m128 && sizeof(morton::morton_t<MT, C>) > sizeof(morton::morton128_t))
    downcast_point_buffer<INDEX_T, MT, C, uint64_t, 2>(indecies_begin, world_morton_unique_ptr, buffer_size, new_data, new_buffer_size);
  else
  {
    assert(type == new_type);
    reorder_buffer<INDEX_T>(count, indecies_begin, std::make_pair(new_type, dew_components_1), world_morton_unique_ptr.get(), new_data, new_buffer_size);
  }

  world_morton_unique_ptr = std::move(new_data);
  buffer_size = new_buffer_size;
  type = new_type;

  points.buffers.data[0] = std::move(world_morton_unique_ptr);
  points.buffers.buffers[0].data = points.buffers.data[0].get();
  points.buffers.buffers[0].size = buffer_size;

  auto &orig_attributes = attributes_config.get(points.attributes_id);
  dew_attributes_t attributes;
  attributes_copy(orig_attributes, attributes);
  attributes.attributes[0].type = type;
  if (store_original_order)
  {
    attributes.attribute_names.push_back(std::unique_ptr<char[]>(new char[sizeof(DEW_ATTRIBUTE_ORIGINAL_ORDER) + 1]));
    memcpy(attributes.attribute_names.back().get(), DEW_ATTRIBUTE_ORIGINAL_ORDER, sizeof(DEW_ATTRIBUTE_ORIGINAL_ORDER));
    attributes.attribute_names.back().get()[sizeof(DEW_ATTRIBUTE_ORIGINAL_ORDER)] = 0;
    attributes.attributes.emplace_back(attributes.attribute_names.back().get(), uint32_t(sizeof(DEW_ATTRIBUTE_ORIGINAL_ORDER)), type_from_type<INDEX_T>(), dew_components_1);
  }
  int reorder_attr_count = int(attributes.attributes.size()) - (store_original_order ? 2 : 1);
  if (reorder_attr_count > 0)
  {
    uint32_t total_reorder_size = 0;
    for (int i = 1; i <= reorder_attr_count; i++)
    {
      auto &attr = attributes.attributes[i];
      total_reorder_size += uint32_t(size_for_format(attr.type, attr.components)) * count;
    }
    std::unique_ptr<uint8_t[]> reorder_block(new uint8_t[total_reorder_size]);
    uint8_t *block_ptr = reorder_block.get();
    for (int i = 1; i <= reorder_attr_count; i++)
    {
      auto &attr = attributes.attributes[i];
      auto attr_format = std::make_pair(attr.type, attr.components);
      uint32_t attr_size = uint32_t(size_for_format(attr.type, attr.components)) * count;
      reorder_buffer_into<INDEX_T>(count, indecies_begin, attr_format, points.buffers.data[i].get(), block_ptr);
      points.buffers.data[i].reset();
      points.buffers.buffers[i].data = block_ptr;
      assert(attr_size == points.buffers.buffers[i].size);
      block_ptr += attr_size;
    }
    points.buffers.data.emplace_back(std::move(reorder_block));
  }
  if (store_original_order)
  {
    points.buffers.data.emplace_back(std::move(indecies));
    points.buffers.buffers.emplace_back(points.buffers.data.back().get(), uint32_t(sizeof(INDEX_T)) * count);
  }

  points.attributes_id = attributes_config.get_attribute_config_index(std::move(attributes));
  points.header.point_format = {type, dew_components_1};
  morton::morton_upcast(first, base_morton, points.header.morton_min);
  morton::morton_upcast(last, base_morton, points.header.morton_max);
  assert(points.header.lod_span == morton::morton_lod(points.header.morton_min, points.header.morton_max));
}

template <typename T, typename INDEX_T>
void convert_and_sort(const tree_config_t &tree_config, attributes_configs_t &attributes_configs, const dew_converter_header_t &public_header, points_t &points, dew_error_t &error, bool store_original_order)
{
  auto &header = points.header;


  double smallest_scale = tree_config.scale;

  morton::morton192_t global_min = {};
  morton::morton192_t global_max = morton::morton_negate(global_min);
  double global_min_pos[3];
  double global_max_pos[3];
  convert_morton_to_pos(smallest_scale, tree_config.offset, global_min, global_min_pos);
  convert_morton_to_pos(smallest_scale, tree_config.offset, global_max, global_max_pos);

  double min[3];
  double max[3];
  memcpy(min, public_header.min, sizeof(min));
  memcpy(max, public_header.max, sizeof(max));
  if constexpr (std::is_floating_point_v<T>)
  {
    if (header.point_count > 0 && !find_bounds<T>(public_header, points, min, max))
    {
      error.msg = "A position is not a finite number.";
      error.code = -1;
      return;
    }
  }

  dew_type_t target_format;
  if (min[0] == -std::numeric_limits<double>::max() && min[1] == -std::numeric_limits<double>::max() && min[2] == -std::numeric_limits<double>::max() &&
      max[0] == std::numeric_limits<double>::max() && max[1] == std::numeric_limits<double>::max() && max[2] == std::numeric_limits<double>::max())
  {
    target_format = dew_type_t::dew_type_m192;
  }
  else if (min[0] < global_min_pos[0] || min[1] < global_min_pos[1] || min[2] < global_min_pos[2] || global_max_pos[0] < max[0] ||
           global_max_pos[1] < max[1] || global_max_pos[2] < max[2])
  {
    error.msg = "Points lie outside of the range this dataset can hold.";
    error.code = -1;
    return;
  }
  else
  {
    convert_pos_to_morton(smallest_scale, tree_config.offset, min, header.morton_min);
    convert_pos_to_morton(smallest_scale, tree_config.offset, max, header.morton_max);
    int lod = morton::morton_lod(header.morton_min, header.morton_max);
    target_format = morton_type_from_lod(lod);
  }

  switch (target_format)
  {
  case dew_type_m32:
    convert_and_sort_morton<T, INDEX_T, uint32_t, 1>(tree_config, attributes_configs, public_header, points, smallest_scale, target_format, error, store_original_order);
    break;
  case dew_type_m64:
    convert_and_sort_morton<T, INDEX_T, uint64_t, 1>(tree_config, attributes_configs, public_header, points, smallest_scale, target_format, error, store_original_order);
    break;
  case dew_type_m128:
    convert_and_sort_morton<T, INDEX_T, uint64_t, 2>(tree_config, attributes_configs, public_header, points, smallest_scale, target_format, error, store_original_order);
    break;
  case dew_type_m192:
    convert_and_sort_morton<T, INDEX_T, uint64_t, 3>(tree_config, attributes_configs, public_header, points, smallest_scale, target_format, error, store_original_order);
    break;
  default:
    assert(false);
    break;
  }
}

template <typename T>
void convert_and_sort_resolve_index_t(const tree_config_t &tree_config, attributes_configs_t &attributes_configs, const dew_converter_header_t &public_header, points_t &points, dew_error_t &error, bool store_original_order)
{
  if (points.header.point_count < std::numeric_limits<uint16_t>::max())
  {
    convert_and_sort<T, uint16_t>(tree_config, attributes_configs, public_header, points, error, store_original_order);
  }
  else if (points.header.point_count < std::numeric_limits<uint32_t>::max())
  {
    convert_and_sort<T, uint32_t>(tree_config, attributes_configs, public_header, points, error, store_original_order);
  }
  else
  {
    convert_and_sort<T, uint64_t>(tree_config, attributes_configs, public_header, points, error, store_original_order);
  }
}

void sort_points(const tree_config_t &tree_config, attributes_configs_t &attributes_configs, const dew_converter_header_t &public_header, points_t &points, dew_error_t &error, bool store_original_order)
{
  auto point_format = attributes_configs.get_point_format(points.attributes_id);
  switch (point_format.type)
  {
  case dew_type_i32:
    convert_and_sort_resolve_index_t<int32_t>(tree_config, attributes_configs, public_header, points, error, store_original_order);
    break;
  case dew_type_r32:
    convert_and_sort_resolve_index_t<float>(tree_config, attributes_configs, public_header, points, error, store_original_order);
    break;
  case dew_type_r64:
    convert_and_sort_resolve_index_t<double>(tree_config, attributes_configs, public_header, points, error, store_original_order);
    break;
  default:
    error.msg = "The type of " DEW_ATTRIBUTE_XYZ " has to be i32, r32 or r64.";
    error.code = -1;
  }
}

template <typename T, size_t C, typename TARGET>
static void copy_morton_run(const morton::morton_t<T, C> *source, uint32_t count, const morton::morton192_t &chunk_min, uint8_t *target)
{
  auto *target_morton = reinterpret_cast<TARGET *>(target);
  for (uint32_t i = 0; i < count; i++)
  {
    morton::morton192_t world;
    convert_local_morton_to_world(source[i], chunk_min, world);
    morton::morton_downcast(world, target_morton[i]);
  }
}

template <typename T, size_t C>
static void cut_morton_run(const points_t &points, uint32_t offset, points_t &piece)
{
  const auto *source = static_cast<const morton::morton_t<T, C> *>(points.buffers.buffers[0].data) + offset;
  auto &header = piece.header;
  convert_local_morton_to_world(source[0], points.header.morton_min, header.morton_min);
  convert_local_morton_to_world(source[header.point_count - 1], points.header.morton_min, header.morton_max);
  header.lod_span = morton::morton_lod(header.morton_min, header.morton_max);
  header.point_format = {morton_type_from_lod(header.lod_span), dew_components_1};

  const uint32_t size = uint32_t(size_for_format(header.point_format.type, header.point_format.components)) * header.point_count;
  auto &data = piece.buffers.data.emplace_back(new uint8_t[size]);
  piece.buffers.buffers.emplace_back(data.get(), size);
  switch (header.point_format.type)
  {
  case dew_type_m32:
    copy_morton_run<T, C, morton::morton32_t>(source, header.point_count, points.header.morton_min, data.get());
    break;
  case dew_type_m64:
    copy_morton_run<T, C, morton::morton64_t>(source, header.point_count, points.header.morton_min, data.get());
    break;
  case dew_type_m128:
    copy_morton_run<T, C, morton::morton128_t>(source, header.point_count, points.header.morton_min, data.get());
    break;
  default:
    copy_morton_run<T, C, morton::morton192_t>(source, header.point_count, points.header.morton_min, data.get());
    break;
  }
}

std::vector<points_t> split_sorted_points(attributes_configs_t &attributes_configs, points_t &&points, uint32_t max_points)
{
  std::vector<points_t> pieces;
  const uint32_t point_count = points.header.point_count;
  const uint32_t piece_count = sorted_piece_count(point_count, max_points);
  if (piece_count == 1)
  {
    pieces.push_back(std::move(points));
    return pieces;
  }

  pieces.reserve(piece_count);
  for (uint32_t i = 0; i < piece_count; i++)
  {
    const auto begin = uint32_t(uint64_t(point_count) * i / piece_count);
    const auto end = uint32_t(uint64_t(point_count) * (i + 1) / piece_count);
    auto &piece = pieces.emplace_back();
    piece.header = points.header;
    piece.header.input_id.sub = points.header.input_id.sub + i;
    piece.header.point_count = end - begin;
    switch (points.header.point_format.type)
    {
    case dew_type_m32:
      cut_morton_run<uint32_t, 1>(points, begin, piece);
      break;
    case dew_type_m64:
      cut_morton_run<uint64_t, 1>(points, begin, piece);
      break;
    case dew_type_m128:
      cut_morton_run<uint64_t, 2>(points, begin, piece);
      break;
    default:
      cut_morton_run<uint64_t, 3>(points, begin, piece);
      break;
    }

    dew_attributes_t attributes;
    attributes_copy(attributes_configs.get(points.attributes_id), attributes);
    attributes.attributes[0].type = piece.header.point_format.type;
    for (size_t n = 1; n < points.buffers.buffers.size(); n++)
    {
      const uint32_t stride = uint32_t(size_for_format(attributes.attributes[n].type, attributes.attributes[n].components));
      const uint32_t size = stride * piece.header.point_count;
      auto &data = piece.buffers.data.emplace_back(new uint8_t[size]);
      memcpy(data.get(), static_cast<const uint8_t *>(points.buffers.buffers[n].data) + size_t(begin) * stride, size);
      piece.buffers.buffers.emplace_back(data.get(), size);
    }
    piece.attributes_id = attributes_configs.get_attribute_config_index(std::move(attributes));
  }
  return pieces;
}
} // namespace dew::converter
