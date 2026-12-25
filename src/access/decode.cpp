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

#include "decode.hpp"

#include "format_util.hpp"
#include "morton_tree_coordinate_transform.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <type_traits>

namespace dew::access
{
namespace
{

// Restore the node's cell origin. Stored codes keep only the bits below the node's lod_span, so the
// masked-off high bits -- the cell the node occupies -- have to be added back.
void node_origin(const morton::morton192_t &header_min, int lod_span, const tree_config_t &config, uint64_t (&origin_grid)[3], double origin_world[3])
{
  const auto mask = morton::morton_negate(morton::morton_mask_create<uint64_t, 3>(lod_span));
  const morton::morton192_t masked = morton::morton_and(header_min, mask);
  morton::decode(masked, origin_grid);
  for (int i = 0; i < 3; i++)
    origin_world[i] = double(origin_grid[i]) * config.scale + config.offset[i];
}

template <typename MORTON_T>
void decode_one(const void *src, uint32_t index, const morton::morton192_t &cell_min, uint64_t (&grid)[3])
{
  const auto *codes = static_cast<const MORTON_T *>(src);
  morton::morton192_t world;
  morton::morton_upcast(codes[index], cell_min, world);
  morton::decode(world, grid);
}

// Below this many points a run is kept without looking closer: decoding them costs less than searching.
constexpr uint32_t k_smallest_split = 64;

template <typename MORTON_T>
struct run_selector_t
{
  const MORTON_T *codes;
  morton::morton192_t cell_min;
  uint64_t lo[3];
  uint64_t hi[3];
  std::vector<point_run_t> &out;

  morton::morton192_t at(uint32_t i) const
  {
    if constexpr (std::is_same_v<MORTON_T, morton::morton192_t>)
      return codes[i];
    else
    {
      morton::morton192_t world;
      morton::morton_upcast(codes[i], cell_min, world);
      return world;
    }
  }

  void keep(uint32_t begin, uint32_t end)
  {
    if (!out.empty() && out.back().first + out.back().count == begin)
      out.back().count += end - begin;
    else
      out.push_back({begin, end - begin});
  }

  // The bits left over above the whole levels say nothing of where a point is.
  static uint64_t spare(const MORTON_T &code)
  {
    constexpr int words = int(std::size(MORTON_T{}.data));
    constexpr int width = int(sizeof(code.data[0]) * 8);
    constexpr int bits = width * words % 3;
    if constexpr (bits == 0)
      return 0;
    else
      return uint64_t(code.data[words - 1]) >> (width - bits);
  }

  // Datasets written before the LOD nodes left those bits out have some that are sorted by them first, so
  // that the points come as a few sorted parts.
  void select_all(uint32_t count)
  {
    for (uint32_t begin = 0; begin < count;)
    {
      const auto *end = std::partition_point(codes + begin, codes + count, [part = spare(codes[begin])](const MORTON_T &code) { return spare(code) <= part; });
      const auto next = uint32_t(end - codes);
      if (next <= begin)
      {
        keep(begin, count);
        return;
      }
      select(begin, next);
      begin = next;
    }
  }

  // Codes that agree on every bit above `bit` fill a box whose corners are the code with the rest of
  // its bits all zero and all one. The first and last of a sorted run give that bit, so the box shrinks
  // to the points as the run is split, and empty space costs nothing. At most 192 deep.
  void select(uint32_t begin, uint32_t end) // NOLINT(*-no-recursion)
  {
    const auto first = at(begin);
    const auto last = at(end - 1);
    const auto differ = morton::morton_xor(first, last);
    morton::morton192_t below = {};   // the bits under the highest that differs
    morton::morton192_t up_to = {};   // and that bit with them
    if (!morton::morton_is_null(differ))
    {
      const int bit = morton::morton_msb(differ);
      const int word = bit / 64;
      for (int i = 0; i < word; i++)
        below.data[i] = up_to.data[i] = ~uint64_t(0);
      below.data[word] = (uint64_t(1) << (bit % 64)) - 1;
      up_to.data[word] = below.data[word] | (uint64_t(1) << (bit % 64));
    }
    uint64_t from[3];
    uint64_t to[3];
    morton::decode(morton::morton_and(first, morton::morton_negate(up_to)), from);
    morton::decode(morton::morton_or(first, up_to), to);
    bool inside = true;
    for (int c = 0; c < 3; c++)
    {
      if (from[c] > hi[c] || to[c] < lo[c])
        return;
      inside = inside && from[c] >= lo[c] && to[c] <= hi[c];
    }
    if (inside || end - begin <= k_smallest_split || morton::morton_is_null(differ))
    {
      keep(begin, end);
      return;
    }
    const auto pivot = morton::morton_and(last, morton::morton_negate(below));
    uint32_t low = begin;
    uint32_t high = end;
    while (low < high)
    {
      const uint32_t middle = low + (high - low) / 2;
      if (at(middle) < pivot)
        low = middle + 1;
      else
        high = middle;
    }
    if (low == begin || low == end) // they are not sorted, and it would never end
    {
      keep(begin, end);
      return;
    }
    select(begin, low);
    select(low, end);
  }
};

} // namespace

uint32_t select_runs(const void *morton_data, uint32_t point_count, point_format_t format, const morton::morton192_t &header_min, int lod_span, const tree_config_t &tree_config, const double box_min[3],
                     const double box_max[3], std::vector<point_run_t> &out)
{
  out.clear();
  if (point_count == 0)
    return 0;
  const auto cell_min = morton::morton_and(header_min, morton::morton_negate(morton::morton_mask_create<uint64_t, 3>(lod_span)));

  // The box in grid steps, a little too large: clip_to_box compares what decode_positions rounded, and a
  // float relative to the node's origin is off by up to 2^-24 of the node's size. The comparisons are
  // written so that a NaN bound is no bound, as it is there.
  uint64_t lo[3];
  uint64_t hi[3];
  constexpr double most = 9.0e18; // a uint64_t holds it with room for the slack
  const uint64_t slack = 2 + (uint64_t(1) << std::clamp(lod_span + 1 - 23, 0, 62));
  for (int c = 0; c < 3; c++)
  {
    const double low = std::floor((box_min[c] - tree_config.offset[c]) / tree_config.scale);
    const double high = std::ceil((box_max[c] - tree_config.offset[c]) / tree_config.scale);
    const uint64_t from = low > 0 ? uint64_t(std::min(low, most)) : 0;
    lo[c] = from > slack ? from - slack : 0;
    hi[c] = high < most ? uint64_t(std::max(high, 0.0)) + slack : ~uint64_t(0);
  }

  const auto run = [&]<typename MORTON_T>(const MORTON_T *codes) { run_selector_t<MORTON_T>{codes, cell_min, {lo[0], lo[1], lo[2]}, {hi[0], hi[1], hi[2]}, out}.select_all(point_count); };
  switch (format.type)
  {
  case dew_type_m32:
    run(static_cast<const morton::morton32_t *>(morton_data));
    break;
  case dew_type_m64:
    run(static_cast<const morton::morton64_t *>(morton_data));
    break;
  case dew_type_m128:
    run(static_cast<const morton::morton128_t *>(morton_data));
    break;
  case dew_type_m192:
    run(static_cast<const morton::morton192_t *>(morton_data));
    break;
  default:
    out.push_back({0, point_count}); // decode_positions is the one to refuse it
    break;
  }
  uint32_t total = 0;
  for (const auto &r : out)
    total += r.count;
  return total;
}

bool decode_positions(const void *morton_data, uint32_t data_size, uint32_t point_count, point_format_t format, const morton::morton192_t &header_min, int lod_span, const tree_config_t &tree_config,
                      position_format_t out_format, void *dst, uint64_t dst_size, double origin_out[3])
{
  if (dst_size < uint64_t(point_count) * position_stride(out_format))
    return false;
  const uint32_t stride = uint32_t(size_for_format(format.type, format.components));
  if (stride == 0 || uint64_t(point_count) * stride > data_size)
    return false;

  uint64_t origin_grid[3];
  node_origin(header_min, lod_span, tree_config, origin_grid, origin_out);
  const auto cell_min = morton::morton_and(header_min, morton::morton_negate(morton::morton_mask_create<uint64_t, 3>(lod_span)));

  auto *out64 = static_cast<double *>(dst);
  auto *out32 = static_cast<float *>(dst);
  auto *outi = static_cast<int32_t *>(dst);

  for (uint32_t i = 0; i < point_count; i++)
  {
    uint64_t grid[3];
    switch (format.type)
    {
    case dew_type_m32:
      decode_one<morton::morton32_t>(morton_data, i, cell_min, grid);
      break;
    case dew_type_m64:
      decode_one<morton::morton64_t>(morton_data, i, cell_min, grid);
      break;
    case dew_type_m128:
      decode_one<morton::morton128_t>(morton_data, i, cell_min, grid);
      break;
    case dew_type_m192:
      morton::decode(static_cast<const morton::morton192_t *>(morton_data)[i], grid);
      break;
    default:
      return false; // positions are always morton-coded in a .dew node
    }

    switch (out_format)
    {
    case position_format_t::r64_absolute:
      for (int c = 0; c < 3; c++)
        out64[i * 3 + c] = double(grid[c]) * tree_config.scale + tree_config.offset[c];
      break;
    case position_format_t::r32_relative:
      for (int c = 0; c < 3; c++)
        out32[i * 3 + c] = float(double(grid[c] - origin_grid[c]) * tree_config.scale);
      break;
    case position_format_t::i32_grid:
      for (int c = 0; c < 3; c++)
        outi[i * 3 + c] = int32_t(int64_t(grid[c]) - int64_t(origin_grid[c]));
      break;
    }
  }
  return true;
}

uint32_t clip_to_box(void *positions, position_format_t format, const double origin[3], double scale, uint32_t point_count, const double box_min[3], const double box_max[3], attribute_span_t *attributes, uint32_t attribute_count)
{
  const uint32_t stride = position_stride(format);
  auto *bytes = static_cast<uint8_t *>(positions);

  auto world_at = [&](uint32_t i, double out[3]) {
    switch (format)
    {
    case position_format_t::r64_absolute:
    {
      const auto *p = reinterpret_cast<const double *>(bytes + uint64_t(i) * stride);
      out[0] = p[0]; out[1] = p[1]; out[2] = p[2];
      break;
    }
    case position_format_t::r32_relative:
    {
      const auto *p = reinterpret_cast<const float *>(bytes + uint64_t(i) * stride);
      for (int c = 0; c < 3; c++)
        out[c] = origin[c] + double(p[c]);
      break;
    }
    case position_format_t::i32_grid:
    {
      // i32 values are GRID STEPS relative to the node origin, while the caller's box is in world
      // units -- so they have to be scaled before the comparison, not just offset.
      const auto *p = reinterpret_cast<const int32_t *>(bytes + uint64_t(i) * stride);
      for (int c = 0; c < 3; c++)
        out[c] = origin[c] + double(p[c]) * scale;
      break;
    }
    }
  };

  uint32_t kept = 0;
  for (uint32_t i = 0; i < point_count; i++)
  {
    // Zero-initialised, not merely assigned by world_at: that switch has no default, so a format
    // outside the enum would leave this unwritten and the comparison below would read rubbish.
    // GCC 14 spots it (-Werror=maybe-uninitialized) where clang does not.
    double p[3] = {};
    world_at(i, p);
    if (p[0] < box_min[0] || p[0] > box_max[0] || p[1] < box_min[1] || p[1] > box_max[1] || p[2] < box_min[2] || p[2] > box_max[2])
      continue;
    if (kept != i)
    {
      memcpy(bytes + uint64_t(kept) * stride, bytes + uint64_t(i) * stride, stride);
      for (uint32_t a = 0; a < attribute_count; a++)
      {
        auto &span = attributes[a];
        if (!span.data || span.stride == 0)
          continue;
        memcpy(span.data + uint64_t(kept) * span.stride, span.data + uint64_t(i) * span.stride, span.stride);
      }
    }
    kept++;
  }
  return kept;
}

} // namespace dew::access
