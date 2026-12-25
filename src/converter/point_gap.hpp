/************************************************************************
** dewfall - point cloud management software.
** Copyright (C) 2024  Jørgen Lind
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
#ifndef POINT_GAP_H
#define POINT_GAP_H

// How far apart a node's points are, and in which of its octants a finer node is drawn over them: what the size a point
// is drawn at goes by. The dots of the finest node drawn at a place have to cover the gaps there. Those of the coarser
// nodes below it must not grow with their own gaps, or they would hide the detail.

#include "frustum_tree_walker.hpp" // node_aabb_t

#include <dew/render/draw_group.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace dew::converter
{

// The gap between a node's points, in grid steps, from how many cells of 2^k steps have points in them (prefix_count[k],
// see build_lod_order_from_mortons). Points strewn on a surface with a gap g between them take up half as many cells as
// there are points when the cells are 1.26 g wide. That is the same measure for a thinned node and a full one, and for
// nodes of any size, so neighbours that are as dense get dots as large.
inline double measured_gap(const std::array<uint32_t, 64> &prefix_count, uint32_t point_count)
{
  if (point_count < 2)
    return 0.0;
  const double half = double(point_count) * 0.5;
  size_t k = 1;
  while (k < prefix_count.size() && double(prefix_count[k]) > half)
    k++;
  if (k == prefix_count.size())
    return 0.0;
  // Between the two sizes of cell the count falls evenly in the logarithms.
  const double above = std::log2(double(k == 1 ? point_count : prefix_count[k - 1]));
  const double below = std::log2(double(std::max(prefix_count[k], 1u)));
  const double part = above > below ? std::clamp((above - std::log2(half)) / (above - below), 0.0, 1.0) : 1.0;
  return std::exp2(double(k - 1) + part) / 1.26;
}

// The gap to draw a node's points by, in the dataset's units. The few points of a nearly empty node are far apart and
// are no surface, so a gap is never more than a small part of the node.
inline float drawn_gap(double gap_in_steps, int min_cell_level, double tree_scale, const node_aabb_t &box)
{
  constexpr double largest_part = 1.0 / 32.0;
  if (min_cell_level > 0)
    gap_in_steps = std::max(gap_in_steps, std::exp2(double(min_cell_level)));
  const glm::dvec3 size = box.max - box.min;
  return float(std::min(gap_in_steps * tree_scale, std::max({size.x, size.y, size.z}) * largest_part));
}

// How much of its gap a coarse node's dots are drawn by. A dot of the coarsest levels is one point of a whole block of
// houses, and dots that overlap well there only show more of the noise in that. So they shrink towards the coarsest, over the
// last few levels. The points of a coarse node are spread evenly, one to a cell, and leave few holes for it.
inline float coarse_dot_part(int lod, int top_lod)
{
  constexpr float at_top = 0.7f;
  constexpr float levels = 6.0f;
  return std::min(1.0f, at_top + (1.0f - at_top) * float(std::max(top_lod - lod, 0)) / levels);
}

// Which octant of `parent` the box `child` is in: bit 0 for the upper half in x, bit 1 in y, bit 2 in z, which is also
// how the vertex shader numbers them.
inline size_t octant_of(const node_aabb_t &parent, const node_aabb_t &child)
{
  const glm::dvec3 middle = (parent.min + parent.max) * 0.5;
  const glm::dvec3 at = (child.min + child.max) * 0.5;
  return size_t(at.x > middle.x) | size_t(at.y > middle.y) << 1 | size_t(at.z > middle.z) << 2;
}

// For each octant of a node, how much of a finer node is drawn there: 0 none, 1 all of it, and between while it fades.
using octants_shown_t = std::array<float, 8>;

inline void set_point_gap(dew_draw_group_t &group, float gap, double render_density_px, const octants_shown_t &shown, const node_aabb_t &box, const glm::dvec3 &vertex_origin)
{
  group.point_gap = gap;
  group.lod_density_px = float(render_density_px);
  const glm::dvec3 middle = (box.min + box.max) * 0.5 - vertex_origin;
  for (int i = 0; i < 3; i++)
    group.octant_center[i] = float(middle[i]);
  for (size_t i = 0; i < shown.size(); i++)
    group.octant_open[i] = 1.0f - std::clamp(shown[i], 0.0f, 1.0f);
}

} // namespace dew::converter

#endif // POINT_GAP_H
