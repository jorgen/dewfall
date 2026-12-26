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
#include <doctest/doctest.h>

#include "resident_source.hpp" // the LOD order, with what it needs

#include "data_source.hpp" // render::frame_camera_cpp_t
#include "point_gap.hpp"
#include "render_pipeline.hpp"
#include "renderer_callbacks.hpp"

#include <algorithm>
#include <random>
#include <vector>

namespace
{
using namespace dew;
using namespace dew::converter;
using namespace dew::core;

// The gap measured for points on a tilted plane `size` steps across, one in each square of `spacing` steps.
double gap_of_plane(uint32_t size, uint32_t spacing, uint32_t seed)
{
  std::mt19937 random(seed);
  std::vector<morton::morton192_t> codes;
  for (uint32_t y = 0; y < size; y += spacing)
    for (uint32_t x = 0; x < size; x += spacing)
    {
      const uint32_t at[3] = {x + random() % spacing, y + random() % spacing, 0};
      const uint64_t position[3] = {at[0], at[1], (at[0] + at[1]) / 4};
      codes.emplace_back();
      morton::encode(position, codes.back());
    }
  std::sort(codes.begin(), codes.end());
  std::array<uint32_t, 64> prefix_count;
  std::vector<uint32_t> perm;
  std::vector<uint8_t> rep_level;
  build_lod_order_from_mortons(codes.data(), uint32_t(codes.size()), prefix_count, perm, rep_level);
  return measured_gap(prefix_count, uint32_t(codes.size()));
}

node_aabb_t box(double x, double y, double z, double size)
{
  return {glm::dvec3(x, y, z), glm::dvec3(x + size, y + size, z + size)};
}
} // namespace

TEST_CASE("point gap: the gap measured is the spacing of the points, however large the node is")
{
  for (const uint32_t spacing : {8u, 12u, 16u, 24u, 40u, 64u})
    for (const uint32_t across : {40u, 100u, 200u})
    {
      CAPTURE(spacing);
      CAPTURE(across);
      const double gap = gap_of_plane(spacing * across, spacing, spacing + across);
      CHECK(gap > spacing * 0.75);
      CHECK(gap < spacing * 1.35);
    }
}

TEST_CASE("point gap: too few points have no gap, and those of a nearly empty node are not drawn huge")
{
  std::array<uint32_t, 64> prefix_count = {};
  CHECK(measured_gap(prefix_count, 0) == 0.0);
  prefix_count.fill(1);
  CHECK(measured_gap(prefix_count, 1) == 0.0);

  const node_aabb_t node = box(0, 0, 0, 64.0);
  CHECK(drawn_gap(100.0, 0, 0.01, node) == doctest::Approx(1.0));
  CHECK(drawn_gap(100000.0, 0, 0.01, node) == doctest::Approx(2.0));
  // The least spacing asked for thins the points to one in a cell of 2^8 steps.
  CHECK(drawn_gap(3.0, 8, 0.001, node) == doctest::Approx(0.256));
}

TEST_CASE("point gap: the dots shrink towards the root, and by no more than a step a level")
{
  CHECK(coarse_dot_part(20, 20) == doctest::Approx(0.7f));
  for (int lod = 20; lod > 0; lod--)
  {
    CAPTURE(lod);
    CHECK(coarse_dot_part(lod - 1, 20) >= coarse_dot_part(lod, 20));
    CHECK(coarse_dot_part(lod - 1, 20) - coarse_dot_part(lod, 20) <= 0.051f);
  }
  CHECK(coarse_dot_part(14, 20) == 1.0f);
}

TEST_CASE("point gap: only the octants without a finer node are open")
{
  const node_aabb_t node = box(100, 200, 300, 8);
  octants_shown_t shown = {};
  shown[octant_of(node, box(104, 200, 300, 4))] = 1.0f;
  shown[octant_of(node, box(100, 204, 304, 4))] = 0.25f;

  dew_draw_group_t group = {};
  set_point_gap(group, 0.5f, 0.8, shown, node, glm::dvec3(100, 200, 300));
  CHECK(group.point_gap == 0.5f);
  CHECK(group.lod_density_px == 0.8f);
  for (const float center : group.octant_center)
    CHECK(center == 4.0f);
  for (int octant = 0; octant < 8; octant++)
  {
    CAPTURE(octant);
    CHECK(group.octant_open[octant] == (octant == 1 ? 0.0f : octant == 6 ? 0.75f : 1.0f));
  }
}

TEST_CASE("point gap: of several nodes in an octant, all that are in view have to be drawn, and no other")
{
  render_list_t nodes;
  const auto add = [&](uint16_t index, uint16_t parent, const node_aabb_t &aabb) {
    auto &node = *nodes.emplace_back(std::make_unique<render_node_t>());
    node.walker_data.node = {tree_id_t{0}, 1, index};
    node.walker_data.parent = {tree_id_t{0}, 1, parent};
    node.walker_data.aabb = node.walker_data.tight_aabb = aabb;
    node.gpu_state = render_node_gpu_state::uploaded;
    node.fade_state = render_node_fade_state::steady;
    node.point_count = 100;
    node.gap_in_steps = 10.0;
  };
  add(0, 100, box(0, 0, 0, 8));
  add(1, 0, box(0, 0, 0, 2)); // the level between, of 4, is left out
  add(2, 0, box(2, 0, 0, 2));

  tree_config_t config = {};
  config.scale = 0.01;
  render::callback_manager_t callbacks(nullptr);
  const auto open = [&] {
    std::vector<dew_draw_group_t> groups;
    uint64_t points = 0;
    render::frame_camera_cpp_t camera = {};
    emit_draws(nodes, callbacks, camera, config, reinterpret_cast<dew_to_render_t *>(&groups), 100.0f, 1000, 1.0, 0, 20, 0, points);
    return groups.at(0).octant_open[0];
  };
  CHECK(open() == 0.0f);
  nodes[2]->gpu_state = render_node_gpu_state::none; // not loaded yet
  CHECK(open() == 1.0f);
  nodes[2]->walker_data.frustum_visible = false;
  CHECK(open() == 0.0f);
}
