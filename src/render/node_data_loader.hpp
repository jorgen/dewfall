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
#pragma once

#include <dew/core/format.h>
#include <dew/render/draw_group.h>

#include <array>
#include <cstdint>
#include <memory>

namespace dew::render
{

using load_handle_t = uint64_t;
constexpr load_handle_t invalid_load_handle = 0;

struct loaded_node_data_t
{
  void *vertex_data = nullptr;
  uint32_t vertex_data_size = 0;
  dew_type_t vertex_type = dew_type_r32;
  dew_components_t vertex_components = dew_components_3;

  void *attribute_data = nullptr;
  uint32_t attribute_data_size = 0;
  dew_type_t attribute_type = dew_type_u8;
  dew_components_t attribute_components = dew_components_3;

  // Per-point representative level (u8, one per point, reordered to match vertex/attribute). Uploaded as a
  // vertex attribute for the per-point LOD test in the shader. Null for non-morton nodes.
  void *rep_level_data = nullptr;
  uint32_t rep_level_data_size = 0;

  uint32_t point_count = 0;
  std::array<double, 3> offset = {};
  dew_draw_type_t draw_type = dew_dyn_points_1;

  // Runtime per-node LOD: the vertex + attribute buffers are reordered coarse->fine (one morton-cell
  // representative first), so drawing the first N points is a screen-uniform subsample. prefix_count[k] =
  // number of points whose morton "representative level" is >= k, i.e. the draw count for render grid
  // width k-1. has_lod_order is false for non-morton nodes (drawn in full). See point_buffer_render_helper.
  std::array<uint32_t, 64> prefix_count = {};
  bool has_lod_order = false;

  bool decode_failed = false;

  std::shared_ptr<void> _impl_data;

  void release()
  {
    _impl_data.reset();
    vertex_data = nullptr;
    attribute_data = nullptr;
    rep_level_data = nullptr;
  }
};

class node_data_loader_t
{
public:
  virtual ~node_data_loader_t() = default;
  virtual load_handle_t request_load(const void *request_data, uint32_t request_size) = 0;
  virtual bool is_ready(load_handle_t handle) = 0;
  virtual loaded_node_data_t get_data(load_handle_t handle) = 0;
  virtual void cancel(load_handle_t handle) = 0;
};

} // namespace dew::render
