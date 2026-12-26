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

#include "dataset_types.hpp"
#include "render_node.hpp"
#include "renderer_callbacks.hpp"

#include <map>
#include <memory>
#include <utility>
#include <vector>

namespace vio { class thread_pool_t; }

struct dew_to_render_t;

namespace dew::render
{
struct frame_camera_cpp_t;
struct frustum_t;
}

namespace dew::converter
{
using namespace dew::core;

using render_node_ptr = std::unique_ptr<render_node_t>;
using render_list_t = std::vector<render_node_ptr>;

struct priority_entry_t
{
  int index;
  double distance;
  bool visible;
  int lod;
};

static constexpr float default_fade_duration_ms = 300.0f;

bool render_node_less_than(const tree_walker_data_t &lhs, const tree_walker_data_t &rhs);

// True if a departed node still has a worker job in flight (convert / resident-build / virtual materialize).
// destroy_render_node would spin-wait on such a node; the render list defers it instead (see build_render_list).
bool node_is_busy(const render_node_t &node);

// CPU bytes a leaf holds on to for its virtual nodes: the resident source, or the points it can be made from.
size_t resident_bytes(const render_node_t &node);

// Nodes that are not wanted for the view any more, with what they have on the GPU, so that nothing has to be loaded
// when the camera comes back to them. They get what is left of the budgets, and are given up, the ones that left first
// before the others, when something that is wanted needs the room.
class kept_nodes_t
{
public:
  kept_nodes_t(render::callback_manager_t &callbacks, size_t &virtual_gpu_used)
    : _callbacks(callbacks)
    , _virtual_gpu_used(virtual_gpu_used)
  {
  }

  void add(render_node_ptr node);
  render_node_ptr take(const tree_walker_data_t &wanted); // null if it is not here
  bool give_up_oldest();
  bool give_up_oldest_resident(); // the oldest that has any resident_bytes()
  void clear();

  // Of the GPU, but for the virtual nodes, which are in virtual_gpu_used as those of the render list are.
  [[nodiscard]] size_t monolith_bytes() const { return _monolith_bytes; }
  [[nodiscard]] size_t virtual_bytes() const { return _virtual_bytes; }
  [[nodiscard]] size_t cpu_bytes() const { return _cpu_bytes; }
  [[nodiscard]] size_t size() const { return _by_age.size(); }

private:
  using key_t = std::pair<uint64_t, uint64_t>;
  struct entry_t
  {
    render_node_ptr node;
    size_t virtual_bytes;
    size_t cpu_bytes;
  };
  using by_age_t = std::map<uint64_t, entry_t>;
  static key_t key_of(const tree_walker_data_t &data);
  render_node_ptr remove(by_age_t::iterator it);
  void give_up(by_age_t::iterator it);

  render::callback_manager_t &_callbacks;
  size_t &_virtual_gpu_used;
  by_age_t _by_age;
  std::map<key_t, uint64_t> _age_of;
  uint64_t _next_age = 0;
  size_t _monolith_bytes = 0;
  size_t _virtual_bytes = 0;
  size_t _cpu_bytes = 0;
};

// Done with a node: keeps it if there is something to draw in it, or destroys it, or defers that while it is busy.
void let_go_of_render_node(
    render_node_ptr node,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader,
    size_t *virtual_gpu_used,
    render_list_t &deferred_destroy,
    kept_nodes_t &kept);

render_list_t build_render_list(
    const std::vector<tree_walker_data_t> &walker_nodes,
    render_list_t &&previous_list,
    float fade_duration_ms,
    const render::frustum_t &frustum,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader,
    size_t *virtual_gpu_used,
    render_list_t &deferred_destroy,
    kept_nodes_t &kept);

// Per-frame IO/upload limits. The count limits throttle scheduling churn; the byte caps are what actually
// bound CPU-heap growth: decoded_backlog_cap refuses new IO once the estimated in-flight + decoded-but-not-
// uploaded bytes reach it (a node that finishes decoding no longer frees a slot for more IO), and the GPU-fit
// pre-check refuses IO for nodes the GPU budget could not accept anyway (no decode-then-stall waste).
struct io_limits_t
{
  int max_concurrent_io = 64;
  int max_new_io_per_frame = 16;
  size_t max_upload_bytes = 6 * 1024 * 1024;
  size_t gpu_memory_budget = 512 * 1024 * 1024;
  size_t decoded_backlog_cap = 256 * 1024 * 1024;
  // CPU bytes still pinned by departed nodes parked in pending_destroy (decoded buffers whose worker job
  // hasn't finished); they share the same heap, so they pre-charge the backlog.
  size_t deferred_backlog_bytes = 0;
};

struct io_upload_stats_t
{
  int io_in_flight = 0;
  int io_scheduled = 0;
  int uploads_done = 0;
  int io_denied_backlog = 0; // IO refused: decoded-backlog byte cap reached
  int io_denied_gpu = 0;     // IO refused: node wouldn't fit the GPU budget
  size_t gpu_memory_used = 0;
  size_t backlog_bytes = 0;       // estimated CPU bytes held by loading/converting/loaded nodes this frame
  size_t projected_gpu_bytes = 0; // GPU bytes the in-flight pipeline will claim once uploaded
  double scan_classify_ms = 0;
  double schedule_io_ms = 0;
  double normalize_ms = 0;
  double gpu_upload_ms = 0;
};

io_upload_stats_t process_io_and_upload(
    render_list_t &render_list,
    const glm::dvec3 &camera_position,
    const tree_config_t &tree_config,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader,
    vio::thread_pool_t &convert_pool,
    const render::frame_camera_cpp_t &camera_frame,
    const io_limits_t &limits,
    double attr_min, double attr_max,
    bool promote_leaves,
    size_t virtual_gpu_used, // with that of the kept nodes
    std::vector<render::loaded_node_data_t> *reap_sink,
    kept_nodes_t *kept = nullptr);

void update_fades(
    render_list_t &render_list,
    float delta_ms,
    float fade_duration_ms);

int emit_draws(
    render_list_t &render_list,
    render::callback_manager_t &callbacks,
    const render::frame_camera_cpp_t &camera,
    const tree_config_t &tree_config,
    dew_to_render_t *to_render,
    float fade_duration_ms,
    int viewport_height,
    double render_density_px,
    int min_cell_level,
    int top_lod, // see frustum_tree_walker_t::m_top_lod
    uint32_t virtual_frame_index, // the frame the virtual trees were last walked in
    uint64_t &points_rendered);

void destroy_render_node(
    render_node_t &node,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader,
    size_t *virtual_gpu_used);

void handle_attribute_change(
    render_list_t &render_list,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader);

} // namespace dew::converter
