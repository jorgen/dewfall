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
#include "render_pipeline.hpp"

#include "data_source.hpp"
#include "frustum.hpp"
#include "memory_budget.hpp" // estimate_node_cpu_bytes / estimate_node_gpu_bytes (byte-gated IO)
#include "native_node_data_loader.hpp" // loaded_node_impl_data_t (salvage data_handler on promotion)
#include "point_gap.hpp"
#include "renderer.hpp"
#include "resident_source.hpp"
#include "virtual_tree.hpp" // destroy_virtual_subtree

#include <vio/thread_pool.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <thread>

namespace dew::converter
{
using namespace dew::core;

bool render_node_less_than(const tree_walker_data_t &lhs, const tree_walker_data_t &rhs)
{
  if (lhs.lod == rhs.lod)
  {
    auto node_equals = lhs.node <=> rhs.node;
    if (node_equals == std::strong_ordering::equal)
    {
      return lhs.input_id < rhs.input_id;
    }
    return node_equals == std::strong_ordering::less;
  }
  return lhs.lod < rhs.lod;
}

void destroy_render_node(render_node_t &node, render::callback_manager_t &callbacks, render::node_data_loader_t *node_loader, size_t *virtual_gpu_used)
{
  // If a worker thread is converting this node, we must wait for it to finish
  // before we can safely touch the node's data.
  if (node.io_state == render_node_io_state::converting)
  {
    while (!node.convert_done.load(std::memory_order_acquire))
      std::this_thread::yield();
  }
  // R11: a resident-build job may be in flight writing node.pending_resident; wait before freeing the node.
  if (node.resident_building)
  {
    while (!node.resident_ready.load(std::memory_order_acquire))
      std::this_thread::yield();
    node.resident_building = false;
  }
  if (node.load_handle != render::invalid_load_handle)
  {
    node_loader->cancel(node.load_handle);
    node.load_handle = render::invalid_load_handle;
  }
  node.loaded_data.release();
  if (node.gpu_state == render_node_gpu_state::uploaded)
  {
    for (auto &buf : node.gpu_buffers)
    {
      if (buf.user_ptr)
        callbacks.do_destroy_buffer(buf);
    }
  }
  if (node.params_buffer.user_ptr)
    callbacks.do_destroy_buffer(node.params_buffer);
  // Tear down any virtual subtree children-first (spin-waits in-flight materialize) before freeing the resident
  // it reads from. Ordering guarantees no materialize job dereferences a freed resident_source.
  if (node.virtual_root)
    destroy_virtual_subtree(node.virtual_root, callbacks, virtual_gpu_used);
  node.resident.reset();
  node.resident_handler.reset();
  node.is_virtual_source = false;
  node.draw_suppressed = false;
  node.gpu_state = render_node_gpu_state::none;
  node.io_state = render_node_io_state::none;
}

bool node_is_busy(const render_node_t &node)
{
  if (node.io_state == render_node_io_state::converting && !node.convert_done.load(std::memory_order_acquire))
    return true;
  if (node.resident_building && !node.resident_ready.load(std::memory_order_acquire))
    return true;
  if (node.virtual_root && virtual_subtree_has_inflight(*node.virtual_root))
    return true;
  return false;
}

static uint64_t node_key(const node_id_t &id)
{
  uint64_t key;
  static_assert(sizeof(key) == sizeof(id));
  std::memcpy(&key, &id, sizeof(key));
  return key;
}

size_t resident_bytes(const render_node_t &node)
{
  if (node.resident)
    return node.resident->cpu_bytes; // the handler is the same one, and in this
  if (!node.resident_handler)
    return 0;
  const auto &info = node.resident_handler->data_info;
  return size_t(info[0].size) + (info[1].data ? size_t(info[1].size) : 0);
}

kept_nodes_t::key_t kept_nodes_t::key_of(const tree_walker_data_t &data)
{
  return {node_key(data.node), uint64_t(data.input_id.data) << 32 | data.input_id.sub};
}

void kept_nodes_t::add(render_node_ptr node)
{
  const key_t key = key_of(node->walker_data);
  if (auto old = _age_of.find(key); old != _age_of.end())
    give_up(_by_age.find(old->second));
  entry_t entry{std::move(node), 0, 0};
  entry.virtual_bytes = entry.node->virtual_root ? virtual_subtree_gpu_bytes(*entry.node->virtual_root) : 0;
  entry.cpu_bytes = resident_bytes(*entry.node);
  _monolith_bytes += entry.node->gpu_memory_size;
  _virtual_bytes += entry.virtual_bytes;
  _cpu_bytes += entry.cpu_bytes;
  _age_of[key] = _next_age;
  _by_age.emplace(_next_age++, std::move(entry));

  // The budgets go by bytes. A buffer has a cost of its own, which counts where the nodes are small.
  constexpr size_t most_nodes = 4096;
  if (_by_age.size() > most_nodes)
    give_up_oldest();
}

render_node_ptr kept_nodes_t::remove(by_age_t::iterator it)
{
  entry_t entry = std::move(it->second);
  _age_of.erase(key_of(entry.node->walker_data));
  _by_age.erase(it);
  _monolith_bytes -= entry.node->gpu_memory_size;
  _virtual_bytes -= entry.virtual_bytes;
  _cpu_bytes -= entry.cpu_bytes;
  return std::move(entry.node);
}

void kept_nodes_t::give_up(by_age_t::iterator it)
{
  render_node_ptr node = remove(it);
  destroy_render_node(*node, _callbacks, nullptr, &_virtual_gpu_used); // nothing is being loaded for it
}

render_node_ptr kept_nodes_t::take(const tree_walker_data_t &wanted)
{
  auto age = _age_of.find(key_of(wanted));
  return age == _age_of.end() ? nullptr : remove(_by_age.find(age->second));
}

bool kept_nodes_t::give_up_oldest()
{
  if (_by_age.empty())
    return false;
  give_up(_by_age.begin());
  return true;
}

bool kept_nodes_t::give_up_oldest_resident()
{
  if (_cpu_bytes == 0)
    return false;
  give_up(std::find_if(_by_age.begin(), _by_age.end(), [](const auto &entry) { return entry.second.cpu_bytes > 0; }));
  return true;
}

void kept_nodes_t::clear()
{
  while (give_up_oldest())
    ;
}

void let_go_of_render_node(
    render_node_ptr node,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader,
    size_t *virtual_gpu_used,
    render_list_t &deferred_destroy,
    kept_nodes_t &kept)
{
  if (node_is_busy(*node))
  {
    // A worker is still decoding this departed node; destroying it now would spin-wait the main thread.
    // Defer it -- the data source drains pending_destroy each frame once the job finishes.
    deferred_destroy.push_back(std::move(node));
    return;
  }
  if (node->loads_salvage_only)
  {
    if (node->load_handle != render::invalid_load_handle)
      node_loader->cancel(node->load_handle);
    node->load_handle = render::invalid_load_handle;
    node->loaded_data.release();
    node->loads_salvage_only = false;
    node->salvage_lost = true;
    node->io_state = render_node_io_state::loaded;
  }
  const bool has_monolith = node->gpu_state == render_node_gpu_state::uploaded;
  const bool has_cut = node->monolith_freed && node->virtual_root;
  if (!node->resident_building && (has_monolith || has_cut))
    kept.add(std::move(node));
  else
    destroy_render_node(*node, callbacks, node_loader, virtual_gpu_used);
}

render_list_t build_render_list(
    const std::vector<tree_walker_data_t> &walker_nodes,
    render_list_t &&previous_list,
    float fade_duration_ms,
    const render::frustum_t &frustum,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader,
    size_t *virtual_gpu_used,
    render_list_t &deferred_destroy,
    kept_nodes_t &kept)
{
  render_list_t new_list;
  new_list.reserve(walker_nodes.size() + 16);

  const auto enter = [&](const tree_walker_data_t &wanted) {
    render_node_ptr node = kept.take(wanted);
    if (!node)
      node = std::make_unique<render_node_t>();
    // What comes back into the view was there all along. What is wanted again because the camera came closer fades in
    // over the coarser points that are drawn in its place.
    const bool was_there = node->left_view;
    node->left_view = false;
    node->walker_data = wanted;
    node->fade_state = was_there ? render_node_fade_state::steady : render_node_fade_state::fade_in;
    node->fade_ms = was_there ? fade_duration_ms : 0.0f;
    new_list.push_back(std::move(node));
  };

  const auto leave = [&](render_node_ptr node) {
    const auto &box = node->walker_data.aabb;
    const bool in_view = node->walker_data.frustum_visible && frustum.test_aabb(box.min, box.max) != render::frustum_intersection_t::outside;
    if (in_view && node->gpu_state == render_node_gpu_state::uploaded)
    {
      if (node->fade_state != render_node_fade_state::fade_out)
      {
        node->fade_ms = node->fade_state == render_node_fade_state::fade_in ? std::max(fade_duration_ms - node->fade_ms, 0.0f) : 0.0f;
        node->fade_state = render_node_fade_state::fade_out;
      }
      if (node->fade_ms < fade_duration_ms)
      {
        new_list.push_back(std::move(node));
        return;
      }
    }
    // One that was on its way out in the view is not all there.
    node->left_view = !in_view && node->fade_state != render_node_fade_state::fade_out;
    let_go_of_render_node(std::move(node), callbacks, node_loader, virtual_gpu_used, deferred_destroy, kept);
  };

  auto wit = walker_nodes.begin();
  auto pit = previous_list.begin();

  while (wit != walker_nodes.end() || pit != previous_list.end())
  {
    if (pit == previous_list.end() || (wit != walker_nodes.end() && render_node_less_than(*wit, (*pit)->walker_data)))
    {
      enter(*wit);
      ++wit;
    }
    else if (wit == walker_nodes.end() || render_node_less_than((*pit)->walker_data, *wit))
    {
      leave(std::move(*pit));
      ++pit;
    }
    else
    {
      auto &pnode = **pit;
      pnode.walker_data.frustum_visible = wit->frustum_visible;
      std::memcpy(pnode.walker_data.format, wit->format, sizeof(wit->format));
      std::memcpy(pnode.walker_data.locations, wit->locations, sizeof(wit->locations));
      pnode.walker_data.point_count = wit->point_count;
      pnode.walker_data.aabb = wit->aabb;
      pnode.walker_data.tight_aabb = wit->tight_aabb;
      if (pnode.fade_state == render_node_fade_state::fade_out)
      {
        // From as much of it as is still there.
        pnode.fade_state = render_node_fade_state::fade_in;
        pnode.fade_ms = std::max(fade_duration_ms - pnode.fade_ms, 0.0f);
      }
      new_list.push_back(std::move(*pit));
      ++wit;
      ++pit;
    }
  }

  return new_list;
}

// normalize_attribute_to_float moved to point_buffer_render_helper.hpp (shared with the virtual-node upload).

// Fetch decompressed data from the loader and store on the node.
// This does morton decode + attribute extraction (CPU-heavy).
// Runs on a worker thread — signals completion via node.convert_done atomic.
static void convert_node_data(render_node_t &node, render::node_data_loader_t *node_loader)
{
  node.loaded_data = node_loader->get_data(node.load_handle);
  node.load_handle = render::invalid_load_handle;

  if (!node.loaded_data.vertex_data || node.loaded_data.point_count == 0)
  {
    node.loaded_data.release();
  }
  else if (!node.loads_salvage_only) // the rest is of the monolith, which is being drawn
  {
    node.point_count = node.loaded_data.point_count;
    node.offset = node.loaded_data.offset;
    node.draw_type = node.loaded_data.draw_type;
    node.prefix_count = node.loaded_data.prefix_count; // survives loaded_data.release() after upload
    node.has_lod_order = node.loaded_data.has_lod_order;
    node.gap_in_steps = node.has_lod_order ? measured_gap(node.prefix_count, node.point_count) : 0.0;
    node.gpu_memory_size = node.loaded_data.vertex_data_size + node.loaded_data.attribute_data_size
                          + node.loaded_data.rep_level_data_size
                          + sizeof(node.camera_view) + sizeof(node.params_data);
  }
  node.convert_done.store(true, std::memory_order_release);
}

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
    size_t virtual_gpu_used,
    std::vector<render::loaded_node_data_t> *reap_sink,
    kept_nodes_t *kept)
{
  using clock = std::chrono::high_resolution_clock;
  auto to_ms = [](auto d) { return std::chrono::duration<double, std::milli>(d).count(); };

  io_upload_stats_t stats;
  // Departed-but-busy nodes parked outside the render list still pin decoded CPU buffers in the same heap.
  stats.backlog_bytes = limits.deferred_backlog_bytes;
  std::vector<priority_entry_t> load_list;
  std::vector<priority_entry_t> upload_list;
  // On the GPU, next to what is in view. The room is given to what is in view when there is no other.
  std::vector<priority_entry_t> beside_view;
  size_t beside_view_bytes = 0;

  // Phase A: Single pass — compute distances, advance state machine, classify nodes
  auto t0 = clock::now();
  for (int i = 0; i < int(render_list.size()); i++)
  {
    auto &node = *render_list[i];
    // Distance to the NEAREST point of the node's TIGHT AABB (the smallest cell round its points). With per-point LOD in the shader
    // this is no longer the visible-density lever -- it only (a) bounds how many points we submit
    // (draw_size = prefix down to the finest level any part of the node needs) and (b) prioritizes IO
    // closest-first. Nearest guarantees the fine near points are submitted; the shader culls the far ones.
    const auto &taabb = node.walker_data.tight_aabb;
    glm::dvec3 nearest = glm::clamp(camera_position, taabb.min, taabb.max);
    node.cached_distance = glm::length(nearest - camera_position);

    const priority_entry_t entry{i, node.cached_distance, node.walker_data.frustum_visible, node.walker_data.lod};

    if (node.gpu_state == render_node_gpu_state::uploaded)
    {
      stats.gpu_memory_used += node.gpu_memory_size;
      if (!node.walker_data.frustum_visible && node.fade_state != render_node_fade_state::fade_out && node.io_state == render_node_io_state::loaded && !node.is_virtual_source && !node.resident_building)
      {
        beside_view.push_back(entry);
        beside_view_bytes += node.gpu_memory_size;
      }
    }

    switch (node.io_state)
    {
    case render_node_io_state::loading:
      if (node.load_handle != render::invalid_load_handle && node_loader->is_ready(node.load_handle))
      {
        node.io_state = render_node_io_state::converting;
        node.convert_done.store(false, std::memory_order_relaxed);
        convert_pool.enqueue([&node, node_loader] { convert_node_data(node, node_loader); });
      }
      else
      {
        stats.io_in_flight++;
      }
      stats.backlog_bytes += estimate_node_cpu_bytes(node.walker_data);
      if (!node.loads_salvage_only)
        stats.projected_gpu_bytes += estimate_node_gpu_bytes(node.walker_data);
      break;
    case render_node_io_state::converting:
      if (node.convert_done.load(std::memory_order_acquire))
      {
        if (node.loads_salvage_only)
        {
          if (node.loaded_data._impl_data)
            node.resident_handler = std::static_pointer_cast<loaded_node_impl_data_t>(node.loaded_data._impl_data)->data_handler;
          if (reap_sink)
            reap_sink->push_back(std::move(node.loaded_data));
          node.loaded_data.release();
          node.loads_salvage_only = false;
          node.io_state = render_node_io_state::loaded;
          break;
        }
        if (node.loaded_data.vertex_data && node.loaded_data.point_count > 0)
        {
          node.io_state = render_node_io_state::loaded;
          upload_list.push_back(entry);
        }
        else
        {
          node.io_state = node.loaded_data.decode_failed ? render_node_io_state::failed : render_node_io_state::none;
        }
      }
      stats.backlog_bytes += estimate_node_cpu_bytes(node.walker_data);
      if (!node.loads_salvage_only)
        stats.projected_gpu_bytes += estimate_node_gpu_bytes(node.walker_data);
      break;
    case render_node_io_state::loaded:
      // Charge ONLY while awaiting upload: a steady-state node keeps io_state==loaded after upload, but its
      // decoded buffers were reaped then (loaded_data.release() nulls pointers, not the sizes) and its GPU
      // bytes are already in gpu_memory_used above -- charging here too would permanently starve new IO.
      if (node.gpu_state == render_node_gpu_state::none)
      {
        upload_list.push_back(entry);
        // Decoded outputs are exact now; the decode inputs are still alive via _impl_data's data_handler
        // until the post-upload reap, so keep charging the estimate for them.
        stats.backlog_bytes += node.loaded_data.vertex_data_size + node.loaded_data.attribute_data_size + node.loaded_data.rep_level_data_size + estimate_node_input_bytes(node.walker_data);
        stats.projected_gpu_bytes += node.gpu_memory_size;
      }
      break;
    case render_node_io_state::none:
      // monolith_freed: a live virtual cut represents this leaf; don't reload its monolith (R3). On un-promotion
      // the promoter clears monolith_freed + io_state so it reloads here.
      if ((node.gpu_state == render_node_gpu_state::none || node.loads_salvage_only) && node.fade_state != render_node_fade_state::fade_out && !node.monolith_freed)
        load_list.push_back(entry);
      break;
    case render_node_io_state::failed:
      break;
    }
  }
  auto t1 = clock::now();
  stats.scan_classify_ms = to_ms(t1 - t0);

  // The virtual nodes of the leaves in the list. What the kept nodes have is given up as it is needed.
  const size_t wanted_virtual_bytes = virtual_gpu_used - (kept ? std::min(kept->virtual_bytes(), virtual_gpu_used) : 0);
  const auto nearest_first = [](const priority_entry_t &a, const priority_entry_t &b) { return a.distance < b.distance; };
  std::sort(beside_view.begin(), beside_view.end(), nearest_first);
  const auto make_room = [&](size_t bytes, bool for_the_view) {
    const auto fits = [&] {
      return stats.gpu_memory_used + wanted_virtual_bytes + (kept ? kept->monolith_bytes() + kept->virtual_bytes() : 0) + bytes <= limits.gpu_memory_budget;
    };
    while (!fits() && kept && kept->give_up_oldest())
      ;
    while (!fits() && for_the_view && !beside_view.empty())
    {
      auto &node = *render_list[beside_view.back().index];
      beside_view.pop_back();
      stats.gpu_memory_used -= node.gpu_memory_size;
      beside_view_bytes -= node.gpu_memory_size;
      destroy_render_node(node, callbacks, node_loader, nullptr);
      node.gpu_memory_size = 0;
      node.salvage_lost = false;
      node.monolith_shown = false;
      node.fade_state = render_node_fade_state::fade_in;
      node.fade_ms = 0.0f;
    }
    return fits();
  };
  make_room(0, true); // the budget can have been made smaller

  // What is beside the view is loaded ahead, which must not cost what was in view a moment ago.
  const size_t beside_view_budget = limits.gpu_memory_budget / 8;

  // Phase B: Schedule IO — what is in view first, closest first. A node is as close as what it is a coarser copy of, and
  // comes before it.
  auto dist_cmp = [](const priority_entry_t &a, const priority_entry_t &b) {
    if (a.visible != b.visible)
      return a.visible;
    return a.distance != b.distance ? a.distance < b.distance : a.lod > b.lod;
  };
  std::sort(load_list.begin(), load_list.end(), dist_cmp);

  for (auto &entry : load_list)
  {
    if (stats.io_in_flight >= limits.max_concurrent_io)
      break;
    if (stats.io_scheduled >= limits.max_new_io_per_frame)
      break;
    auto &node = *render_list[entry.index];
    // Byte gates (closest-first, so `break` like the upload loop -- a far node must not leapfrog a near one).
    // The backlog gate is what bounds CPU-heap growth: without it, every decoded node frees an IO slot while
    // its buffers wait (possibly forever, if the GPU budget is full) in the same heap. The GPU-fit gate skips
    // loads the upload loop could not accept anyway, so nothing is decoded just to stall.
    const uint64_t est_cpu = estimate_node_cpu_bytes(node.walker_data);
    const uint64_t est_gpu = node.loads_salvage_only ? 0 : estimate_node_gpu_bytes(node.walker_data);
    // Escape hatch: always admit the closest node when nothing is in flight or awaiting upload. A single
    // node whose estimate exceeds the cap must still make progress, else it blocks itself (and everything
    // behind it) forever.
    const bool pipeline_empty = stats.io_in_flight == 0 && stats.backlog_bytes == limits.deferred_backlog_bytes;
    if (!pipeline_empty && stats.backlog_bytes + est_cpu > limits.decoded_backlog_cap)
    {
      stats.io_denied_backlog++;
      break;
    }
    // The rest of the list is beside the view too.
    if (!entry.visible && beside_view_bytes + stats.projected_gpu_bytes + est_gpu > beside_view_budget)
      break;
    const size_t can_be_freed = entry.visible ? beside_view_bytes : 0;
    if (stats.gpu_memory_used - can_be_freed + wanted_virtual_bytes + stats.projected_gpu_bytes + est_gpu > limits.gpu_memory_budget)
    {
      stats.io_denied_gpu++;
      break;
    }
    native_load_request_t req;
    std::memcpy(req.format, node.walker_data.format, sizeof(req.format));
    std::memcpy(req.locations, node.walker_data.locations, sizeof(req.locations));
    req.tree_config = tree_config;
    // Only leaves (with promotion on) can become virtual subnodes, so only they need the salvage blobs shipped
    // back by the wasm worker loader; interior nodes skip the extra transfer.
    req.want_salvage = promote_leaves && node.walker_data.is_leaf;
    node.load_handle = node_loader->request_load(&req, sizeof(req));
    node.io_state = render_node_io_state::loading;
    stats.io_in_flight++;
    stats.io_scheduled++;
    stats.backlog_bytes += est_cpu;
    stats.projected_gpu_bytes += est_gpu;
  }
  auto t2 = clock::now();
  stats.schedule_io_ms = to_ms(t2 - t1);

  // Phase C: Upload to GPU — sort by distance, normalize then transfer
  std::sort(upload_list.begin(), upload_list.end(), dist_cmp);
  size_t bytes_uploaded = 0;
  double normalize_total = 0;
  double gpu_transfer_total = 0;

  for (auto &entry : upload_list)
  {
    if (bytes_uploaded >= limits.max_upload_bytes)
      break;
    auto &node = *render_list[entry.index];
    auto &loaded = node.loaded_data;
    const bool should_normalize = attribute_should_normalize(loaded.attribute_type, loaded.attribute_components, attr_min, attr_max);
    if (should_normalize) // it is uploaded as floats
      node.gpu_memory_size = loaded.vertex_data_size + size_t(loaded.point_count) * size_t(loaded.attribute_components) * sizeof(float) + loaded.rep_level_data_size + sizeof(node.camera_view) + sizeof(node.params_data);

    // Unified GPU budget (R7): leave room for the virtual nodes' total (last frame) so real + virtual together
    // are bounded by gpu_memory_budget, not just the real monoliths.
    if (!entry.visible && beside_view_bytes + node.gpu_memory_size > beside_view_budget)
      break;
    if (!make_room(node.gpu_memory_size, entry.visible))
      break;
    if (!entry.visible)
      beside_view_bytes += node.gpu_memory_size;

    // Normalize attribute if needed (CPU work)
    auto tn0 = clock::now();
    std::shared_ptr<uint8_t[]> normalized_data;
    uint32_t normalized_size = 0;
    if (should_normalize)
    {
      normalized_data = normalize_attribute_to_float(loaded.attribute_data, loaded.attribute_data_size,
                                                      loaded.attribute_type, loaded.attribute_components,
                                                      loaded.point_count, attr_min, attr_max,
                                                      normalized_size);
    }
    auto tn1 = clock::now();
    normalize_total += to_ms(tn1 - tn0);

    // GPU buffer creation + transfer
    auto tg0 = clock::now();
    callbacks.do_create_buffer(node.gpu_buffers[0], dew_buffer_type_vertex);
    callbacks.do_initialize_buffer(node.gpu_buffers[0], loaded.vertex_type, loaded.vertex_components, int(loaded.vertex_data_size), loaded.vertex_data);

    callbacks.do_create_buffer(node.gpu_buffers[1], dew_buffer_type_vertex);
    if (should_normalize)
      callbacks.do_initialize_buffer(node.gpu_buffers[1], dew_type_r32, loaded.attribute_components, int(normalized_size), normalized_data.get());
    else
      callbacks.do_initialize_buffer(node.gpu_buffers[1], loaded.attribute_type, loaded.attribute_components, int(loaded.attribute_data_size), loaded.attribute_data);

    // Per-point rep_level (u8x1, normalized to [0,1] in the shader) for the per-point LOD test.
    if (loaded.rep_level_data && loaded.rep_level_data_size)
    {
      callbacks.do_create_buffer(node.gpu_buffers[3], dew_buffer_type_vertex);
      callbacks.do_initialize_buffer(node.gpu_buffers[3], dew_type_u8, dew_components_1, int(loaded.rep_level_data_size), loaded.rep_level_data);
    }

    auto offset = to_glm(tree_config.offset) + to_glm(node.offset);
    node.camera_view = glm::mat4(camera_frame.projection * glm::translate(camera_frame.view, offset));
    callbacks.do_create_buffer(node.gpu_buffers[2], dew_buffer_type_uniform);
    callbacks.do_initialize_buffer(node.gpu_buffers[2], dew_type_r32, dew_components_4x4, sizeof(node.camera_view), &node.camera_view);

    bool is_mono = (loaded.draw_type == dew_dyn_points_1);
    node.params_data = glm::vec4(0.0f, 1.0f, 0.0f, is_mono ? 1.0f : 0.0f);
    callbacks.do_create_buffer(node.params_buffer, dew_buffer_type_uniform);
    callbacks.do_initialize_buffer(node.params_buffer, dew_type_r32, dew_components_4, sizeof(node.params_data), &node.params_data);

    node.gpu_state = render_node_gpu_state::uploaded;
    // A spanning leaf may later want virtual subdivision, which needs the pre-reorder morton codes. Salvage the
    // data_handler (already in memory, about to be freed) before release; promotion decides per-frame.
    if (promote_leaves && node.walker_data.is_leaf && !node.resident_handler && node.loaded_data._impl_data)
    {
      auto impl = std::static_pointer_cast<loaded_node_impl_data_t>(node.loaded_data._impl_data);
      node.resident_handler = impl->data_handler;
      // Worker-loader path: the load was REQUESTED while promotion was off (want_salvage false), so no salvage
      // blobs came back and the lift is empty even though promotion is on now. Arm the R5-recovery reload so
      // the promoter re-acquires the handler; otherwise this leaf is stranded on its full-res monolith. (The
      // native loader always carries the handler in _impl_data, so this never arms there.)
      if (!node.resident_handler)
        node.salvage_lost = true;
    }
    // The decoded CPU buffers (several MB of shared_ptr[]) were copied into GL above and are dead now. Freeing
    // them here would cascade ~loaded_node_impl_data_t / ~read_request_t on the render thread (the largest
    // non-GL cost in the frame profile). Hand them to a reap sink drained on a worker instead; releasing the
    // moved-from node clears its now-stale raw pointers.
    if (reap_sink)
      reap_sink->push_back(std::move(node.loaded_data));
    node.loaded_data.release();
    auto tg1 = clock::now();
    gpu_transfer_total += to_ms(tg1 - tg0);

    bytes_uploaded += node.gpu_memory_size;
    stats.gpu_memory_used += node.gpu_memory_size;
    stats.uploads_done++;
  }

  stats.normalize_ms = normalize_total;
  stats.gpu_upload_ms = gpu_transfer_total;

  return stats;
}

void update_fades(
    render_list_t &render_list,
    float delta_ms,
    float fade_duration_ms)
{
  for (auto &np : render_list)
  {
    auto &node = *np;
    if (node.gpu_state != render_node_gpu_state::uploaded)
      continue;

    node.fade_ms += delta_ms;

    if (node.fade_state == render_node_fade_state::fade_in)
    {
      if (node.fade_ms >= fade_duration_ms)
      {
        node.fade_ms = fade_duration_ms;
        node.fade_state = render_node_fade_state::steady;
      }
    }
  }
}

// Per-point LOD SUBMIT BOUND. The visible density is decided per point in the shader (each point culled by its
// own distance); this only bounds how many points we submit so the shader has everything it might draw. The
// finest level any part of the node needs is set by the NEAREST point (node.cached_distance). Shared core in
// lod_draw_size_from_prefix (point_buffer_render_helper.hpp), reused by the virtual-node emit.
static uint32_t compute_lod_draw_size(const render_node_t &node, const render::frame_camera_cpp_t &camera, const tree_config_t &tree_config, int viewport_height, double render_density_px, int min_cell_level)
{
  if (!node.has_lod_order || node.point_count == 0)
    return node.point_count;
  return lod_draw_size_from_prefix(node.prefix_count, node.point_count, node.cached_distance, camera.projection[1][1], viewport_height, tree_config.scale, render_density_px, min_cell_level);
}

// How much of a node is on screen: 0 none, 1 all, between while it fades. A leaf that a virtual tree draws in place of
// is as much there as that tree's root is.
static float node_shown(const render_node_t &node, float fade_duration_ms, uint32_t virtual_frame_index)
{
  if (node.draw_suppressed)
    return node.virtual_root && node.fade_state != render_node_fade_state::fade_out ? virtual_node_shown(*node.virtual_root, fade_duration_ms, virtual_frame_index) : 0.0f;
  if (node.gpu_state != render_node_gpu_state::uploaded || node.point_count == 0)
    return 0.0f;
  switch (node.fade_state)
  {
  case render_node_fade_state::steady: return 1.0f;
  case render_node_fade_state::fade_in: return std::clamp(node.fade_ms / fade_duration_ms, 0.0f, 1.0f);
  case render_node_fade_state::fade_out: return 1.0f - std::clamp(node.fade_ms / fade_duration_ms, 0.0f, 1.0f);
  }
  return 0.0f;
}

using shown_by_node_t = ankerl::unordered_dense::map<uint64_t, octants_shown_t>;

// What is drawn over each node that has children in the list. A node whose points are in several parts counts as there
// when all of them are, and so do the nodes of an octant, which can be several where the level between is left out. One
// that is out of view is not drawn, and is not missed: it must not make the dots grow in what is seen of its octant.
static shown_by_node_t find_shown_octants(const render_list_t &render_list, float fade_duration_ms, uint32_t virtual_frame_index)
{
  ankerl::unordered_dense::map<uint64_t, const node_aabb_t *> boxes;
  boxes.reserve(render_list.size());
  for (auto &np : render_list)
    boxes.emplace(node_key(np->walker_data.node), &np->walker_data.aabb);

  constexpr float unseen = 2.0f;
  shown_by_node_t shown;
  for (auto &np : render_list)
  {
    const uint64_t parent = node_key(np->walker_data.parent);
    auto box = boxes.find(parent);
    if (box == boxes.end())
      continue;
    auto [it, is_new] = shown.try_emplace(parent);
    if (is_new)
      it->second.fill(unseen);
    float &octant = it->second[octant_of(*box->second, np->walker_data.aabb)];
    octant = std::min(octant, np->walker_data.frustum_visible ? node_shown(*np, fade_duration_ms, virtual_frame_index) : 1.0f);
  }
  for (auto &[parent, octants] : shown)
    for (float &octant : octants)
      if (octant == unseen)
        octant = 0.0f;
  return shown;
}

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
    int top_lod,
    uint32_t virtual_frame_index,
    uint64_t &points_rendered)
{
  int nodes_drawn = 0;
  points_rendered = 0;

  // Per-frame per-point-LOD constants (same for every node). The shader turns view depth gl_Position.w into a
  // grid level: cells = lod_density_scale * w / lod_px_scale; W = log2(cells); keep point iff rep_level >= W.
  const float lod_px_scale = float(camera.projection[1][1] * 0.5 * double(viewport_height));
  const float lod_density_scale = tree_config.scale > 0.0 ? float(render_density_px / tree_config.scale) : 0.0f;

  const shown_by_node_t shown_octants = find_shown_octants(render_list, fade_duration_ms, virtual_frame_index);
  const auto add_point_gap = [&](dew_draw_group_t &group, const render_node_t &node) {
    const float part = node.walker_data.is_leaf ? 1.0f : coarse_dot_part(node.walker_data.lod, top_lod);
    const auto it = shown_octants.find(node_key(node.walker_data.node));
    set_point_gap(group, part * drawn_gap(node.gap_in_steps, node.has_lod_order ? min_cell_level : 0, tree_config.scale, node.walker_data.aabb), render_density_px,
                  it == shown_octants.end() ? octants_shown_t{} : it->second, node.walker_data.aabb, to_glm(tree_config.offset) + to_glm(node.offset));
  };

  // Pass 1: steady opaque nodes
  for (auto &np : render_list)
  {
    auto &node = *np;
    if (node.gpu_state != render_node_gpu_state::uploaded)
      continue;
    if (node.draw_suppressed) // a live virtual cut replaces this leaf's own monolith draw
      continue;
    if (!node.walker_data.frustum_visible)
      continue;
    if (node.fade_state != render_node_fade_state::steady)
      continue;

    auto offset = to_glm(tree_config.offset) + to_glm(node.offset);
    node.camera_view = glm::mat4(camera.projection * glm::translate(camera.view, offset));
    callbacks.do_modify_buffer(node.gpu_buffers[2], 0, sizeof(node.camera_view), &node.camera_view);

    if (node.params_buffer.user_ptr)
      callbacks.do_destroy_buffer(node.params_buffer);

    node.draw_list[0] = {dew_dyn_points_bm_vertex, node.gpu_buffers[0].user_ptr};
    node.draw_list[1] = {dew_dyn_points_bm_color, node.gpu_buffers[1].user_ptr};
    node.draw_list[2] = {dew_dyn_points_bm_camera, node.gpu_buffers[2].user_ptr};
    node.draw_list[3] = {dew_dyn_points_bm_replevel, node.gpu_buffers[3].user_ptr};

    // Submit the prefix down to the finest level the nearest part of the node needs; the shader culls the rest
    // per point (near dense, far coarse). One opaque draw -- no per-node screen-door split.
    const uint32_t draw_size = compute_lod_draw_size(node, camera, tree_config, viewport_height, render_density_px, min_cell_level);
    dew_draw_group_t draw_group = {node.draw_type, node.draw_list, 4, int(draw_size), node.walker_data.lod, lod_px_scale, lod_density_scale, 0, 0, {}, {}};
    add_point_gap(draw_group, node);
    dew_to_render_add_render_group(to_render, draw_group);

    points_rendered += draw_size;
    nodes_drawn++;
    node.monolith_shown = true;
  }

  // Pass 2: fading nodes
  for (auto &np : render_list)
  {
    auto &node = *np;
    if (node.gpu_state != render_node_gpu_state::uploaded)
      continue;
    if (node.draw_suppressed) // a live virtual cut replaces this leaf's own monolith draw
      continue;
    if (node.fade_state == render_node_fade_state::steady)
      continue;
    if (!node.walker_data.frustum_visible && node.fade_state != render_node_fade_state::fade_out)
      continue;

    float alpha;
    if (node.fade_state == render_node_fade_state::fade_in)
      alpha = node.fade_ms / fade_duration_ms;
    else
      alpha = 1.0f - node.fade_ms / fade_duration_ms;
    alpha = std::clamp(alpha, 0.0f, 1.0f);

    if (alpha <= 0.0f)
      continue;

    auto offset = to_glm(tree_config.offset) + to_glm(node.offset);
    node.camera_view = glm::mat4(camera.projection * glm::translate(camera.view, offset));
    callbacks.do_modify_buffer(node.gpu_buffers[2], 0, sizeof(node.camera_view), &node.camera_view);

    bool is_mono = (node.draw_type == dew_dyn_points_1);
    node.params_data = glm::vec4(alpha, 1.0f, is_mono ? 1.0f : 0.0f, is_mono ? 1.0f : 0.0f);

    if (!node.params_buffer.user_ptr)
    {
      callbacks.do_create_buffer(node.params_buffer, dew_buffer_type_uniform);
      callbacks.do_initialize_buffer(node.params_buffer, dew_type_r32, dew_components_4, sizeof(node.params_data), &node.params_data);
    }
    else
    {
      callbacks.do_modify_buffer(node.params_buffer, 0, sizeof(node.params_data), &node.params_data);
    }

    node.draw_list[0] = {dew_dyn_points_bm_vertex, node.gpu_buffers[0].user_ptr};
    node.draw_list[1] = {dew_dyn_points_bm_color, node.gpu_buffers[1].user_ptr};
    node.draw_list[2] = {dew_dyn_points_bm_camera, node.gpu_buffers[2].user_ptr};
    node.draw_list[3] = {dew_dyn_points_bm_old_color, node.gpu_buffers[1].user_ptr};
    node.draw_list[4] = {dew_dyn_points_bm_params, node.params_buffer.user_ptr};
    node.draw_list[5] = {dew_dyn_points_bm_replevel, node.gpu_buffers[3].user_ptr};

    // Node-level crossfade animates the whole node via its params alpha; same per-point LOD submit + shader
    // cull as the steady pass so density is consistent across the fade<->steady transition.
    const uint32_t draw_size = compute_lod_draw_size(node, camera, tree_config, viewport_height, render_density_px, min_cell_level);
    dew_draw_group_t draw_group = {dew_dyn_points_crossfade, node.draw_list, 6, int(draw_size), node.walker_data.lod, lod_px_scale, lod_density_scale, 0, 0, {}, {}};
    add_point_gap(draw_group, node);
    dew_to_render_add_render_group(to_render, draw_group);

    points_rendered += draw_size;
    nodes_drawn++;
    node.monolith_shown = true;
  }

  return nodes_drawn;
}

void handle_attribute_change(
    render_list_t &render_list,
    render::callback_manager_t &callbacks,
    render::node_data_loader_t *node_loader)
{
  for (auto &np : render_list)
  {
    auto &node = *np;
    // A worker thread may still be in convert_node_data (writing loaded_data + prefix_count/has_lod_order);
    // wait for it before we release/reload, same guard as destroy_render_node.
    if (node.io_state == render_node_io_state::converting)
    {
      while (!node.convert_done.load(std::memory_order_acquire))
        std::this_thread::yield();
    }
    if (node.load_handle != render::invalid_load_handle)
    {
      node_loader->cancel(node.load_handle);
      node.load_handle = render::invalid_load_handle;
    }
    node.loaded_data.release();
    node.loads_salvage_only = false;
    node.monolith_shown = false;
    if (node.gpu_state == render_node_gpu_state::uploaded)
    {
      if (node.gpu_buffers[1].user_ptr)
        callbacks.do_destroy_buffer(node.gpu_buffers[1]);
      if (node.gpu_buffers[0].user_ptr)
        callbacks.do_destroy_buffer(node.gpu_buffers[0]);
      if (node.gpu_buffers[2].user_ptr)
        callbacks.do_destroy_buffer(node.gpu_buffers[2]);
      if (node.gpu_buffers[3].user_ptr)
        callbacks.do_destroy_buffer(node.gpu_buffers[3]);
      if (node.params_buffer.user_ptr)
        callbacks.do_destroy_buffer(node.params_buffer);
      node.gpu_state = render_node_gpu_state::none;
    }
    node.io_state = render_node_io_state::none;
  }
}

} // namespace dew::converter
