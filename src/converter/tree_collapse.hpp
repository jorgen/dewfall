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
#pragma once

// Leaf collapse at finality: leaves reference contiguous SUBSETS of big morton-sorted ingest
// chunks while a tree is building; once a subtree can never receive points again (its morton_max
// is below the pass watermark), each leaf's subsets are merged into the leaf's own storage unit
// (<= node_point_limit points, one compressed blob per attribute) and the chunk units are
// discarded through the checkpoint freed machinery when their last referencing tree collapses.
// After collapse the cache -- and therefore the bucket, which uploads units verbatim as one
// object per blob -- is per-node: a renderer downloads exactly a node's blobs, whole objects.
//
// Runs at the START of each LOD pass, before LOD generation: the affected leaves are already
// immutable, and level-5 LOD sampling then reads the small per-node units instead of
// re-decompressing whole chunks per node. Sequencing: collapse -> LOD -> checkpoint (finality is
// gated on tree_t::leaves_collapsed) -> band upload.

#include "tree.hpp"
#include "tree_lod_generator.hpp" // child_storage_map_t + shared quantize/slice helpers
#include "work_window.hpp"

#include <vio/event_loop.h>
#include <vio/event_pipe.h>

#include <atomic>
#include <functional>
#include <vector>

namespace dew::core
{
class attributes_configs_t;
}

namespace dew::converter
{
using namespace dew::core;
class storage_handler_t;

struct collapse_job_t
{
  tree_id_t tree_id;
  int level;
  uint32_t node_index; // index into tree->data[level]
  input_data_id_t new_id;
  points_collection_t collection;  // snapshot of the leaf's subsets (the leaf is immutable)
  child_storage_map_t sources;     // unit id -> {attributes_id, locations}
  // Worker outputs:
  attributes_id_t generated_attributes_id = {};
  std::vector<storage_location_t> generated_locations;
  morton::morton192_t generated_min = {};
  morton::morton192_t generated_max = {};
  bool failed = false;
  bool applied = false; // set by apply_results after the tree consumed the outputs
};

class tree_collapse_runner_t
{
public:
  tree_collapse_runner_t(vio::event_loop_t &event_loop, work_window_t &work_window, tree_registry_t &tree_registry, storage_handler_t &storage, attributes_configs_t &attributes_configs);

  // Tree loop only; one pass at a time. Enumerates every loaded building tree that the pass
  // target proves final-able, merges its uncollapsed leaves on the thread pool, applies the
  // results on the tree loop (rewriting collections, releasing chunk references) and then calls
  // on_done exactly once -- synchronously when there is nothing to collapse.
  //
  // The leaves are a second copy of the chunks. With `commit` they are done in rounds, along the curve as the
  // chunks are, and commit is called in between with what goes on once what the round let go of is free: the next
  // is written there, and the file is not twice as large as it has to be. Without, all are done in one.
  using continue_t = std::function<void()>;
  void collapse_for_pass(const morton::morton192_t &target, std::function<void(continue_t &&)> commit, std::function<void()> on_done);

  void merge_worker(collapse_job_t &job); // pool thread

  // Less than this let go of is not worth a checkpoint of its own.
  static constexpr uint64_t worth_a_commit = 256u << 10;

  // The bytes let go of since the last commit of the pass. They are free once a checkpoint has committed.
  uint64_t released_bytes() const
  {
    return _released_bytes;
  }

private:
  void handle_worker_done();
  void apply_results();
  void start_round();

  vio::event_loop_t &_event_loop;
  work_window_t &_work_window;
  tree_registry_t &_tree_registry;
  storage_handler_t &_storage;
  attributes_configs_t &_attributes_configs;

  vio::event_pipe_t<void> _worker_done;

  std::vector<collapse_job_t> _jobs;
  std::atomic<uint32_t> _completed = 0;
  std::function<void()> _on_done;
  std::function<void(continue_t &&)> _commit;
  // The jobs of the round, of all of the pass.
  size_t _round_begin = 0;
  size_t _round_end = 0;
  uint64_t _round_points = 0;
  uint64_t _released_bytes = 0;
};

} // namespace dew::converter
