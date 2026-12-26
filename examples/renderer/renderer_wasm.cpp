// WebGL2/WASM entry point for the point-cloud renderer. The React (JS) side owns the <canvas>, the DOM
// event handling, and the animation loop; this module owns the WebGL2 rendering (the desktop gl_renderer,
// ported to GLES3), the octree stream/decode pipeline, and the arcball camera math.
//
// Rendering is DIRTY-DRIVEN, not continuous: the module never installs a self-driving main loop. Instead
// it calls a JS `requestUpdate` callback whenever the frame would change (camera input, or an async
// storage read completing -- surfaced through vio::wasm's wake hook). JS coalesces those into a single
// requestAnimationFrame -> frame(), which pumps the cooperative loops and draws once, then goes idle.

#include <emscripten/bind.h>
#include <emscripten/emscripten.h>
#include <emscripten/html5.h>
#include <emscripten/html5_webgl.h>

#include "gl_renderer.h"
#include "view_camera.h"

#include <dew/render/aabb.h>
#include <dew/render/camera.h>
#include <dew/render/renderer.h>
#include <dew/render/environment_data_source.h>
#include <dew/render/axis_gizmo_data_source.h>
#include <dew/render/origin_anchor_data_source.h>

#include <dew/converter/converter_data_source.h>

#include "error.hpp" // the full dew_error_t (code + std::string msg)

#include <vio/objstore/create_object_store.h> // parse_connection_string, apply_connection_override
#include <vio/platform/wasm/event_loop_impl.h> // vio::wasm::pump / set_wake_hook

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <utility>

using namespace emscripten;

// A single renderer instance: GL context + render object graph + streaming data source + arcball camera.
// Constructed by create_renderer() (which does the async open) and handed to JS as an embind object.
class renderer_wasm_t
{
public:
  renderer_wasm_t() = default;

  ~renderer_wasm_t()
  {
    dispose();
  }

  // Release GL + data-source resources. Idempotent, so React can call it on unmount (and under
  // StrictMode's mount/unmount/mount cycle) to free the WebGL context immediately instead of waiting for
  // GC. After dispose() the instance must not be used again.
  void dispose()
  {
    // Detach the wake hook first so a late fetch completion cannot call into a disposed instance -- but
    // only if WE still own it. The hook is process-global; a newer instance (e.g. React StrictMode's
    // overlapping create/dispose) may have taken it over, and we must not clear that one.
    if (wake_owner() == this)
    {
      vio::wasm::set_wake_hook({});
      wake_owner() = nullptr;
    }
    _request_update = val::undefined();
    // Destroy the scene overlays (environment/gizmo/anchor) alongside the point-cloud source.
    if (_axis_gizmo)
    {
      dew_axis_gizmo_data_source_destroy(_axis_gizmo);
      _axis_gizmo = nullptr;
    }
    if (_origin_anchor)
    {
      dew_origin_anchor_data_source_destroy(_origin_anchor);
      _origin_anchor = nullptr;
    }
    if (_environment)
    {
      dew_environment_data_source_destroy(_environment);
      _environment = nullptr;
    }
    if (_cds)
    {
      dew_converter_data_source_destroy(_cds);
      _cds = nullptr;
    }
    // renderer/camera are owned by the render library; gl_renderer holds only non-owning refs.
    if (_gl_ctx)
    {
      emscripten_webgl_destroy_context(_gl_ctx);
      _gl_ctx = 0;
    }
  }

  // JS registers the redraw callback. Also wires vio's wake hook (fired when an async storage read
  // completes outside a frame) to it, so a fetch landing schedules exactly one redraw.
  void setRequestUpdate(val cb)
  {
    _request_update = std::move(cb);
    wake_owner() = this;
    vio::wasm::set_wake_hook([this]() { mark_dirty(); });
  }

  // Pump the cooperative loops (running any completed-read resumes + issuing new loads), then draw once.
  // Called from JS inside a requestAnimationFrame. w/h are the drawing-buffer pixel size.
  void frame(int w, int h)
  {
    emscripten_webgl_make_context_current(_gl_ctx);
    if (w != _width || h != _height)
      apply_size(w, h);
    vio::wasm::pump();
    if (const auto area = std::exchange(_orbit_area, std::nullopt); area && _render_points)
      _view->orbit_points_in(*area, *_gl);
    _view->update_map(_render_points ? &*_gl : nullptr);
    if (const auto at = std::exchange(_plane_at, std::nullopt); at && _render_points && _view->put_plane_at(at->first, at->second, *_gl))
      show_plane_a_while();
    update_overlays();
    _gl->draw(static_cast<clear>(int(clear::color) | int(clear::depth)), _width, _height);
    const bool plane_shows = emscripten_get_now() < _plane_shown_until;
    if (_show_plane || plane_shows)
      _view->draw_plane(*_gl);
    // Until it is gone again.
    if (plane_shows && !_show_plane)
      mark_dirty();
    // Rendering is dirty-driven: re-arm the next frame while a fade (node crossfade or LOD fade-in) is still
    // in progress, so it keeps animating with no camera input or IO in flight. Goes idle when animation ends.
    if (_cds && _render_points && dew_converter_data_source_is_animating(_cds))
      mark_dirty();
    ++_frames;
  }

  // Semantic camera ops. Inputs are normalized deltas (React divides pixel movement by canvas size); the
  // arcball owns the actual math. Each marks the frame dirty so JS schedules a redraw.
  void cameraRotate(float ndx, float ndy)
  {
    _view->rotate(ndx, ndy);
    mark_dirty();
  }
  void cameraRoll(float nd)
  {
    _view->roll(nd);
    mark_dirty();
  }
  void cameraPan(float ndx, float ndy)
  {
    _view->pan(ndx, ndy);
    mark_dirty();
  }
  void cameraDolly(float nd)
  {
    _view->dolly(nd);
    mark_dirty();
  }
  void cameraZoom(float nz)
  {
    _view->zoom(nz);
    mark_dirty();
  }

  void setAttribute(const std::string &name)
  {
    dew_converter_data_set_rendered_attribute(_cds, name.c_str(), uint32_t(name.size()));
    mark_dirty();
  }

  val getAttributeNames()
  {
    val out = val::array();
    uint32_t count = dew_converter_data_attribute_count(_cds);
    char buf[256];
    for (uint32_t i = 0; i < count; ++i)
    {
      uint32_t n = dew_converter_data_get_attribute_name(_cds, int(i), buf, sizeof(buf));
      size_t len = ::strnlen(buf, n < sizeof(buf) ? n : sizeof(buf)); // the C API may include a trailing NUL
      out.set(i, std::string(buf, buf + len));
    }
    return out;
  }

  val getAabb()
  {
    val mn = val::array();
    val mx = val::array();
    for (int i = 0; i < 3; ++i)
    {
      mn.set(i, _view->aabb().min[i]);
      mx.set(i, _view->aabb().max[i]);
    }
    val out = val::object();
    out.set("min", mn);
    out.set("max", mx);
    return out;
  }

  double getPointsRendered()
  {
    return _render_points ? double(dew_converter_data_source_get_points_rendered(_cds)) : 0.0;
  }

  // --- appearance (gl_renderer public fields) ---
  void setPointSize(float v)
  {
    if (_gl)
      _gl->point_world_size = v;
    mark_dirty();
  }
  void setGapFill(float v)
  {
    if (_gl)
      _gl->gap_fill = v;
    mark_dirty();
  }

  // --- streaming / level of detail (data-source tuning) ---
  // Octree refinement budget: a smaller screen-space pixel error draws more detail (and streams more).
  void setPixelErrorThreshold(double v)
  {
    dew_converter_data_source_set_pixel_error_threshold(_cds, v);
    mark_dirty();
  }
  // Runtime per-node LOD: target on-screen size (px) of a drawn point's morton cell -> uniform density.
  void setRenderDensityPx(double v)
  {
    dew_converter_data_source_set_render_density_px(_cds, v);
    mark_dirty();
  }
  // GPU memory budget in MB; the streamer evicts to stay under it.
  void setGpuMemoryBudgetMb(double mb)
  {
    if (mb < 0.0)
      mb = 0.0;
    dew_converter_data_source_set_gpu_memory_budget(_cds, static_cast<size_t>(mb) * 1024u * 1024u);
    mark_dirty();
  }

  // Streaming throughput (R22): how fast refinement converges after a camera move. Matters most on the
  // S3-latency browser deployment where they were previously frozen at 6 MB / 64.
  void setUploadBudgetPerFrameMb(double mb)
  {
    if (mb < 0.0)
      mb = 0.0;
    dew_converter_data_source_set_upload_budget_per_frame(_cds, static_cast<size_t>(mb) * 1024u * 1024u);
    mark_dirty();
  }
  void setMaxInFlightIo(int n)
  {
    if (n < 1)
      n = 1;
    dew_converter_data_source_set_max_in_flight_io(_cds, n);
    mark_dirty();
  }

  // Total CPU-memory budget (MB) for the streaming renderer -- derives the read-cache size, the decoded-
  // backlog byte cap, the virtual-resident budget and an in-flight-IO clamp. GPU memory is budgeted
  // separately (setGpuMemoryBudgetMb): GL buffers live outside the wasm heap.
  void setMemoryBudgetMb(double mb)
  {
    if (mb < 64.0)
      mb = 64.0;
    dew_converter_data_source_set_memory_budget(_cds, static_cast<uint64_t>(mb) * 1024u * 1024u);
    mark_dirty();
  }
  // {heapBytes, heapMax, budgetBytes, backlogBytes, readCacheBytes, residentBytes, brakeLevel}. heapBytes/
  // heapMax are the wasm heap and its link-time ceiling as of the last rendered frame; brakeLevel is
  // 0 none / 1 high / 2 critical (the heap-pressure brake tightening IO + cache caps).
  val getMemoryStats()
  {
    uint64_t heap_bytes = 0, heap_max = 0, budget = 0, backlog = 0, read_cache = 0, resident = 0;
    uint32_t brake = 0;
    dew_converter_data_source_get_memory_stats(_cds, &heap_bytes, &heap_max, &budget, &backlog, &read_cache, &resident, &brake);
    val stats = val::object();
    stats.set("heapBytes", double(heap_bytes));
    stats.set("heapMax", double(heap_max));
    stats.set("budgetBytes", double(budget));
    stats.set("backlogBytes", double(backlog));
    stats.set("readCacheBytes", double(read_cache));
    stats.set("residentBytes", double(resident));
    stats.set("brakeLevel", double(brake));
    return stats;
  }

  // --- virtual subnodes (A/B toggle + telemetry) ---
  void setEnableVirtualSubtrees(bool on)
  {
    dew_converter_data_source_set_enable_virtual_subtrees(_cds, on ? 1 : 0);
    mark_dirty();
  }
  bool getEnableVirtualSubtrees()
  {
    return dew_converter_data_source_get_enable_virtual_subtrees(_cds) != 0;
  }
  double getVirtualPromoted()
  {
    uint32_t p = 0;
    dew_converter_data_source_get_virtual_stats(_cds, &p, nullptr, nullptr, nullptr);
    return double(p);
  }
  double getVirtualGpuBytes()
  {
    uint64_t b = 0;
    dew_converter_data_source_get_virtual_stats(_cds, nullptr, &b, nullptr, nullptr);
    return double(b);
  }
  double getResidentCpuBytes()
  {
    uint64_t b = 0;
    dew_converter_data_source_get_virtual_stats(_cds, nullptr, nullptr, &b, nullptr);
    return double(b);
  }
  double getVirtualNodesDrawn()
  {
    uint32_t d = 0;
    dew_converter_data_source_get_virtual_stats(_cds, nullptr, nullptr, nullptr, &d);
    return double(d);
  }

  void setRenderPoints(bool show)
  {
    if (show == _render_points)
      return;
    _render_points = show;
    if (show)
      dew_renderer_add_data_source(_renderer, dew_converter_data_source_get(_cds));
    else
      dew_renderer_remove_data_source(_renderer, dew_converter_data_source_get(_cds));
    mark_dirty();
  }
  void setMinPointSpacing(double spacing)
  {
    dew_converter_data_source_set_min_point_spacing(_cds, spacing);
    mark_dirty();
  }
  double getMinPointSpacing()
  {
    return dew_converter_data_source_get_min_point_spacing(_cds);
  }
  void setDebugTransitions(bool on)
  {
    dew_converter_data_source_set_debug_transitions(_cds, on ? 1 : 0);
    mark_dirty();
  }
  val getFrameTimings()
  {
    if (const double now = emscripten_get_now(); now - _counted_from >= 1000.0)
    {
      _frames_per_second = std::lround(_frames * 1000.0 / (now - _counted_from));
      _frames = 0;
      _counted_from = now;
    }
    double tree_walk = 0, reconciliation = 0, upload = 0, refine = 0, frontier = 0, draw = 0, eviction = 0, total = 0;
    int registry_nodes = 0, active_set = 0, nodes_drawn = 0, transitioning = 0, evicted = 0, reconcile_destroyed = 0;
    int walker_nodes = 0, trees_pending = 0, io_in_flight = 0;
    uint64_t walker_points = 0;
    dew_converter_data_source_get_frame_timings(_cds, &tree_walk, &reconciliation, &upload, &refine, &frontier, &draw, &eviction, &total, &registry_nodes, &active_set, &nodes_drawn, &transitioning,
                                                &evicted, &reconcile_destroyed, &walker_nodes, &walker_points, &trees_pending, &io_in_flight);
    val out = val::object();
    out.set("framesPerSecond", double(_frames_per_second));
    out.set("total", total);
    out.set("treeWalk", tree_walk);
    out.set("reconciliation", reconciliation);
    out.set("upload", upload);
    out.set("refine", refine);
    out.set("frontier", frontier);
    out.set("draw", draw);
    out.set("eviction", eviction);
    out.set("walkerNodes", walker_nodes);
    out.set("walkerPoints", double(walker_points));
    out.set("treesPending", trees_pending);
    out.set("registryNodes", registry_nodes);
    out.set("activeSet", active_set);
    out.set("nodesDrawn", nodes_drawn);
    out.set("ioInFlight", io_in_flight);
    out.set("transitioning", transitioning);
    out.set("evicted", evicted);
    out.set("reconcileDestroyed", reconcile_destroyed);
    return out;
  }

  // --- scene overlays ---
  void setShowBoundingBoxes(bool show)
  {
    dew_converter_data_source_set_show_bounding_boxes(_cds, show ? 1 : 0);
    mark_dirty();
  }

  // --- camera ---
  // Pan within the dataset's ground plane (the desktop app's ctrl+right-drag gesture).
  void cameraPanGround(float ndx, float ndy)
  {
    _view->pan_ground(ndx, ndy);
    mark_dirty();
  }
  // Restore the fitted view, along the up axis in use.
  void resetView()
  {
    _view->reset();
    mark_dirty();
  }
  void cameraWalk(int right, int up, int back)
  {
    _view->walk(right, up, back);
    mark_dirty();
  }
  void setCameraMode(const std::string &name)
  {
    const camera_mode_t mode = mode_of(name);
    const bool changed = mode != _view->view().mode;
    _view->set_mode(mode);
    // The plane goes to the ground that is seen, unless it was put somewhere already.
    if (changed && mode == camera_mode_t::map && !_view->fitted())
      _plane_at = {0.5, 0.5};
    mark_dirty();
  }
  // The map is taken hold of, and let go of, at places on the canvas in fractions of it from its top left.
  void cameraPressMap(double x, double y)
  {
    _view->press_map(x, y);
    mark_dirty();
  }
  void cameraMoveMap(double x, double y)
  {
    _view->move_map(x, y);
    mark_dirty();
  }
  void cameraReleaseMap()
  {
    _view->release_map();
    mark_dirty();
  }
  void cameraZoomAt(float nz, double x, double y)
  {
    _view->zoom_map(nz, x, y);
    mark_dirty();
  }
  void raisePlane(double steps)
  {
    _view->raise_plane(steps);
    show_plane_a_while();
    mark_dirty();
  }
  void putPlaneAt(double x, double y)
  {
    _plane_at = {x, y};
    mark_dirty();
  }
  val getView()
  {
    const camera_view_t view = _view->view();
    const auto triple = [](const vec3d_t &v)
    {
      val out = val::array();
      for (const double n : v)
        out.call<void>("push", n);
      return out;
    };
    val out = val::object();
    out.set("mode", std::string(k_mode_names[size_t(view.mode)]));
    out.set("eye", triple(view.eye));
    out.set("target", triple(view.target));
    out.set("up", triple(view.up));
    return out;
  }
  void setView(val from)
  {
    const auto triple = [&from](const char *name)
    {
      vec3d_t out;
      for (unsigned n = 0; n < 3; n++)
        out[n] = from[name][n].as<double>();
      return out;
    };
    _view->set_view({mode_of(from["mode"].as<std::string>()), triple("eye"), triple("target"), triple("up")});
    mark_dirty();
  }
  void setUpAxis(int axis)
  {
    _view->set_up_axis(axis);
    mark_dirty();
  }
  void setShowPlane(bool show)
  {
    _show_plane = show;
    mark_dirty();
  }
  // Turn the sky and the ground with the plane the camera orbits in, rather than keep them on the up axis.
  void setSkyFollowsPlane(bool follow)
  {
    _sky_follows_plane = follow;
    mark_dirty();
  }
  // Where the ground is: from below all of the data, at 0, to above all of it, at 1.
  void setGroundHeight(double height)
  {
    _ground_height = height;
    mark_dirty();
  }
  void orbitArea(double left, double top, double right, double bottom)
  {
    _orbit_area = area_t{left, top, right, bottom};
    mark_dirty();
  }
  void levelPlane()
  {
    _view->level();
    mark_dirty();
  }
  void flipPlane()
  {
    _view->flip();
    mark_dirty();
  }
  val getOrbitPlane()
  {
    val out = val::object();
    out.set("tilt", _view->tilt());
    out.set("height", _view->plane_height());
    out.set("error", _view->orbit_error());
    out.set("points", _view->fitted() ? double(_view->fitted()->used) : 0.0);
    out.set("spread", _view->fitted() ? _view->fitted()->spread : 0.0);
    return out;
  }

private:
  friend renderer_wasm_t *create_renderer(std::string, std::string, std::string);

  static constexpr std::array<const char *, 3> k_mode_names = {"orbit", "map", "fps"}; // as camera_mode_t has them
  static camera_mode_t mode_of(const std::string &name)
  {
    const auto at = std::find(k_mode_names.begin(), k_mode_names.end(), name);
    return at == k_mode_names.end() ? camera_mode_t::orbit : camera_mode_t(at - k_mode_names.begin());
  }
  void show_plane_a_while()
  {
    _plane_shown_until = emscripten_get_now() + 1000.0;
  }

  void mark_dirty()
  {
    if (!_request_update.isUndefined() && !_request_update.isNull())
      _request_update();
  }

  // Which instance currently owns the single process-global vio wake hook (see setRequestUpdate/dispose).
  static renderer_wasm_t *&wake_owner()
  {
    static renderer_wasm_t *owner = nullptr;
    return owner;
  }

  void apply_size(int w, int h)
  {
    _width = w;
    _height = h;
    _view->set_viewport(w, h);
    dew_converter_data_source_set_viewport(_cds, w, h);
  }

  // Per-frame overlay upkeep (mirrors the desktop example): keep the gizmo + origin anchor on the current
  // orbit center, and point the sky the way the up axis or the orbit plane has it, with the ground below every point
  // that has been loaded.
  void update_overlays()
  {
    if (auto center = _view->orbit_center())
    {
      if (_axis_gizmo)
        dew_axis_gizmo_data_source_set_center(_axis_gizmo, center->data());
      if (_origin_anchor)
        dew_origin_anchor_data_source_set_center(_origin_anchor, center->data());
    }
    if (_environment && _cds)
    {
      double tmin[3], tmax[3];
      dew_converter_data_source_get_tight_aabb(_cds, tmin, tmax);
      _view->include(tmin, tmax);
      const sky_t sky = _view->sky(_sky_follows_plane, _ground_height);
      if (sky != _sky)
      {
        dew_environment_data_source_set_up_axis(_environment, sky.up.data());
        dew_environment_data_source_set_ground_z(_environment, sky.ground);
        _sky = sky;
      }
    }
  }

  static void on_aabb(double amin[3], double amax[3], void *user)
  {
    auto *self = static_cast<renderer_wasm_t *>(user);
    std::memcpy(self->_aabb_min, amin, 3 * sizeof(double));
    std::memcpy(self->_aabb_max, amax, 3 * sizeof(double));
    self->_aabb_ready = true;
  }

  EMSCRIPTEN_WEBGL_CONTEXT_HANDLE _gl_ctx = 0;
  dew_renderer_t *_renderer = nullptr;
  dew_camera_t *_camera = nullptr;
  std::unique_ptr<gl_renderer> _gl;
  dew_converter_data_source_t *_cds = nullptr;
  std::optional<view_camera_t> _view;
  // Scene overlays ported from the desktop example: procedural sky + ground grid, corner axis gizmo, and a
  // small origin anchor at the orbit center.
  dew_environment_data_source_t *_environment = nullptr;
  dew_axis_gizmo_data_source_t *_axis_gizmo = nullptr;
  dew_origin_anchor_data_source_t *_origin_anchor = nullptr;
  bool _render_points = true;
  bool _show_plane = false;
  bool _sky_follows_plane = false;
  double _ground_height = 0.0;
  // What the environment was told last.
  std::optional<sky_t> _sky;
  std::optional<area_t> _orbit_area;
  std::optional<std::pair<double, double>> _plane_at;
  double _plane_shown_until = 0; // as emscripten_get_now() has it
  int _frames = 0;
  long _frames_per_second = 0;
  double _counted_from = emscripten_get_now();
  int _width = 0;
  int _height = 0;
  val _request_update = val::undefined();
  bool _aabb_ready = false;
  double _aabb_min[3] = {0, 0, 0};
  double _aabb_max[3] = {0, 0, 0};
};

// Async factory (suspends via Asyncify while the root tree + AABB load, so JS gets a Promise<Renderer>).
// canvas_selector is a CSS selector for the React-owned <canvas> (e.g. "#points-canvas"). url is the dataset
// location -- scheme + bucket/prefix, e.g. "s3://bucket/prefix". connection_string is a vio connection
// string (the SAME grammar and keys the CLI tools use, minus the URL) carrying the remaining connection
// parameters, e.g. "endpoint=https://host:9000;access_key_id=..;secret_access_key=..;path_style=true".
renderer_wasm_t *create_renderer(std::string canvas_selector, std::string url, std::string connection_string)
{
  auto *r = new renderer_wasm_t();

  // 1. WebGL2 context on the React-owned canvas. preserveDrawingBuffer=false is correct for on-demand
  //    rendering -- the compositor retains the last drawn frame between redraws.
  EmscriptenWebGLContextAttributes attrs;
  emscripten_webgl_init_context_attributes(&attrs);
  attrs.majorVersion = 2;
  attrs.minorVersion = 0;
  attrs.alpha = false;
  attrs.depth = true;
  attrs.stencil = false;
  attrs.antialias = true;
  attrs.preserveDrawingBuffer = false;
  r->_gl_ctx = emscripten_webgl_create_context(canvas_selector.c_str(), &attrs);
  if (r->_gl_ctx <= 0)
  {
    emscripten_console_error("createRenderer: failed to create a WebGL2 context on the canvas selector");
    delete r;
    return nullptr;
  }
  emscripten_webgl_make_context_current(r->_gl_ctx);

  // 2. Resolve + install the credentials for the dataset's provider from the connection string (the 'url'
  //    key is ignored here). getenv is meaningless in the browser, so the credentials must be in the string.
  if (auto applied = vio::objstore::apply_connection_override(url, connection_string); !applied)
  {
    emscripten_console_error(("createRenderer: " + applied.error().msg).c_str());
    delete r;
    return nullptr;
  }

  // 3. Render object graph + streaming data source. data_source_create opens the dataset, which drives
  //    the (Asyncify) busy-yield in request_root -- this call suspends until the root tree is loaded.
  r->_renderer = dew_renderer_create();
  r->_camera = dew_camera_create();
  r->_view.emplace(r->_camera);
  r->_gl = std::make_unique<gl_renderer>(r->_renderer, r->_camera);

  dew_error_t err{};
  r->_cds = dew_converter_data_source_create(url.c_str(), uint32_t(url.size()), &err, r->_renderer);
  if (err.code != 0 || !r->_cds)
  {
    emscripten_console_error(err.msg.empty() ? "createRenderer: failed to open dataset" : err.msg.c_str());
    delete r;
    return nullptr;
  }
  // 4. Fit the camera to the dataset AABB (request is async; suspend until the callback fires). This acts on
  //    the converter data source directly, so it does not need the source registered with the renderer yet.
  dew_converter_data_source_request_aabb(r->_cds, &renderer_wasm_t::on_aabb, r);
  while (!r->_aabb_ready)
  {
    vio::wasm::pump();
    emscripten_sleep(0);
  }

  // 5. Add the scene overlays + the point cloud. Data sources draw in ADD ORDER (dew_renderer_frame
  //    emits them in the order they were added, with no sorting), and the environment paints a full-screen
  //    sky + ground grid with depth-test OFF -- so it MUST be added before the point cloud or it would paint
  //    over it. Mirror the desktop example: environment first, then the points.
  const int w0 = 1, h0 = 1; // real size arrives with the first frame() call
  r->apply_size(w0, h0);
  dew_aabb_t aabb;
  std::memcpy(aabb.min, r->_aabb_min, 3 * sizeof(double));
  std::memcpy(aabb.max, r->_aabb_max, 3 * sizeof(double));
  r->_view->show(aabb, k_default_up_axis);
  r->_environment = dew_environment_data_source_create(r->_renderer, 0.0, r->_view->grid_size());
  dew_renderer_add_data_source(r->_renderer, dew_environment_data_source_get(r->_environment));

  dew_renderer_add_data_source(r->_renderer, dew_converter_data_source_get(r->_cds));

  // The node bounding-box overlay is a sub-source of the converter (visibility toggled by
  // setShowBoundingBoxes). It must be registered with the renderer to draw at all; add it AFTER the points
  // so its lines (drawn with depth-test off) paint on top of them. Mirrors the desktop example.
  dew_renderer_add_data_source(r->_renderer, dew_converter_data_source_get_bbox_data_source(r->_cds));

  // 6. Orbit-center overlays: the corner XYZ axis gizmo + a small origin anchor, sized to ~5% of the AABB
  //    diagonal (scale-appropriate for arbitrary datasets). update_overlays() keeps them on the orbit center.
  const vec3d_t center = middle(r->_view->aabb());
  const double overlay_size = diagonal(r->_view->aabb()) * 0.05;
  r->_axis_gizmo = dew_axis_gizmo_data_source_create(r->_renderer, center.data(), overlay_size);
  dew_renderer_add_data_source(r->_renderer, dew_axis_gizmo_data_source_get(r->_axis_gizmo));
  r->_origin_anchor = dew_origin_anchor_data_source_create(r->_renderer, center.data(), overlay_size);
  dew_renderer_add_data_source(r->_renderer, dew_origin_anchor_data_source_get(r->_origin_anchor));

  return r;
}

EMSCRIPTEN_BINDINGS(dew_render)
{
  class_<renderer_wasm_t>("Renderer")
    .function("setRequestUpdate", &renderer_wasm_t::setRequestUpdate)
    .function("frame", &renderer_wasm_t::frame)
    .function("cameraRotate", &renderer_wasm_t::cameraRotate)
    .function("cameraRoll", &renderer_wasm_t::cameraRoll)
    .function("cameraPan", &renderer_wasm_t::cameraPan)
    .function("cameraDolly", &renderer_wasm_t::cameraDolly)
    .function("cameraZoom", &renderer_wasm_t::cameraZoom)
    .function("cameraPanGround", &renderer_wasm_t::cameraPanGround)
    .function("resetView", &renderer_wasm_t::resetView)
    .function("cameraWalk", &renderer_wasm_t::cameraWalk)
    .function("setCameraMode", &renderer_wasm_t::setCameraMode)
    .function("cameraPressMap", &renderer_wasm_t::cameraPressMap)
    .function("cameraMoveMap", &renderer_wasm_t::cameraMoveMap)
    .function("cameraReleaseMap", &renderer_wasm_t::cameraReleaseMap)
    .function("cameraZoomAt", &renderer_wasm_t::cameraZoomAt)
    .function("raisePlane", &renderer_wasm_t::raisePlane)
    .function("putPlaneAt", &renderer_wasm_t::putPlaneAt)
    .function("getView", &renderer_wasm_t::getView)
    .function("setView", &renderer_wasm_t::setView)
    .function("setUpAxis", &renderer_wasm_t::setUpAxis)
    .function("setShowPlane", &renderer_wasm_t::setShowPlane)
    .function("setSkyFollowsPlane", &renderer_wasm_t::setSkyFollowsPlane)
    .function("setGroundHeight", &renderer_wasm_t::setGroundHeight)
    .function("orbitArea", &renderer_wasm_t::orbitArea)
    .function("levelPlane", &renderer_wasm_t::levelPlane)
    .function("flipPlane", &renderer_wasm_t::flipPlane)
    .function("getOrbitPlane", &renderer_wasm_t::getOrbitPlane)
    .function("setRenderPoints", &renderer_wasm_t::setRenderPoints)
    .function("setMinPointSpacing", &renderer_wasm_t::setMinPointSpacing)
    .function("getMinPointSpacing", &renderer_wasm_t::getMinPointSpacing)
    .function("setDebugTransitions", &renderer_wasm_t::setDebugTransitions)
    .function("getFrameTimings", &renderer_wasm_t::getFrameTimings)
    .function("setAttribute", &renderer_wasm_t::setAttribute)
    .function("getAttributeNames", &renderer_wasm_t::getAttributeNames)
    .function("getAabb", &renderer_wasm_t::getAabb)
    .function("getPointsRendered", &renderer_wasm_t::getPointsRendered)
    .function("setPointSize", &renderer_wasm_t::setPointSize)
    .function("setGapFill", &renderer_wasm_t::setGapFill)
    .function("setPixelErrorThreshold", &renderer_wasm_t::setPixelErrorThreshold)
    .function("setRenderDensityPx", &renderer_wasm_t::setRenderDensityPx)
    .function("setGpuMemoryBudgetMb", &renderer_wasm_t::setGpuMemoryBudgetMb)
    .function("setUploadBudgetPerFrameMb", &renderer_wasm_t::setUploadBudgetPerFrameMb)
    .function("setMaxInFlightIo", &renderer_wasm_t::setMaxInFlightIo)
    .function("setMemoryBudgetMb", &renderer_wasm_t::setMemoryBudgetMb)
    .function("getMemoryStats", &renderer_wasm_t::getMemoryStats)
    .function("setEnableVirtualSubtrees", &renderer_wasm_t::setEnableVirtualSubtrees)
    .function("getEnableVirtualSubtrees", &renderer_wasm_t::getEnableVirtualSubtrees)
    .function("getVirtualPromoted", &renderer_wasm_t::getVirtualPromoted)
    .function("getVirtualGpuBytes", &renderer_wasm_t::getVirtualGpuBytes)
    .function("getResidentCpuBytes", &renderer_wasm_t::getResidentCpuBytes)
    .function("getVirtualNodesDrawn", &renderer_wasm_t::getVirtualNodesDrawn)
    .function("setShowBoundingBoxes", &renderer_wasm_t::setShowBoundingBoxes)
    .function("dispose", &renderer_wasm_t::dispose);

  function("createRenderer", &create_renderer, allow_raw_pointers());
}
