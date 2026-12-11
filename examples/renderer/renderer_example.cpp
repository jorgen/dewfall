// The OpenGL viewer: one window on the vio event loop, drawn by vui's toolkit (vui::ui), with the
// scene in all of it and the controls in a drawer over its left edge (ui::drawer_t), which a
// button shuts and opens and whose edge is dragged to make it wider or narrower.
//
// The scene is dew's draw groups drawn by gl_renderer, into a texture rather than to the window.
// The toolkit draws the window, and shows that texture in a box (ui::texture_t). To read a GL
// texture of ours it has to draw with our GL context, so the context is made here and lent to it
// (ui::run_config_t::gl_context), which also makes GL what the toolkit draws with. The toolkit
// presents: nothing here draws to the window or swaps its buffers.
//
// Everything runs on the loop's thread, so the scene and the controls share plain state and
// nothing is locked. The toolkit leaves the context's state as its own frame set it, so the scene
// sets the state it draws with every time (viewer_t::frame). The controls never call into the
// scene: they edit viewer_t::wanted and queue requests, and the scene applies them at its next
// frame, with its framebuffer bound.

// dewpp.hpp is the umbrella over the generated C++ wrapper; it pulls in the C headers it wraps, so
// the per-module includes those replaced are gone. First, ahead of glad: glad.h includes
// <windows.h>, whose `near` and `far` macros erase the wrapper's fields of those names.
#include <dew/dewpp.hpp>

#include <dew/converter/converter.h>
#include <dew/converter/converter_data_source.h>

#include "include/glad/glad.h"

#include "gl_renderer.h"
#include "plane_fit.h"
#include "ply_import.h"
#include "slider.h"

#include <vio/event_loop.h>
#include <vio/operation/sleep.h>
#include <vio/run.h>
#include <vio/task.h>
#include <vui/context.h>
#include <vui/ui/ui.h>
#include <vui/ui/widgets.h>
#include <vui/vui.h>

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace
{
namespace ui = vui::ui;
using namespace std::chrono_literals;

// Dataset selection. A dataset is either a local .dew file (a bare path or file://) or a cloud object
// store addressed by URL: s3://bucket/prefix or az://container/prefix. Cloud credentials / endpoint /
// region come from the connection string (semicolon-separated key=value; see vio connection_string.h),
// e.g. "anonymous=true;region=eu-north-1" for a public S3 bucket, or "account=...;account_key=..." /
// "account=...;sas=..." for Azure.
//
// A local .ply file will do as well: it is converted first, for as long as it is shown (ply_import.h).
//
// CLI: renderer_example [url] [connection]. With no arguments the open form is pre-filled with a
// public sample dataset; a url on the command line loads straight away.
// The public demo datasets. All three are anonymous-read in the same bucket, so one connection
// string serves them and picking one is a single click -- no retyping a URL to try another.
struct public_dataset_t
{
  const char *label;
  const char *url;
};
constexpr std::array<public_dataset_t, 3> k_public_datasets{{
  {"Sw. Anny", "s3://limilind-public/points/g_sw_anny"},
  {"Kosciol Libusza", "s3://limilind-public/points/kosciol_libusza"},
  {"Palac Moszna", "s3://limilind-public/points/palac_moszna"},
}};
constexpr const char *k_default_url = k_public_datasets[0].url;
constexpr const char *k_default_connection = "anonymous=true;region=eu-north-1";

double halfway(const dew_aabb_t &aabb, int dimension)
{
  double aabb_width = aabb.max[dimension] - aabb.min[dimension];
  return aabb.min[dimension] + (aabb_width / 2);
}
std::array<double, 3> get_aabb_center(const dew_aabb_t &aabb)
{
  return {halfway(aabb, 0), halfway(aabb, 1), halfway(aabb, 2)};
}
double diagonal(const dew_aabb_t &aabb)
{
  const double dx = aabb.max[0] - aabb.min[0], dy = aabb.max[1] - aabb.min[1], dz = aabb.max[2] - aabb.min[2];
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// Default colored attribute, matching the WebGL renderer's precedence (web/src/usePointCloudRenderer.ts):
// 'rgb', then 'intensity', then the first attribute that isn't the coordinates ('xyz'), else the first
// name ('xyz'). The attribute list places 'xyz' first. Matching is case-insensitive.
int pick_default_attribute(const std::vector<std::string> &names)
{
  auto ieq = [](const std::string &a, const char *b) {
    if (a.size() != std::strlen(b))
      return false;
    for (size_t i = 0; i < a.size(); i++)
      if (std::tolower((unsigned char)a[i]) != (unsigned char)b[i])
        return false;
    return true;
  };
  int intensity = -1, first_non_xyz = -1;
  for (int i = 0; i < int(names.size()); i++)
  {
    if (ieq(names[i], "rgb"))
      return i;
    if (intensity < 0 && ieq(names[i], "intensity"))
      intensity = i;
    if (first_non_xyz < 0 && !ieq(names[i], "xyz"))
      first_non_xyz = i;
  }
  if (intensity >= 0)
    return intensity;
  if (first_non_xyz >= 0)
    return first_non_xyz;
  return 0;
}

// The dataset's extent, asked for ASYNCHRONOUSLY and waited on.
//
// Not dew_converter_data_source_get_tight_aabb: that returns an accumulator which fills in as nodes
// are streamed, so straight after opening it is still empty -- framing the camera on it points at
// nothing and the screen stays black. request_aabb answers once the root tree is in.
//
// The wait parks the loop's thread, as opening the dataset just before it does: both windows stand
// still until the root tree is in. The answer comes from one of dew's own threads, which need
// nothing from this loop.
void wait_for_aabb(dew_converter_data_source_t *source, dew_aabb_t &out)
{
  struct aabb_callback_state_t
  {
    std::mutex wait;
    std::condition_variable cv;
    bool done = false;
    double aabb_min[3];
    double aabb_max[3];
  };

  aabb_callback_state_t state;
  std::unique_lock<std::mutex> lock(state.wait);
  auto callback = [](double aabb_min[3], double aabb_max[3], void *user_ptr) {
    auto *answered = (aabb_callback_state_t *)user_ptr;
    std::unique_lock<std::mutex> inner(answered->wait);
    memcpy(answered->aabb_min, aabb_min, sizeof(answered->aabb_min));
    memcpy(answered->aabb_max, aabb_max, sizeof(answered->aabb_max));
    answered->done = true;
    answered->cv.notify_one();
  };
  dew_converter_data_source_request_aabb(source, callback, &state);
  // Predicate, not a bare wait: the callback can land before we get here, and a lost notify would
  // hang the app -- which is worse than the black screen it replaced.
  state.cv.wait(lock, [&state] { return state.done; });
  memcpy(out.min, state.aabb_min, sizeof(state.aabb_min));
  memcpy(out.max, state.aabb_max, sizeof(state.aabb_max));
}

// The range of settings_t::point_world_size.
constexpr float k_smallest_point = 0.0001f;
constexpr float k_largest_point = 1.0f;

// Everything the panel sets. The panel writes viewer_t::wanted; the scene applies what differs
// from what it last applied.
struct settings_t
{
  // The camera's controller: an arcball, or else FPS.
  bool arcball = true;
  // Show the plane the arcball orbits in, and the controls that turn it.
  bool show_plane = false;
  bool render_points = true;
  int attribute = 0;
  float screen_fraction_threshold = 0.65f;
  float render_density_px = 0.8f;
  // Draw no more than about one point per this far, in the dataset's units: for scans that overlap.
  bool limit_spacing = false;
  float min_point_spacing = 0.01f;
  // 512 MB (was 64): a bigger resident budget cuts the eviction/re-upload churn that a low budget forces on
  // every camera move -- the main lever, together with non-blocking eviction, against interaction stutter.
  int gpu_memory_budget_mb = 512;
  // Streaming is network-latency-bound (each blob is a separate GET), so more concurrent reads hide latency.
  int max_in_flight_io = 128;
  bool show_bounding_boxes = false;
  bool debug_transitions = false;
  float point_world_size = 0.05f;
  float lod_scale_base = 1.1f;
  int up_axis = 4;
  friend bool operator==(const settings_t &, const settings_t &) = default;
};

const std::vector<std::string> k_up_axes = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};

std::array<double, 3> up_of(int axis)
{
  std::array<double, 3> up{};
  up[size_t(axis / 2)] = axis % 2 == 0 ? 1.0 : -1.0;
  return up;
}

double along(const std::array<double, 3> &axis, const double point[3])
{
  return axis[0] * point[0] + axis[1] * point[1] + axis[2] * point[2];
}

double lowest_along(const std::array<double, 3> &axis, const double min[3], const double max[3])
{
  double lowest = std::numeric_limits<double>::max();
  for (int corner = 0; corner < 8; ++corner)
  {
    const double point[3] = {corner & 1 ? max[0] : min[0], corner & 2 ? max[1] : min[1], corner & 4 ? max[2] : min[2]};
    lowest = std::min(lowest, along(axis, point));
  }
  return lowest;
}

// What the scene reports back, as of its last frame.
struct stats_t
{
  uint64_t points_rendered = 0;
  // The least spacing in effect: what was asked for, rounded as the dataset's resolution has it.
  double point_spacing = 0;
  double tree_walk = 0, reconciliation = 0, upload = 0, refine = 0, frontier = 0, draw = 0, eviction = 0, total = 0;
  int registry_nodes = 0, active_set = 0, nodes_drawn = 0, transitioning = 0, evicted = 0, reconcile_destroyed = 0;
  int walker_nodes = 0, walker_trees_pending = 0, io_in_flight = 0;
  uint64_t walker_total_points = 0;
  // Pictures of the scene drawn in the last whole second.
  int frames_per_second = 0;
};

// A part of the scene's box, in fractions of it from its top left.
struct area_t
{
  double left = 0, top = 0, right = 0, bottom = 0;
};

struct held_buttons_t
{
  bool left = false;
  bool middle = false;
  bool right = false;
};

// The scene: the dew renderer and camera, the texture they are drawn into, and everything that
// belongs to the dataset being shown.
class viewer_t
{
public:
  // `context` is current, and glad has loaded GL through it. It is the one lent to the toolkit,
  // and outlives this.
  viewer_t(dewpp::renderer_t renderer, dewpp::camera_t camera, vui::gl_context_t &context)
    : _context(&context)
    , _renderer(std::move(renderer))
    , _camera(std::move(camera))
  {
    _gl.emplace(_renderer.handle(), _camera.handle());
  }

  // ---- the panel's side

  settings_t wanted;
  // Fill in the frame timings of stats(): the panel is showing them.
  bool collect_timings = false;
  // Pixels at the picture's left edge that the controls are drawn over.
  int covered_left = 0;
  // The next drag over the scene picks an area rather than turning the camera.
  bool picking = false;

  [[nodiscard]] bool loaded() const
  {
    return bool(_points);
  }
  [[nodiscard]] const std::string &url() const
  {
    return _url;
  }
  [[nodiscard]] const std::string &connection() const
  {
    return _connection;
  }
  [[nodiscard]] const std::vector<std::string> &attributes() const
  {
    return _attribute_names;
  }
  // How large the dataset is, corner to corner.
  [[nodiscard]] double across() const
  {
    return diagonal(_aabb);
  }
  [[nodiscard]] const stats_t &stats() const
  {
    return _stats;
  }
  // Counts the datasets opened, so the panel can tell that one arrived.
  [[nodiscard]] unsigned generation() const
  {
    return _generation;
  }
  // Why the last open failed; empty when it did not.
  [[nodiscard]] const std::string &error() const
  {
    return _error;
  }
  void clear_error()
  {
    _error.clear();
  }
  // The URL of the open that is queued or whose file is being converted, or nullptr.
  [[nodiscard]] const std::string *opening() const
  {
    return _import ? &_import->source() : _request ? &_request->url : nullptr;
  }
  // For how many seconds the file that is to be shown has been converting, if one is.
  [[nodiscard]] std::optional<int> converting() const
  {
    return _import ? std::optional<int>(_import->seconds()) : std::nullopt;
  }
  // The scene's picture, for a ui::texture_t. It is drawn through a framebuffer object, so its
  // bottom row comes first: shown with a source of negative height. Empty until the first frame.
  [[nodiscard]] const ui::native_texture_t &picture() const
  {
    return _picture;
  }

  // Orbit in the average plane of the points seen in `area`: at the next frame, which has the GL context to look for
  // them with.
  void orbit_area(const area_t &area)
  {
    _orbit_area = area;
  }
  // Orbit in the level plane again, around the same center.
  void orbit_level()
  {
    if (!_arcball)
      return;
    double center[3];
    dew_arcball_get_center(_arcball.handle(), center);
    dew_arcball_set_plane(_arcball.handle(), center, _up.data());
    _fitted.reset();
    _orbit_error.clear();
  }
  // Orbit on the other side of the plane, looking at it from there.
  void flip_plane()
  {
    if (!_arcball)
      return;
    dew_arcball_flip_plane(_arcball.handle());
  }
  // How many degrees the plane the camera orbits in is off level.
  [[nodiscard]] double orbit_tilt() const
  {
    double up[3] = {_up[0], _up[1], _up[2]};
    if (_arcball)
      dew_arcball_get_up_axis(_arcball.handle(), up);
    const double length = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    return std::acos(std::clamp(std::abs(along(_up, up)) / length, 0.0, 1.0)) * 180.0 / 3.14159265358979323846;
  }
  // The plane of the area that was picked last, if the camera orbits in it.
  [[nodiscard]] const std::optional<fitted_plane_t> &fitted() const
  {
    return _fitted;
  }
  // Why the last area gave no plane; empty when it did.
  [[nodiscard]] const std::string &orbit_error() const
  {
    return _orbit_error;
  }

  // Open a dataset, in place of the one shown if there is one. Opening blocks until the dataset's
  // root is in, so it waits two frames: the panel gets to say that it is opening first.
  void request_open(std::string url, std::string connection)
  {
    _request = request_t{std::move(url), std::move(connection), _frame_number + 2};
  }

  // ---- the scene's side

  // Draw the scene into its picture, `size` pixels large.
  void frame(vui::extent_t size)
  {
    ++_frame_number;
    if (const auto now = std::chrono::steady_clock::now(); now - _counted_from >= 1s)
    {
      _stats.frames_per_second = int(_frame_number - _counted_frame);
      _counted_frame = _frame_number;
      _counted_from = now;
    }
    // Made current every frame, not once: a window of the toolkit's own (its file picker, where
    // the system has no dialog) may have made another context current since.
    if (!_gl || size.width <= 0 || size.height <= 0 || !_context->make_current())
      return;
    if (size != _size && !resize(size))
      return;
    // The toolkit draws with this context too and leaves its own state behind. This is what
    // gl_renderer draws with and does not set itself, each as GL starts with it.
    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glDisable(GL_FRAMEBUFFER_SRGB);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glBindFramebuffer(GL_FRAMEBUFFER, _framebuffer);
    glViewport(0, 0, size.width, size.height);

    if (_import)
    {
      // What is shown stays, and can be moved about in, until there is something to show instead.
      const auto state = _import->poll();
      if (state != ply_import_t::state_t::running)
      {
        auto import = std::move(_import);
        if (state == ply_import_t::state_t::failed)
        {
          _error = import->error();
          fmt::print(stderr, "Failed to convert '{}': {}\n", import->source(), _error);
        }
        else if (open(import->dataset(), {}, import->source()))
        {
          _shown_import = std::move(import);
        }
      }
    }
    else if (_request && _frame_number >= _request->not_before)
    {
      const request_t request = std::move(*_request);
      _request.reset();
      if (ply_import_t::is_ply(request.url))
      {
        _error.clear();
        _import = std::make_unique<ply_import_t>(request.url);
      }
      else if (open(request.url, request.connection, request.url))
      {
        _shown_import.reset();
      }
    }

    if (!_points)
    {
      glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      glBindFramebuffer(GL_FRAMEBUFFER, 0);
      return;
    }

    apply_settings();
    if (_orbit_area)
      orbit_points_in(*std::exchange(_orbit_area, std::nullopt));

    if (_arcball)
    {
      double gizmo_center[3];
      dew_arcball_get_center(_arcball.handle(), gizmo_center);
      if (_axis_gizmo)
        dew_axis_gizmo_data_source_set_center(_axis_gizmo.handle(), gizmo_center);
      if (_origin_anchor)
        dew_origin_anchor_data_source_set_center(_origin_anchor.handle(), gizmo_center);
    }

    _gl->inset_left = covered_left;
    _gl->draw(clear(int(clear::color) | int(clear::depth)), _size.width, _size.height);
    if (_arcball && wanted.show_plane)
    {
      double center[3], up[3], eye[3];
      dew_arcball_get_center(_arcball.handle(), center);
      dew_arcball_get_up_axis(_arcball.handle(), up);
      dew_camera_get_eye(_camera.handle(), eye);
      // As large on the screen at any distance.
      _gl->draw_plane(center, up, std::hypot(eye[0] - center[0], eye[1] - center[1], eye[2] - center[2]) * 0.35);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    {
      double tight_min[3], tight_max[3];
      dew_converter_data_source_get_tight_aabb(_points.handle(), tight_min, tight_max);
      if (const double lowest = lowest_along(_up, tight_min, tight_max); lowest < _ground_z)
      {
        _ground_z = lowest;
        dew_environment_data_source_set_ground_z(_environment.handle(), _ground_z);
      }
    }

    _stats.point_spacing = dew_converter_data_source_get_min_point_spacing(_points.handle());
    _stats.points_rendered = dew_converter_data_source_get_points_rendered(_points.handle());
    if (collect_timings)
    {
      dew_converter_data_source_get_frame_timings(_points.handle(), &_stats.tree_walk, &_stats.reconciliation, &_stats.upload, &_stats.refine, &_stats.frontier, &_stats.draw,
                                                  &_stats.eviction, &_stats.total, &_stats.registry_nodes, &_stats.active_set, &_stats.nodes_drawn, &_stats.transitioning,
                                                  &_stats.evicted, &_stats.reconcile_destroyed, &_stats.walker_nodes, &_stats.walker_total_points, &_stats.walker_trees_pending,
                                                  &_stats.io_in_flight);
    }
  }

  // Let go of everything that holds GL objects while the context is still there to free them in:
  // closing the window takes the context with it.
  void shutdown()
  {
    (void)_context->make_current();
    detach_dataset();
    _origin_anchor.reset();
    _axis_gizmo.reset();
    _fps.reset();
    _arcball.reset();
    _environment.reset();
    _points.reset();
    _gl.reset();
    _picture = {};
    glDeleteFramebuffers(1, &_framebuffer);
    glDeleteTextures(1, &_color);
    glDeleteRenderbuffers(1, &_depth);
    _framebuffer = _color = _depth = 0;
  }

  void key_pressed(vui::key_t key)
  {
    if (!_fps)
      return;
    switch (key)
    {
    case vui::key_t::w:
    case vui::key_t::up:
      dew_fps_move(_fps.handle(), 0.0f, 0.0f, -1.3f);
      break;
    case vui::key_t::s:
    case vui::key_t::down:
      dew_fps_move(_fps.handle(), 0.0f, 0.0f, 1.3f);
      break;
    case vui::key_t::a:
    case vui::key_t::left:
      dew_fps_move(_fps.handle(), -1.3f, 0.0f, 0.0f);
      break;
    case vui::key_t::d:
    case vui::key_t::right:
      dew_fps_move(_fps.handle(), 1.3f, 0.0f, 0.0f);
      break;
    case vui::key_t::q:
      dew_fps_move(_fps.handle(), 0.0f, -1.3f, 0.0f);
      break;
    case vui::key_t::e:
      dew_fps_move(_fps.handle(), 0.0f, 1.3f, 0.0f);
      break;
    default:
      break;
    }
  }

  // The pointer moved with a button held: dx and dy as fractions of the scene's box, y up.
  void dragged(float dx, float dy, held_buttons_t held, vui::modifier_t modifiers)
  {
    const bool control = vui::has(modifiers, vui::modifier_t::control);
    const bool shift = vui::has(modifiers, vui::modifier_t::shift);
    const bool right_only = held.right && !held.left;
    if (right_only && shift)
    {
      if (_arcball)
        dew_arcball_dolly(_arcball.handle(), dy);
    }
    else if (right_only && control)
    {
      if (_arcball)
        dew_arcball_pan_ground(_arcball.handle(), dx, dy);
    }
    else if (held.middle || right_only)
    {
      if (_arcball)
        dew_arcball_pan(_arcball.handle(), dx, dy);
    }
    else if (held.left && control)
    {
      const float roll = (dx + dy) / 2;
      if (_arcball)
        dew_arcball_rotate(_arcball.handle(), 0.0f, 0.0f, roll);
      else if (_fps)
        dew_fps_rotate(_fps.handle(), 0.0f, 0.0f, roll);
    }
    else if (held.left)
    {
      if (_arcball)
        dew_arcball_rotate(_arcball.handle(), dx, dy, 0.0f);
      else if (_fps)
        dew_fps_rotate(_fps.handle(), dx, dy, 0.0f);
    }
  }

  // The wheel, in lines, positive away from the user.
  void scrolled(double lines)
  {
    if (_arcball && lines != 0)
      dew_arcball_zoom(_arcball.handle(), -float(lines) / 30);
  }

private:
  struct request_t
  {
    std::string url;
    std::string connection;
    uint64_t not_before = 0;
  };

  // The picture and its depth buffer at `size` pixels, behind one framebuffer object. The texture
  // keeps its name, so the node that shows it stays the same node. False where GL will not have it.
  bool resize(vui::extent_t size)
  {
    if (!_framebuffer)
    {
      glGenFramebuffers(1, &_framebuffer);
      glGenTextures(1, &_color);
      glGenRenderbuffers(1, &_depth);
    }
    glBindTexture(GL_TEXTURE_2D, _color);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, size.width, size.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindRenderbuffer(GL_RENDERBUFFER, _depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, size.width, size.height);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, _framebuffer);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, _color, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, _depth);
    const bool complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!complete)
    {
      fmt::print(stderr, "No framebuffer of {} x {} for the scene\n", size.width, size.height);
      return false;
    }
    _size = size;
    // What the scene draws is already encoded for the screen, which is how a plain RGBA8 is read.
    _picture = ui::gl_texture(_color, GL_RGBA8);
    set_perspective();
    if (_points)
      dew_converter_data_source_set_viewport(_points.handle(), size.width, size.height);
    return true;
  }

  // The depth range fits datasets from some metres to kilometres across. One that is smaller than that
  // (an object, in metres) or larger (a scene, in millimetres) gets a range of its own size.
  void set_perspective()
  {
    const double across = _points ? diagonal(_aabb) : 0.0;
    const double nearest = across > 0.0 ? std::min(0.1, across / 1000.0) : 0.1;
    dew_camera_set_perspective(_camera.handle(), 45, _size.width, _size.height, nearest, std::max(100000.0, across * 10.0));
  }

  // The depths in front of each pixel of a part of the picture, bottom row first, with only the points drawn and each
  // `point_size` large; infinite where there are none. Leaves the framebuffer for the scene to be drawn over.
  std::vector<double> point_depths(int x, int y, int width, int height, double point_size)
  {
    const float shown_size = std::exchange(_gl->point_world_size, float(point_size));
    const float shown_base = std::exchange(_gl->lod_scale_base, 1.0f);
    _gl->points_only = true;
    _gl->draw(clear(int(clear::color) | int(clear::depth)), _size.width, _size.height);
    _gl->points_only = false;
    _gl->point_world_size = shown_size;
    _gl->lod_scale_base = shown_base;

    std::vector<float> stored(size_t(width) * size_t(height));
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadPixels(x, y, width, height, GL_DEPTH_COMPONENT, GL_FLOAT, stored.data());
    double projection[16];
    dew_camera_get_perspective_matrix(_camera.handle(), projection);
    std::vector<double> depths(stored.size());
    for (size_t i = 0; i < stored.size(); i++)
      depths[i] = stored[i] < 1.0f ? projection[14] / (2.0 * double(stored[i]) - 1.0 + projection[10]) : std::numeric_limits<double>::infinity();
    return depths;
  }

  // Fit a plane to the points that are seen in `area` and make it the one the arcball orbits in, around their middle.
  void orbit_points_in(const area_t &area)
  {
    if (!_arcball || !_applied.render_points)
      return;
    const int left = std::clamp(int(std::floor(area.left * _size.width)), 0, _size.width - 1);
    const int right = std::clamp(int(std::ceil(area.right * _size.width)), left + 1, _size.width);
    const int bottom = std::clamp(int(std::floor((1.0 - area.bottom) * _size.height)), 0, _size.height - 1);
    const int top = std::clamp(int(std::ceil((1.0 - area.top) * _size.height)), bottom + 1, _size.height);
    const int width = right - left, height = top - bottom;

    double view[16], projection[16], eye[3];
    dew_camera_get_view_matrix(_camera.handle(), view);
    dew_camera_get_perspective_matrix(_camera.handle(), projection);
    dew_camera_get_eye(_camera.handle(), eye);
    // The scene's depth range reaches from next to the eye to the horizon, which leaves little precision for the
    // points. They get one that fits the dataset.
    {
      double nearest = 0, farthest = 0;
      for (int n = 0; n < 3; n++)
      {
        const double outside = std::max({_aabb.min[n] - eye[n], eye[n] - _aabb.max[n], 0.0});
        const double across = std::max(std::abs(_aabb.min[n] - eye[n]), std::abs(_aabb.max[n] - eye[n]));
        nearest += outside * outside;
        farthest += across * across;
      }
      const double far_plane = std::sqrt(farthest) + diagonal(_aabb);
      // The distance to the box is not the depth, which is less off to the sides.
      const double near_plane = std::max(std::sqrt(nearest) * 0.25, far_plane * 1e-4);
      double fitted[16];
      memcpy(fitted, projection, sizeof(fitted));
      fitted[10] = -(far_plane + near_plane) / (far_plane - near_plane);
      fitted[14] = -2.0 * far_plane * near_plane / (far_plane - near_plane);
      dew_camera_set_perspective_matrix(_camera.handle(), fitted);
    }

    // Once as single pixels, which are where the points are. Between them what is behind shows through: so once more
    // as discs large enough to close the gaps, and a point that is well behind those is not one that is seen.
    const std::vector<double> depths = point_depths(left, bottom, width, height, 0.0);
    std::vector<double> found;
    std::ranges::copy_if(depths, std::back_inserter(found), [](double depth) { return std::isfinite(depth); });
    std::vector<vec3d_t> points;
    if (!found.empty())
    {
      std::ranges::nth_element(found, found.begin() + std::ptrdiff_t(found.size() / 2));
      constexpr double disc_pixels = 8.0;
      const double disc = disc_pixels * found[found.size() / 2] / (projection[5] * _size.height / 2.0);
      const std::vector<double> surface = point_depths(left, bottom, width, height, disc);
      // Every so many of them is as good as all of a large area.
      const size_t step = std::max<size_t>(found.size() / 200000, 1);
      size_t seen = 0;
      for (int y = 0; y < height; y++)
        for (int x = 0; x < width; x++)
        {
          const size_t i = size_t(y) * size_t(width) + size_t(x);
          if (!std::isfinite(depths[i]) || depths[i] > surface[i] + 2.0 * disc || seen++ % step != 0)
            continue;
          // In the camera's own space, and from there to the dataset's: the view only turns and moves.
          const double at[3] = {((left + x + 0.5) / _size.width * 2.0 - 1.0) * depths[i] / projection[0], ((bottom + y + 0.5) / _size.height * 2.0 - 1.0) * depths[i] / projection[5], -depths[i]};
          points.push_back({eye[0] + view[0] * at[0] + view[1] * at[1] + view[2] * at[2], eye[1] + view[4] * at[0] + view[5] * at[1] + view[6] * at[2],
                            eye[2] + view[8] * at[0] + view[9] * at[1] + view[10] * at[2]});
        }
    }
    dew_camera_set_perspective_matrix(_camera.handle(), projection);

    auto plane = fit_plane(points);
    if (!plane)
    {
      _orbit_error = points.empty() ? "There are no points in that area." : "The points in that area do not make out a plane.";
      return;
    }
    // Up is up where the plane is anything like level, and otherwise the side that it is seen from.
    const vec3d_t to_eye = {eye[0] - plane->center[0], eye[1] - plane->center[1], eye[2] - plane->center[2]};
    const double upwards_along_axis = along(_up, plane->normal.data());
    const double upwards = std::abs(upwards_along_axis) > 0.5 ? upwards_along_axis : plane_fit_detail::dot(plane->normal, to_eye);
    if (upwards < 0.0)
      for (double &n : plane->normal)
        n = -n;
    dew_arcball_set_plane(_arcball.handle(), plane->center.data(), plane->normal.data());
    _orbit_error.clear();
    _fitted = plane;
  }

  // Take the dataset's sources out of the renderer. This has to come BEFORE they are destroyed:
  // destroying one frees the GPU buffers its draw groups name, and a renderer still holding them
  // would hand the consumer dead handles on the next frame.
  void detach_dataset()
  {
    if (!_points)
      return;
    if (_applied.render_points)
      dew_renderer_remove_data_source(_renderer.handle(), dew_converter_data_source_get(_points.handle()));
    dew_renderer_remove_data_source(_renderer.handle(), dew_converter_data_source_get_bbox_data_source(_points.handle()));
    if (_environment)
      dew_renderer_remove_data_source(_renderer.handle(), dew_environment_data_source_get(_environment.handle()));
    if (_axis_gizmo)
      dew_renderer_remove_data_source(_renderer.handle(), dew_axis_gizmo_data_source_get(_axis_gizmo.handle()));
    if (_origin_anchor)
      dew_renderer_remove_data_source(_renderer.handle(), dew_origin_anchor_data_source_get(_origin_anchor.handle()));
  }

  // Show a dataset: the first one, or another in place of the one shown. `name` is what it is called in
  // the controls: its url, or the file it was converted from.
  //
  // Everything downstream of the data source is rebuilt, not just the source: the attribute list,
  // the extent (which the environment grid, the gizmo and the camera framing are derived from) and
  // the arcball centre all belong to the dataset.
  bool open(const std::string &url, std::string connection, const std::string &name)
  {
    // A public S3 bucket takes no credentials; default the connection to anonymous when the user left the
    // field empty. Azure and private buckets need an explicit connection string.
    if (connection.empty() && url.rfind("s3://", 0) == 0)
      connection = "anonymous=true";
    // Open the NEW source before tearing the old one down. The other order leaves a failed switch
    // with nothing registered at all -- an empty scene the user reads as a crash -- and this way a
    // bad URL just shows its error beside the dataset that is still rendering.
    //
    // The wrapper owns the dew_error_t: a failure comes back as the error value itself, so there is
    // no error handle to allocate, pass in, read out and free.
    auto opened = dewpp::converter_data_source_t::create_with_connection(url, connection, _renderer);
    if (!opened)
    {
      _error = opened.error().message();
      fmt::print(stderr, "Failed to open dataset '{}': {} - {}\n", url, int(opened.error().code()), _error);
      return false;
    }
    _error.clear();
    _url = name;
    _connection = std::move(connection);

    detach_dataset();
    // Destroying frees the GPU buffers the old draw groups name, so it has to happen AFTER the
    // renderer has let them go.
    _points = std::move(*opened);
    auto *source = _points.handle();

    const uint32_t attribute_count = dew_converter_data_attribute_count(source);
    _attribute_names.assign(attribute_count, std::string());
    {
      char buffer[256];
      for (uint32_t i = 0; i < attribute_count; i++)
      {
        auto str_size = dew_converter_data_get_attribute_name(source, int(i), buffer, sizeof(buffer));
        _attribute_names[i].assign(buffer, str_size);
      }
    }
    wanted.attribute = pick_default_attribute(_attribute_names);
    if (!_attribute_names.empty())
    {
      auto &attribute = _attribute_names[size_t(wanted.attribute)];
      dew_converter_data_set_rendered_attribute(source, attribute.c_str(), uint32_t(attribute.size()));
    }

    wait_for_aabb(source, _aabb);
    set_perspective();
    // A PLY file can be in any unit, so the size its points are drawn at goes by how large it is.
    if (ply_import_t::is_ply(name))
      wanted.point_world_size = std::clamp(float(diagonal(_aabb) / 2000.0), k_smallest_point, k_largest_point);

    wanted.min_point_spacing = float(diagonal(_aabb) / 2000.0);

    _up = up_of(wanted.up_axis);
    _ground_z = lowest_along(_up, _aabb.min, _aabb.max);
    const size_t up_index = size_t(wanted.up_axis / 2);
    const double grid_size = std::max(_aabb.max[(up_index + 1) % 3] - _aabb.min[(up_index + 1) % 3], _aabb.max[(up_index + 2) % 3] - _aabb.min[(up_index + 2) % 3]) / 10.0;
    if (auto environment = dewpp::environment_data_source_t::create(_renderer, _ground_z, grid_size))
    {
      _environment = std::move(*environment);
      dew_environment_data_source_set_up_axis(_environment.handle(), _up.data());
    }
    else
      fmt::print(stderr, "Could not create the environment data source\n");

    if (_environment)
      dew_renderer_add_data_source(_renderer.handle(), dew_environment_data_source_get(_environment.handle()));
    if (wanted.render_points)
      dew_renderer_add_data_source(_renderer.handle(), dew_converter_data_source_get(source));
    dew_renderer_add_data_source(_renderer.handle(), dew_converter_data_source_get_bbox_data_source(source));
    dew_converter_data_source_set_viewport(source, _size.width, _size.height);
    dew_converter_data_source_set_gpu_memory_budget(source, size_t(wanted.gpu_memory_budget_mb) * 1024 * 1024);
    dew_converter_data_source_set_max_in_flight_io(source, wanted.max_in_flight_io);
    dew_converter_data_source_set_show_bounding_boxes(source, wanted.show_bounding_boxes ? 1 : 0);

    // What the new source has been told, and for the rest what it starts with: the values the
    // knobs start at. A knob that was moved differs from that, and apply_settings() tells the
    // source at the next frame.
    const settings_t initial;
    _applied.render_points = wanted.render_points;
    _applied.attribute = wanted.attribute;
    _applied.gpu_memory_budget_mb = wanted.gpu_memory_budget_mb;
    _applied.max_in_flight_io = wanted.max_in_flight_io;
    _applied.show_bounding_boxes = wanted.show_bounding_boxes;
    _applied.screen_fraction_threshold = initial.screen_fraction_threshold;
    _applied.render_density_px = initial.render_density_px;
    _applied.limit_spacing = initial.limit_spacing;
    _applied.debug_transitions = initial.debug_transitions;
    _applied.up_axis = wanted.up_axis;

    // Frame it: the new dataset is somewhere else entirely, so keeping the old camera would look
    // like a failed load.
    frame_dataset();
    // std::array rather than double[3]: the wrapper takes fixed-size arrays by reference, which is what
    // makes the length part of the type instead of a convention.
    const std::array<double, 3> center = get_aabb_center(_aabb);

    if (auto axis_gizmo = dewpp::axis_gizmo_data_source_t::create(_renderer, center, diagonal(_aabb) * 0.05))
    {
      _axis_gizmo = std::move(*axis_gizmo);
      dew_renderer_add_data_source(_renderer.handle(), dew_axis_gizmo_data_source_get(_axis_gizmo.handle()));
    }
    if (auto origin_anchor = dewpp::origin_anchor_data_source_t::create(_renderer, center, std::min(1.0, diagonal(_aabb) * 0.02)))
    {
      _origin_anchor = std::move(*origin_anchor);
      dew_renderer_add_data_source(_renderer.handle(), dew_origin_anchor_data_source_get(_origin_anchor.handle()));
    }

    ++_generation;
    return true;
  }

  void frame_dataset()
  {
    const size_t up_index = size_t(_applied.up_axis / 2);
    double view_direction[3] = {};
    view_direction[(up_index + 2) % 3] = -1.0;
    dew_camera_look_at_aabb(_camera.handle(), &_aabb, view_direction, _up.data());
    if (_applied.arcball)
      make_arcball(get_aabb_center(_aabb));
  }

  void apply_up_axis(int axis)
  {
    _applied.up_axis = axis;
    _up = up_of(axis);
    _ground_z = lowest_along(_up, _aabb.min, _aabb.max);
    if (_environment)
    {
      dew_environment_data_source_set_up_axis(_environment.handle(), _up.data());
      dew_environment_data_source_set_ground_z(_environment.handle(), _ground_z);
    }
    frame_dataset();
  }

  void make_arcball(const std::array<double, 3> &center)
  {
    _fps.reset();
    _fitted.reset();
    _orbit_error.clear();
    if (auto arcball = dewpp::arcball_t::create(_camera, center))
    {
      _arcball = std::move(*arcball);
      dew_arcball_set_up_axis(_arcball.handle(), _up.data());
    }
  }

  void apply_settings()
  {
    if (wanted == _applied)
      return;
    auto *source = _points.handle();
    if (wanted.up_axis != _applied.up_axis)
      apply_up_axis(wanted.up_axis);
    if (wanted.arcball != _applied.arcball)
    {
      if (wanted.arcball)
      {
        // Orbit a point ahead of where the FPS camera stands, half the dataset's diagonal away.
        double eye[3], fwd[3];
        dew_camera_get_eye(_camera.handle(), eye);
        dew_camera_get_forward(_camera.handle(), fwd);
        const double orbit_dist = diagonal(_aabb) * 0.5;
        make_arcball({eye[0] + fwd[0] * orbit_dist, eye[1] + fwd[1] * orbit_dist, eye[2] + fwd[2] * orbit_dist});
      }
      else
      {
        _arcball.reset();
        if (auto fps = dewpp::fps_t::create(_camera))
          _fps = std::move(*fps);
      }
    }
    if (wanted.render_points != _applied.render_points)
    {
      if (wanted.render_points)
        dew_renderer_add_data_source(_renderer.handle(), dew_converter_data_source_get(source));
      else
        dew_renderer_remove_data_source(_renderer.handle(), dew_converter_data_source_get(source));
    }
    if (wanted.attribute != _applied.attribute && wanted.attribute >= 0 && size_t(wanted.attribute) < _attribute_names.size())
    {
      auto &name = _attribute_names[size_t(wanted.attribute)];
      dew_converter_data_set_rendered_attribute(source, name.c_str(), uint32_t(name.size()));
    }
    if (wanted.screen_fraction_threshold != _applied.screen_fraction_threshold)
      dew_converter_data_source_set_pixel_error_threshold(source, double(wanted.screen_fraction_threshold));
    if (wanted.render_density_px != _applied.render_density_px)
      dew_converter_data_source_set_render_density_px(source, double(wanted.render_density_px));
    if (wanted.limit_spacing != _applied.limit_spacing || wanted.min_point_spacing != _applied.min_point_spacing)
      dew_converter_data_source_set_min_point_spacing(source, wanted.limit_spacing ? double(wanted.min_point_spacing) : 0.0);
    if (wanted.gpu_memory_budget_mb != _applied.gpu_memory_budget_mb)
      dew_converter_data_source_set_gpu_memory_budget(source, size_t(wanted.gpu_memory_budget_mb) * 1024 * 1024);
    if (wanted.max_in_flight_io != _applied.max_in_flight_io)
      dew_converter_data_source_set_max_in_flight_io(source, wanted.max_in_flight_io);
    if (wanted.show_bounding_boxes != _applied.show_bounding_boxes)
      dew_converter_data_source_set_show_bounding_boxes(source, wanted.show_bounding_boxes ? 1 : 0);
    if (wanted.debug_transitions != _applied.debug_transitions)
      dew_converter_data_source_set_debug_transitions(source, wanted.debug_transitions ? 1 : 0);
    _gl->point_world_size = wanted.point_world_size;
    _gl->lod_scale_base = wanted.lod_scale_base;
    _applied = wanted;
  }

  // Declared, and so destroyed, in this order: the data sources go before the gl_renderer whose
  // callbacks free their buffers, and that before the renderer.
  vui::gl_context_t *_context;
  // dewpp is the generated C++ wrapper (bindings/cpp): the same C API with RAII handles, so there is
  // no create/destroy pairing to get wrong and no hand-rolled unique_ptr deleter.
  dewpp::renderer_t _renderer;
  dewpp::camera_t _camera;
  std::optional<gl_renderer> _gl;
  // The file that is being converted, and the one that was and is shown: its dataset goes with it, so it
  // is let go after the source that reads it.
  std::unique_ptr<ply_import_t> _import;
  std::unique_ptr<ply_import_t> _shown_import;
  dewpp::converter_data_source_t _points;
  dewpp::environment_data_source_t _environment;
  dewpp::arcball_t _arcball;
  dewpp::fps_t _fps;
  dewpp::axis_gizmo_data_source_t _axis_gizmo;
  dewpp::origin_anchor_data_source_t _origin_anchor;

  settings_t _applied;
  stats_t _stats;
  std::optional<request_t> _request;
  std::optional<area_t> _orbit_area;
  std::optional<fitted_plane_t> _fitted;
  std::string _orbit_error;
  std::string _url;
  std::string _connection;
  std::string _error;
  std::vector<std::string> _attribute_names;
  dew_aabb_t _aabb{};
  double _ground_z = 0;
  std::array<double, 3> _up = {0.0, 0.0, 1.0};
  // The picture: a colour texture and a depth buffer of _size pixels behind a framebuffer object.
  GLuint _framebuffer = 0;
  GLuint _color = 0;
  GLuint _depth = 0;
  vui::extent_t _size;
  ui::native_texture_t _picture;
  uint64_t _frame_number = 0;
  uint64_t _counted_frame = 0;
  std::chrono::steady_clock::time_point _counted_from = std::chrono::steady_clock::now();
  unsigned _generation = 0;
};

// ---- the controls

constexpr ui::color_t k_clear{0, 0, 0, 0};
constexpr ui::color_t k_failed{1.0f, 0.4f, 0.4f, 1.0f};

// `text` broken into lines of at most `columns` characters, at spaces where there are any and
// through a word that is longer than a line, as a URL is: a label draws each line of its text as
// a line and wraps nothing itself.
std::string wrapped(std::string_view text, size_t columns)
{
  columns = std::max<size_t>(columns, 8);
  std::string out;
  size_t line = 0;
  for (size_t at = 0; at < text.size();)
  {
    size_t end = text.find_first_of(" \n", at);
    if (end == std::string_view::npos)
      end = text.size();
    // A word too long for any line starts a line of its own and fills it; what is left of it
    // comes round again as the next word.
    const bool cut = end - at > columns;
    if (cut)
      end = at + columns;
    const size_t word = end - at;
    if (line > 0 && line + 1 + word > columns)
    {
      out += '\n';
      line = 0;
    }
    else if (line > 0)
    {
      out += ' ';
      ++line;
    }
    out.append(text.substr(at, word));
    line += word;
    if (cut)
    {
      at = end;
      continue;
    }
    if (end < text.size() && text[end] == '\n')
    {
      out += '\n';
      line = 0;
    }
    at = end + 1;
  }
  return out;
}

// ---- the controls' rows. The drawer they are in can be dragged narrow, and neither a row_t nor
// a label breaks what is too long for it, so each kind of row here is told how much room there is.

constexpr int k_gap = 8;

// A node and about how wide it is drawn.
struct sized_t
{
  int width = 0;
  ui::node_t node;
};

// About how wide a label draws `text`: the toolkit measures text when it lays it out, and a row
// has to be broken before that. All a font tells without shaping is the advance of its "0", so
// this is in those, a letter weighed by how wide its kind is drawn. Rather too wide than too
// narrow, so that no row is cut.
int label_width(std::string_view text)
{
  static const float zero = []
  {
    const auto font = ui::font_t::system_default();
    return font ? font->metrics(ui::theme().text_size).advance : 7.5f;
  }();
  float width = 0;
  for (const char c : text)
  {
    if (c != 0 && std::strchr("il.,:;'|!j ", c))
      width += 0.48f;
    else if (c != 0 && std::strchr("frt()-", c))
      width += 0.64f;
    else if (std::isupper(static_cast<unsigned char>(c)) || c == 'm' || c == 'w')
      width += 1.32f;
    else
      width += 1.03f;
  }
  return int(std::ceil(width * zero));
}

// A button and its width: its label's, its padding, and no narrower than a button is.
sized_t button(const ui::button_t &button, ui::button_t::props_t props)
{
  const int width = std::max(72, 30 + label_width(props.label));
  return {width, ui::mount(button, std::move(props))};
}

// `items` in as many rows as it takes for none to be wider than `room`.
ui::node_t flow(std::vector<sized_t> items, int room)
{
  std::vector<ui::node_t> rows;
  std::vector<ui::node_t> row;
  int used = 0;
  for (auto &item : items)
  {
    if (!row.empty() && used + k_gap + item.width > room)
    {
      rows.push_back(ui::row_t{.gap = k_gap, .children = std::move(row)});
      row = {};
      used = 0;
    }
    used += (row.empty() ? 0 : k_gap) + item.width;
    row.push_back(std::move(item.node));
  }
  if (!row.empty())
    rows.push_back(ui::row_t{.gap = k_gap, .children = std::move(row)});
  return ui::column_t{.gap = k_gap, .children = std::move(rows)};
}

// A name and, under it, a control that takes the whole width: a text field, or a slider with its
// value in figures after the name.
ui::node_t under(std::string name, ui::node_t control, std::string value = {});

// A short name and, beside it, the control it names; under it where the two do not fit in `room`.
ui::node_t line(std::string name, sized_t control, int room)
{
  constexpr int name_width = 76;
  if (name_width + k_gap + control.width > room)
    return under(std::move(name), std::move(control.node));
  return ui::row_t{.gap = k_gap,
                   .align = ui::align_t::center,
                   .children = {ui::box_t{.size = {name_width, 0}, .color = k_clear, .align_x = ui::align_t::start, .children = {ui::label({.text = std::move(name), .muted = true})}},
                                std::move(control.node)}};
}

ui::node_t under(std::string name, ui::node_t control, std::string value)
{
  std::vector<ui::node_t> heading;
  heading.push_back(ui::label({.text = std::move(name), .muted = true}));
  if (!value.empty())
    heading.push_back(ui::label({.text = std::move(value), .monospace = true}));
  return ui::column_t{.gap = 3, .children = {ui::row_t{.gap = k_gap, .align = ui::align_t::center, .children = std::move(heading)}, std::move(control)}};
}

// The controls: what is in the drawer. The values it shows are the viewer's; what is its own is
// what the open form holds and whether it is shown, which it keeps while the drawer is shut and
// it is out of the view.
class panel_t
{
public:
  panel_t(viewer_t &viewer, bool &quit, std::string url, std::string connection)
    : _viewer(&viewer)
    , _quit(&quit)
    , _url_text(std::move(url))
    , _connection_text(std::move(connection))
  {
  }

  struct props_t
  {
    // How wide the drawer is, in layout units: what its rows are fitted to.
    int width = 0;
    friend bool operator==(const props_t &, const props_t &) = default;
  };
  props_t props;

  // A field that is typed in, or a list that is open, has the keyboard to itself.
  [[nodiscard]] bool typing() const
  {
    return _url_edit.field().focused() || _connection_edit.field().focused() || _attribute.open() || _up_axis.open();
  }
  // A slider that has the focus moves with the arrow keys.
  [[nodiscard]] bool sliding() const
  {
    return _threshold.focused() || _density.focused() || _spacing.focused() || _budget.focused() || _in_flight.focused() || _point_size.focused() || _lod_base.focused();
  }

  [[nodiscard]] ui::node_t view() const
  {
    const settings_t &now = _viewer->wanted;
    const bool loaded = _viewer->loaded();
    const std::string *opening = _viewer->opening();
    // How wide a row may be, and about how many characters of a label that is.
    const int room = std::max(props.width - 2 * k_padding, 100);
    const size_t wrap = size_t(room) * 2 / 13;

    std::vector<ui::node_t> rows;
    rows.push_back(ui::label({.text = "Dataset", .size = 17}));
    {
      // Switch between the public demos, or open any other URL, without restarting.
      std::vector<sized_t> buttons;
      for (size_t i = 0; i < k_public_datasets.size(); ++i)
      {
        const bool active = loaded && _viewer->url() == k_public_datasets[i].url;
        buttons.push_back(button(_presets[i], {.label = k_public_datasets[i].label, .enabled = !active && !opening}));
      }
      if (loaded)
        buttons.push_back(button(_open_other, {.label = "Open other...", .enabled = !_form}));
      rows.push_back(flow(std::move(buttons), room));
    }
    if (loaded)
      rows.push_back(ui::label({.text = wrapped(_viewer->url(), wrap), .muted = true}));

    // The open form: all there is until a dataset is loaded, and reachable again from
    // "Open other..." so a URL that is not one of the presets does not mean restarting.
    if (_form || !loaded)
    {
      rows.push_back(ui::label({.text = wrapped("A local .dew or .ply file, or a cloud object store:", wrap) + "\n  s3://bucket/prefix\n  az://container/prefix", .muted = true}));
      // As many columns as the fixed-width font fits in the room, less the field's own edges.
      const float cell = ui::monospace_font().cell_metrics(ui::theme().mono_size).width;
      const int columns = std::max(12, int(float(room - 28) / std::max(cell, 1.0f)));
      rows.push_back(under("URL", ui::mount(_url_edit, {.text = _url_text, .columns = columns})));
      rows.push_back(under("Connection", ui::mount(_connection_edit, {.text = _connection_text, .placeholder = k_default_connection, .columns = columns})));
      rows.push_back(ui::label({.text = wrapped("Cloud only. Public bucket: anonymous=true.\nAzure: account=...;account_key=... or account=...;sas=...", wrap), .muted = true}));
      std::vector<sized_t> buttons;
      buttons.push_back(button(_browse, {.label = "Browse local file..."}));
      buttons.push_back(button(_open, {.label = "Open", .primary = true, .enabled = !opening}));
      buttons.push_back(button(_cancel, {.label = loaded ? "Cancel" : "Quit"}));
      rows.push_back(flow(std::move(buttons), room));
    }
    if (const auto converting = _viewer->converting())
      rows.push_back(ui::label({.text = wrapped(fmt::format("Converting {} ... {} s", *opening, *converting), wrap), .muted = true}));
    else if (opening)
      rows.push_back(ui::label({.text = wrapped("Opening " + *opening + " ...", wrap), .muted = true}));
    else if (!_viewer->error().empty())
      rows.push_back(ui::label({.text = "Failed to open:\n" + wrapped(_viewer->error(), wrap), .color = k_failed}));

    if (loaded)
    {
      rows.push_back(ui::label({.text = "View", .size = 17}));
      {
        sized_t arcball = button(_arcball, {.label = "Orbit", .primary = now.arcball});
        sized_t fps = button(_fps, {.label = "FPS", .primary = !now.arcball});
        const int width = arcball.width + k_gap + fps.width;
        rows.push_back(line("Camera", {width, ui::row_t{.gap = k_gap, .children = {std::move(arcball.node), std::move(fps.node)}}}, room));
      }
      rows.push_back(line("Up axis", {label_width("+X") + 48, ui::mount(_up_axis, {.options = k_up_axes, .selected = now.up_axis})}, room));
      if (now.arcball)
      {
        rows.push_back(ui::mount(_show_plane, {.label = "Camera plane", .checked = now.show_plane}));
        if (now.show_plane)
        {
          std::vector<sized_t> buttons;
          buttons.push_back(button(_pick_area, {.label = _viewer->picking ? "Cancel" : "Select area", .primary = !_viewer->picking, .enabled = now.render_points}));
          buttons.push_back(button(_level, {.label = "Level"}));
          buttons.push_back(button(_flip, {.label = "Flip"}));
          rows.push_back(flow(std::move(buttons), room));
          if (_viewer->picking)
            rows.push_back(ui::label({.text = wrapped("Drag a rectangle over the points to orbit in their average plane.", wrap), .muted = true}));
          else if (!_viewer->orbit_error().empty())
            rows.push_back(ui::label({.text = wrapped(_viewer->orbit_error(), wrap), .color = k_failed}));
          std::string about = fmt::format("Tilt: {:.2f} degrees", _viewer->orbit_tilt());
          if (const auto &fitted = _viewer->fitted())
            about += fmt::format("\nPoints: {}, {:.3g} off it (RMS)", fitted->used, fitted->spread);
          rows.push_back(ui::label({.text = std::move(about), .muted = true}));
        }
      }
      rows.push_back(ui::mount(_render_points, {.label = "Render points", .checked = now.render_points}));
      if (!_viewer->attributes().empty())
      {
        // A combobox is as wide as its widest option, and the mark that it opens.
        int widest = 0;
        for (const std::string &attribute : _viewer->attributes())
          widest = std::max(widest, label_width(attribute));
        rows.push_back(line("Attribute", {widest + 48, ui::mount(_attribute, {.options = _viewer->attributes(), .selected = now.attribute})}, room));
      }
      rows.push_back(under("Screen fraction threshold", ui::mount(_threshold, {.value = now.screen_fraction_threshold, .min = 0.01f, .max = 1.0f, .logarithmic = true, .width = room}),
                           fmt::format("{:.2f}", now.screen_fraction_threshold)));
      rows.push_back(under("Render density (px)", ui::mount(_density, {.value = now.render_density_px, .min = 0.5f, .max = 6.0f, .width = room}), fmt::format("{:.1f}", now.render_density_px)));
      rows.push_back(ui::mount(_limit_spacing, {.label = "Limit point spacing", .checked = now.limit_spacing}));
      if (now.limit_spacing)
      {
        const float across = std::max(float(_viewer->across()), 1e-6f);
        rows.push_back(under("Least spacing", ui::mount(_spacing, {.value = now.min_point_spacing, .min = across / 50000.0f, .max = across / 50.0f, .logarithmic = true, .width = room}),
                             fmt::format("{:.4g}", _viewer->stats().point_spacing)));
      }
      rows.push_back(under("GPU memory budget (MB)", ui::mount(_budget, {.value = float(now.gpu_memory_budget_mb), .min = 64.0f, .max = 4096.0f, .width = room}),
                           fmt::format("{}", now.gpu_memory_budget_mb)));
      rows.push_back(
        under("Max in-flight IO", ui::mount(_in_flight, {.value = float(now.max_in_flight_io), .min = 8.0f, .max = 512.0f, .width = room}), fmt::format("{}", now.max_in_flight_io)));
      rows.push_back(ui::mount(_bounding_boxes, {.label = "Show bounding boxes", .checked = now.show_bounding_boxes}));
      rows.push_back(ui::mount(_debug_transitions, {.label = "Debug transitions", .checked = now.debug_transitions}));
      rows.push_back(under("Point world size", ui::mount(_point_size, {.value = now.point_world_size, .min = k_smallest_point, .max = k_largest_point, .logarithmic = true, .width = room}),
                           fmt::format("{:.4f}", now.point_world_size)));
      rows.push_back(under("LOD scale base", ui::mount(_lod_base, {.value = now.lod_scale_base, .min = 1.0f, .max = 5.0f, .width = room}), fmt::format("{:.1f}", now.lod_scale_base)));

      const stats_t &stats = _viewer->stats();
      if (stats.points_rendered >= 1000000)
        rows.push_back(ui::label(fmt::format("Points rendered: {:.2f} M", double(stats.points_rendered) / 1000000.0)));
      else if (stats.points_rendered >= 1000)
        rows.push_back(ui::label(fmt::format("Points rendered: {:.1f} K", double(stats.points_rendered) / 1000.0)));
      else
        rows.push_back(ui::label(fmt::format("Points rendered: {}", stats.points_rendered)));

      rows.push_back(ui::mount(_timings, {.label = "Frame timings", .checked = _show_timings}));
      if (_show_timings)
      {
        std::string text = fmt::format("Frames:         {} a second\n"
                                       "Total:          {:.2f} ms\n"
                                       "Tree Walk:      {:.2f} ms\n"
                                       "Reconciliation: {:.2f} ms\n"
                                       "GPU Upload:     {:.2f} ms\n"
                                       "Refine:         {:.2f} ms\n"
                                       "Frontier I/O:   {:.2f} ms\n"
                                       "Draw Emission:  {:.2f} ms\n"
                                       "Eviction:       {:.2f} ms\n"
                                       "\n"
                                       "Walker Nodes:    {}\n"
                                       "Walker Points:   {:.2f} M\n"
                                       "Trees Pending:   {}\n"
                                       "Registry Nodes:  {}\n"
                                       "Active Set:      {}\n"
                                       "Nodes Drawn:     {}\n"
                                       "IO In-Flight:    {}",
                                       stats.frames_per_second, stats.total, stats.tree_walk, stats.reconciliation, stats.upload, stats.refine, stats.frontier, stats.draw, stats.eviction,
                                       stats.walker_nodes, double(stats.walker_total_points) / 1000000.0, stats.walker_trees_pending, stats.registry_nodes, stats.active_set,
                                       stats.nodes_drawn, stats.io_in_flight);
        if (now.debug_transitions)
        {
          text += fmt::format("\n\n"
                              "Transitioning:   {}\n"
                              "Evicted:         {}\n"
                              "Reconcile Dest:  {}",
                              stats.transitioning, stats.evicted, stats.reconcile_destroyed);
        }
        rows.push_back(ui::label({.text = std::move(text), .monospace = true}));
      }
    }

    // The drawer puts its background behind this, and scrolls it when the window is too short.
    return ui::box_t{.color = k_clear, .padding = k_padding, .align_x = ui::align_t::start, .align_y = ui::align_t::start, .children = {ui::column_t{.gap = 10, .children = std::move(rows)}}};
  }

  ui::behaviour_t behave(ui::scope_t &scope)
  {
    auto preset_sources = _presets | std::views::transform([](ui::button_t &button) -> ui::pressable_t & { return button.press; });
    auto preset_presses = ui::subscribe<ui::press_event_t>(preset_sources);
    auto presses = ui::subscribe<ui::press_event_t>(_open_other.press, _browse.press, _open.press, _cancel.press, _arcball.press, _fps.press, _pick_area.press, _level.press, _flip.press);
    auto toggles = ui::subscribe<ui::toggle_event_t>(_show_plane.changed, _render_points.changed, _limit_spacing.changed, _bounding_boxes.changed, _debug_transitions.changed, _timings.changed);
    auto selections = ui::subscribe<ui::select_event_t>(_attribute.changed, _up_axis.changed);
    auto slides = ui::subscribe<slide_event_t>(_threshold.changed, _density.changed, _spacing.changed, _budget.changed, _in_flight.changed, _point_size.changed, _lod_base.changed);
    auto edits = ui::subscribe<ui::line_edit_event_t>(_url_edit.changed, _connection_edit.changed);
    auto submits = ui::subscribe<ui::line_edit_event_t>(_url_edit.submitted, _connection_edit.submitted);
    // The scene changes without the controls being told: points stream in, a dataset arrives.
    // Waking up is what rebuilds the view, so a tick is all it takes to follow.
    auto ticks = ui::every(scope, 200ms);
    auto events = ui::merge(scope, preset_presses, presses, toggles, selections, slides, edits, submits, ticks);

    settings_t &wanted = _viewer->wanted;
    while (auto event = co_await events)
    {
      switch (event->index())
      {
      case 0:
      {
        const auto *source = std::get<0>(*event).source;
        for (size_t i = 0; i < k_public_datasets.size(); ++i)
        {
          if (source == &_presets[i].press)
            _viewer->request_open(k_public_datasets[i].url, k_default_connection);
        }
        break;
      }
      case 1:
      {
        const auto *source = std::get<1>(*event).source;
        if (source == &_open_other.press)
        {
          _viewer->clear_error();
          _form = true;
        }
        else if (source == &_browse.press)
          scope.spawn(browse(scope));
        else if (source == &_open.press)
          _viewer->request_open(_url_text, _connection_text);
        else if (source == &_cancel.press)
        {
          // "Cancel" over a dataset that is shown, "Quit" when there is none.
          if (_viewer->loaded())
          {
            _viewer->clear_error();
            _form = false;
          }
          else
            *_quit = true;
        }
        else if (source == &_pick_area.press)
          _viewer->picking = !_viewer->picking;
        else if (source == &_level.press)
          _viewer->orbit_level();
        else if (source == &_flip.press)
          _viewer->flip_plane();
        else
        {
          wanted.arcball = source == &_arcball.press;
          _viewer->picking = false;
        }
        break;
      }
      case 2:
      {
        const auto &toggle = std::get<2>(*event);
        if (toggle.source == &_show_plane)
        {
          wanted.show_plane = toggle.checked;
          _viewer->picking = false;
        }
        else if (toggle.source == &_render_points)
          wanted.render_points = toggle.checked;
        else if (toggle.source == &_limit_spacing)
          wanted.limit_spacing = toggle.checked;
        else if (toggle.source == &_bounding_boxes)
          wanted.show_bounding_boxes = toggle.checked;
        else if (toggle.source == &_debug_transitions)
          wanted.debug_transitions = toggle.checked;
        else
          _viewer->collect_timings = _show_timings = toggle.checked;
        break;
      }
      case 3:
      {
        const auto &selection = std::get<3>(*event);
        if (selection.source == &_up_axis)
          wanted.up_axis = int(selection.index);
        else
          wanted.attribute = int(selection.index);
        break;
      }
      case 4:
      {
        const auto &slide = std::get<4>(*event);
        if (slide.source == &_threshold)
          wanted.screen_fraction_threshold = slide.value;
        else if (slide.source == &_density)
          wanted.render_density_px = slide.value;
        else if (slide.source == &_spacing)
          wanted.min_point_spacing = slide.value;
        else if (slide.source == &_budget)
          wanted.gpu_memory_budget_mb = int(std::lround(slide.value));
        else if (slide.source == &_in_flight)
          wanted.max_in_flight_io = int(std::lround(slide.value));
        else if (slide.source == &_point_size)
          wanted.point_world_size = slide.value;
        else
          wanted.lod_scale_base = slide.value;
        break;
      }
      case 5:
      {
        const auto &edit = std::get<5>(*event);
        (edit.source == &_url_edit ? _url_text : _connection_text) = edit.text;
        break;
      }
      case 6:
        _viewer->request_open(_url_text, _connection_text);
        break;
      default:
        break;
      }

      // A dataset arrived: the form has done its work, and holds what was opened.
      if (_viewer->generation() != _generation)
      {
        _generation = _viewer->generation();
        _form = false;
        _url_text = _viewer->url();
        _connection_text = _viewer->connection();
      }
    }
  }

private:
  // The system's file dialog, in a behaviour of its own so the controls keep answering while it
  // is open. A local file carries no credentials, so the connection is cleared.
  ui::behaviour_t browse(ui::scope_t &scope)
  {
    auto paths = co_await ui::file_dialog(scope.window(), {.mode = vui::file_dialog_mode_t::open, .title = "Open a point cloud", .filters = {{"Point clouds", {"*.dew", "*.ply"}}, {"Dewfall files", {"*.dew"}}, {"PLY files", {"*.ply"}}}});
    if (paths && !paths->empty())
    {
      _url_text = paths->front();
      _connection_text.clear();
    }
  }

  static constexpr int k_padding = 16;

  viewer_t *_viewer;
  bool *_quit;

  std::string _url_text;
  std::string _connection_text;
  // "Open other..." asked for the form; it also shows while nothing is loaded.
  bool _form = false;
  bool _show_timings = false;
  unsigned _generation = 0;

  std::array<ui::button_t, k_public_datasets.size()> _presets;
  ui::button_t _open_other, _browse, _open, _cancel, _arcball, _fps, _pick_area, _level, _flip;
  ui::line_edit_t _url_edit, _connection_edit;
  ui::checkbox_t _show_plane, _render_points, _limit_spacing, _bounding_boxes, _debug_transitions, _timings;
  ui::combobox_t _attribute, _up_axis;
  slider_t _threshold, _density, _spacing, _budget, _in_flight, _point_size, _lod_base;
};

// ---- the window

constexpr ui::color_t k_backdrop{0.1f, 0.1f, 0.1f, 1.0f};
constexpr ui::color_t k_picked{1.0f, 0.72f, 0.25f, 0.15f};
constexpr ui::color_t k_picked_edge{1.0f, 0.72f, 0.25f, 1.0f};
// The scene's picture is drawn through a framebuffer object and so holds its bottom row first:
// all of it, turned over.
constexpr ui::texture_region_t k_upright{0, 1, 1, -1};

// The window's root: the scene in all of it and, over its left edge, the drawer the controls are
// in. Whether the drawer is open and how wide it is are kept here; the drawer asks for another
// of either, when its button is pressed or its edge is dragged.
class layout_t
{
public:
  layout_t(viewer_t &viewer, bool &quit, std::string url, std::string connection)
    : _viewer(&viewer)
    , _quit(&quit)
    , _panel(viewer, quit, std::move(url), std::move(connection))
  {
  }

  [[nodiscard]] ui::node_t view() const
  {
    const auto room = _scene.laid_out();
    // The drawer leaves some of the scene to take hold of, however far its edge is dragged.
    const int widest = std::max(k_drawer_narrowest, int(room.width) - k_scene_narrowest);
    const int width = std::clamp(_drawer_width, k_drawer_narrowest, widest);
    ui::node_t picked = ui::at_t{};
    if (_pick_from)
    {
      const auto [left, right] = std::minmax(_pick_from->x, _pick_to.x);
      const auto [top, bottom] = std::minmax(_pick_from->y, _pick_to.y);
      picked = ui::at_t{.x = float(left), .y = float(top), .children = {ui::box_t{.size = {int(right - left), int(bottom - top)}, .color = k_picked, .border_width = 1.5f, .border_color = k_picked_edge}}};
    }
    return ui::column_t{.align = ui::align_t::stretch,
                        .children = {
                          // Clipping and with a size of its own, however small, so the box is as
                          // large as the window makes it and never as large as the picture in it:
                          // the picture follows the box, and the box can shrink again. The drawer
                          // is drawn over the picture, from the same top left.
                          ui::box_t{.size = {1, 1},
                                    .color = k_backdrop,
                                    .events = _scene,
                                    .cursor = _viewer->picking ? std::optional(vui::cursor_t::crosshair) : std::nullopt,
                                    .grow = 1,
                                    .align_x = ui::align_t::start,
                                    .align_y = ui::align_t::start,
                                    .clip = true,
                                    .children = {ui::texture_t{.size = {room.width, room.height}, .texture = _viewer->picture(), .source = k_upright},
                                                 std::move(picked),
                                                 ui::mount(_drawer, {.content = ui::mount(_panel, {.width = width}),
                                                                     .open = _drawer_open,
                                                                     .width = width,
                                                                     .height = room.height,
                                                                     .min_width = k_drawer_narrowest,
                                                                     .max_width = widest})}},
                        }};
  }

  ui::behaviour_t behave(ui::scope_t &scope)
  {
    // presented() draws the scene from outside any behaviour, and asks through the scope for the
    // frame that shows what it drew. The root's scope is there for as long as frames are drawn.
    _scope = &scope;
    scope.spawn(follow_input(scope));
    auto wheels = ui::subscribe<ui::wheel_event_t>(_scene);
    auto drawer = ui::subscribe<ui::drawer_event_t>(_drawer.changed);
    auto events = ui::merge(scope, wheels, drawer);
    while (auto event = co_await events)
    {
      if (event->index() == 0)
      {
        _viewer->scrolled(std::get<0>(*event).dy);
        continue;
      }
      const auto &asked = std::get<1>(*event);
      _drawer_open = asked.open;
      _drawer_width = asked.width;
    }
  }

  // The toolkit has presented a frame: draw the scene's next picture, at the size its box has in
  // pixels, and ask for the frame that shows it. So the scene is drawn once for every frame of the
  // window, at the window's pace, and not at all while the window is not being drawn.
  void presented()
  {
    if (!_scope)
      return;
    _typed = _panel.typing();
    // The whole box, laid_out(), not bounds(), which is only the part a clip leaves of it.
    const auto room = _scene.laid_out();
    const float pixels = _scope->scale();
    // The drawer's edge, while it slides too: the axis gizmo keeps clear of it.
    _viewer->covered_left = int(std::lround(_drawer.edge() * pixels));
    _viewer->frame({int(std::lround(float(room.width) * pixels)), int(std::lround(float(room.height) * pixels))});
    _scope->invalidate();
  }

private:
  static constexpr int k_drawer_narrowest = 260;
  // What the drawer at its widest leaves of the scene: its button, and some scene to take hold of.
  static constexpr int k_scene_narrowest = 160;

  // The pointer and the keys, from the window's own events rather than the toolkit's. The pointer,
  // because the toolkit's drag is the left button's alone and the camera pans with the other two.
  // The keys, because the toolkit gives them to whatever was clicked last, and here they are the
  // camera's wherever the focus is, unless the controls are using them.
  ui::behaviour_t follow_input(ui::scope_t &scope)
  {
    // One subscription for all of it, so the events come in the order they happened.
    auto events = scope.window().subscribe<vui::pointer_button_event_t, vui::pointer_move_event_t, vui::key_event_t>();
    held_buttons_t held;
    vui::point_t last;
    bool escape_down = false;
    while (auto event = co_await events)
    {
      if (const auto *button = std::get_if<vui::pointer_button_event_t>(&*event))
      {
        // A press counts where the scene is what the pointer is over, which it is not over the
        // drawer. A release counts wherever it happens.
        const bool down = button->pressed && _scene.hovered();
        last = scope.to_logical(button->position);
        if (button->button == vui::button_t::left && (_pick_from || (down && _viewer->picking)))
        {
          pick(last, button->pressed);
          continue;
        }
        if (button->button == vui::button_t::left)
          held.left = down;
        else if (button->button == vui::button_t::middle)
          held.middle = down;
        else if (button->button == vui::button_t::right)
          held.right = down;
        // The toolkit moves the focus to a pressable on a left press. The other two buttons ask
        // for it, so that a field in the drawer stops taking the keys.
        if (down && button->button != vui::button_t::left)
          ui::request_focus(scope, _scene);
      }
      else if (const auto *move = std::get_if<vui::pointer_move_event_t>(&*event))
      {
        const vui::point_t at = scope.to_logical(move->position);
        const auto room = _scene.laid_out();
        if (_pick_from)
          _pick_to = in_scene(at);
        // As fractions of the scene's box, so a drag across all of it is 1 at any size and scale.
        if ((held.left || held.middle || held.right) && room.width > 0 && room.height > 0)
          _viewer->dragged(float((at.x - last.x) / double(room.width)), -float((at.y - last.y) / double(room.height)), held, move->modifiers);
        last = at;
      }
      else
      {
        const auto &key = std::get<vui::key_event_t>(*event);
        if (!key.pressed)
        {
          // Escape ends it when it is let go of, if its press was not the controls'. Whether a
          // list is open then tells nothing: the press is what closed it.
          if (key.key == vui::key_t::escape && std::exchange(escape_down, false))
            *_quit = true;
          continue;
        }
        // The toolkit sees a key first. As of the last frame as well as now, then, so that the
        // Escape that closed a list is still the list's.
        if (_typed || _panel.typing())
          continue;
        const bool arrow = key.key == vui::key_t::up || key.key == vui::key_t::down || key.key == vui::key_t::left || key.key == vui::key_t::right;
        if (arrow && _panel.sliding())
          continue;
        if (key.key == vui::key_t::escape && _viewer->picking)
        {
          _viewer->picking = false;
          _pick_from.reset();
          continue;
        }
        if (key.key == vui::key_t::escape)
          escape_down = true;
        _viewer->key_pressed(key.key);
      }
    }
  }

  // A place in the window as one in the scene's box, at its edge when it is outside of it.
  [[nodiscard]] vui::point_t in_scene(vui::point_t at) const
  {
    const auto room = _scene.laid_out();
    at.x = std::clamp(at.x - room.x, decltype(at.x)(0), decltype(at.x)(room.width));
    at.y = std::clamp(at.y - room.y, decltype(at.y)(0), decltype(at.y)(room.height));
    return at;
  }

  // The left button went down or up at `at` while an area is being picked.
  void pick(vui::point_t at, bool pressed)
  {
    _pick_to = in_scene(at);
    if (pressed)
    {
      _pick_from = _pick_to;
      return;
    }
    const vui::point_t from = *std::exchange(_pick_from, std::nullopt);
    const auto room = _scene.laid_out();
    // A click is not an area: it goes on waiting for one. Nor is it one any more when it was called off.
    if (!_viewer->picking || std::abs(_pick_to.x - from.x) < 4 || std::abs(_pick_to.y - from.y) < 4)
      return;
    _viewer->picking = false;
    _viewer->orbit_area({.left = double(std::min(from.x, _pick_to.x)) / room.width,
                         .top = double(std::min(from.y, _pick_to.y)) / room.height,
                         .right = double(std::max(from.x, _pick_to.x)) / room.width,
                         .bottom = double(std::max(from.y, _pick_to.y)) / room.height});
  }

  viewer_t *_viewer;
  bool *_quit;
  ui::scope_t *_scope = nullptr;
  panel_t _panel;
  ui::drawer_t _drawer;
  ui::pressable_t _scene{ui::focusable};
  // The drawer as it was last asked to be.
  bool _drawer_open = true;
  int _drawer_width = 340;
  // The area being picked, in the scene's box: from where the button went down to where the pointer is.
  std::optional<vui::point_t> _pick_from;
  vui::point_t _pick_to;
  // The controls had the keyboard when the last frame was drawn.
  bool _typed = false;
};

vio::task_t<void> quit_on_close(vui::window_t &window, bool &quit)
{
  auto requests = window.subscribe<vui::close_request_t>();
  if (co_await requests)
    quit = true;
}

// glad's loader takes a function and nothing to hand it, so the context it asks is kept here for
// the one call that loads GL.
vui::gl_context_t *g_loading_context = nullptr;
void *load_gl_symbol(const char *name)
{
  return g_loading_context->proc_address(name);
}

// A window's size is in the window system's own units: pixels on Windows and X11, logical units on
// Wayland and macOS. The toolkit lays out in logical units, so where a window is sized in pixels a
// scaled display wants it that many times larger for the same layout.
void size_for_display(vui::window_t &window, vui::platform_t platform, vui::extent_t size)
{
  const float scale = window.scale();
  if (scale > 1.0f && (platform == vui::platform_t::win32 || platform == vui::platform_t::x11))
    (void)window.set_size({int(std::lround(float(size.width) * scale)), int(std::lround(float(size.height) * scale))});
}

vio::task_t<int> run_viewer(vio::event_loop_t &loop, std::string url, std::string connection)
{
  auto display = vui::display_t::open(loop);
  if (!display)
  {
    fmt::print(stderr, "No display: {}\n", display.error().msg);
    co_return 1;
  }
  // Made hidden, so it is shown once, at its size.
  const vui::extent_t size{1280, 800};
  auto window = vui::window_t::create(*display, {.title = "dewfall", .size = size, .visible = false});
  if (!window)
  {
    fmt::print(stderr, "Failed to create a window: {}\n", window.error().msg);
    co_return 1;
  }
  size_for_display(*window, display->platform(), size);

  // The one GL context: the scene is drawn with it and the toolkit, which it is lent to, draws the
  // window with it. 4.1 is what the toolkit's shaders are written for; the scene's are written for
  // 3.3 and compile as they did. The window's own framebuffer needs no depth: nothing but the
  // toolkit's finished frame is copied to it, and the scene has a depth buffer of its own.
  auto context = vui::gl_context_t::create(*window, {.major = 4, .minor = 1, .depth_bits = 0, .stencil_bits = 0});
  if (!context || !context->make_current())
  {
    fmt::print(stderr, "Failed to create an OpenGL 4.1 context: {}\n", context ? "it could not be made current" : context.error().msg);
    co_return 1;
  }
  g_loading_context = &*context;
  const bool gl_loaded = gladLoadGLLoader(load_gl_symbol) != 0;
  g_loading_context = nullptr;
  if (!gl_loaded)
  {
    fmt::print(stderr, "Failed to load opengl.\n");
    co_return 1;
  }

  // Creation returns dewpp::result_t, which is how a failure reports itself with exceptions disabled.
  auto renderer = dewpp::renderer_t::create();
  auto camera = dewpp::camera_t::create();
  if (!renderer || !camera)
  {
    fmt::print(stderr, "Could not create the renderer/camera\n");
    co_return 1;
  }

  viewer_t viewer(std::move(*renderer), std::move(*camera), *context);
  bool quit = false;
  // A url on the command line loads immediately; otherwise the form waits, holding the default.
  if (!url.empty())
    viewer.request_open(url, connection);
  else
  {
    url = k_default_url;
    connection = k_default_connection;
  }
  layout_t layout(viewer, quit, std::move(url), std::move(connection));

  ui::run_config_t config;
  // Lending the context is what lets the toolkit read the scene's texture, and it selects GL. GL
  // is named as well, so that VUI_RENDER_API in the environment cannot pick a renderer that shows
  // an empty box where the scene should be.
  config.api = ui::render_api_t::gl;
  config.gl_context = &*context;
  bool drawn_with_gl = true;
  config.on_renderer = [&drawn_with_gl, &quit](std::string_view what) {
    if (what.starts_with("gl:"))
      return;
    fmt::print(stderr, "The window cannot be drawn with the scene's OpenGL context: {}\n", what);
    drawn_with_gl = false;
    quit = true;
  };
  config.on_stats = [&layout](const ui::frame_stats_t &) { layout.presented(); };

  window->show();
  auto closing = quit_on_close(*window, quit);
  auto toolkit = ui::run(*window, layout, std::move(config));

  // Closing the window, Escape or the controls' Quit ends it. Polled, so that the
  // teardown below runs from here and not from inside the frame or the behaviour that asked.
  while (!quit)
    (void)co_await vio::sleep(loop, 20ms);
  // While the window, and with it the context, is still there to free GL objects in.
  viewer.shutdown();
  window->close();
  co_await std::move(closing);
  co_await std::move(toolkit);
  co_return drawn_with_gl ? 0 : 1;
}
} // namespace

int main(int argc, char **argv)
{
  std::string url = argc > 1 ? argv[1] : "";
  std::string connection = argc > 2 ? argv[2] : "";
  return vio::run([&](vio::event_loop_t &loop) { return run_viewer(loop, std::move(url), std::move(connection)); });
}
