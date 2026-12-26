#ifndef RENDERER_EXAMPLE_VIEW_CAMERA_H
#define RENDERER_EXAMPLE_VIEW_CAMERA_H

#include "gl_renderer.h"
#include "plane_fit.h"

#include <dew/render/aabb.h>
#include <dew/render/camera.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

constexpr std::array<const char *, 6> k_up_axes = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
constexpr int k_default_up_axis = 4;

// A part of the scene's box, in fractions of it from its top left.
struct area_t
{
  double left = 0, top = 0, right = 0, bottom = 0;
};

inline double diagonal(const dew_aabb_t &aabb)
{
  return std::hypot(aabb.max[0] - aabb.min[0], aabb.max[1] - aabb.min[1], aabb.max[2] - aabb.min[2]);
}

inline vec3d_t middle(const dew_aabb_t &aabb)
{
  return {(aabb.min[0] + aabb.max[0]) * 0.5, (aabb.min[1] + aabb.max[1]) * 0.5, (aabb.min[2] + aabb.max[2]) * 0.5};
}

// The direction of the sky, and how far along it the ground is.
struct sky_t
{
  vec3d_t up{};
  double ground = 0;
  friend bool operator==(const sky_t &, const sky_t &) = default;
};

enum class camera_mode_t
{
  orbit, // around a point, which a drag turns the camera about
  map,   // over the plane, which a drag takes hold of
  fps,
};

struct camera_view_t
{
  camera_mode_t mode = camera_mode_t::orbit;
  vec3d_t eye{};
  vec3d_t target{};
  vec3d_t up{};
};

class view_camera_t
{
public:
  explicit view_camera_t(dew_camera_t *camera)
    : _camera(camera)
  {
  }

  void set_viewport(int width, int height)
  {
    _width = width;
    _height = height;
    set_perspective();
  }

  void show(const dew_aabb_t &aabb, int up_axis)
  {
    for (int n = 0; n < 3; n++)
      std::tie(_aabb.min[n], _aabb.max[n]) = std::minmax(aabb.min[n], aabb.max[n]);
    _extent = _aabb;
    _orbited_from.reset();
    set_perspective();
    set_up_axis(up_axis);
  }

  void set_up_axis(int axis)
  {
    _up_index = size_t(axis / 2);
    _up = {};
    _up[_up_index] = axis % 2 == 0 ? 1.0 : -1.0;
    reset();
  }

  void reset()
  {
    double direction[3] = {};
    direction[(_up_index + 2) % 3] = -1.0;
    dew_camera_look_at_aabb(_camera, &_aabb, direction, _up.data());
    if (_fps)
      look_around();
    else
      orbit_around(middle(_aabb));
    if (_mode == camera_mode_t::map)
      look_down();
  }

  void set_mode(camera_mode_t mode)
  {
    if (mode == std::exchange(_mode, mode))
      return;
    if (mode == camera_mode_t::fps)
    {
      look_around();
      return;
    }
    if (!_arcball)
      orbit_ahead();
    if (mode == camera_mode_t::map)
      look_down();
  }

  [[nodiscard]] camera_view_t view() const
  {
    camera_view_t view;
    view.mode = _mode;
    dew_camera_get_eye(_camera, view.eye.data());
    if (_arcball)
    {
      dew_arcball_get_center(_arcball.get(), view.target.data());
      dew_arcball_get_up_axis(_arcball.get(), view.up.data());
      return view;
    }
    double forward[3], eye_from_world[16];
    dew_camera_get_forward(_camera, forward);
    dew_camera_get_view_matrix(_camera, eye_from_world);
    const double ahead = diagonal(_aabb) * 0.5;
    for (size_t n = 0; n < 3; n++)
    {
      view.target[n] = view.eye[n] + forward[n] * ahead;
      view.up[n] = eye_from_world[n * 4 + 1];
    }
    return view;
  }

  void set_view(const camera_view_t &view)
  {
    const vec3d_t ahead = {view.target[0] - view.eye[0], view.target[1] - view.eye[1], view.target[2] - view.eye[2]};
    [[maybe_unused]] const vec3d_t across = {ahead[1] * view.up[2] - ahead[2] * view.up[1], ahead[2] * view.up[0] - ahead[0] * view.up[2], ahead[0] * view.up[1] - ahead[1] * view.up[0]};
    assert(plane_fit_detail::dot(across, across) > 0.0 && "a view needs an eye away from its target and an up that is not along the line between them");
    _mode = view.mode;
    if (_mode == camera_mode_t::fps)
    {
      dew_camera_look_at(_camera, view.eye.data(), view.target.data(), view.up.data());
      look_around();
      return;
    }
    orbit_around(view.target);
    dew_arcball_set_view(_arcball.get(), view.eye.data(), view.target.data(), view.up.data());
  }

  void rotate(float dx, float dy)
  {
    if (_arcball)
    {
      // Over the map the camera stays above the plane.
      if (_mode == camera_mode_t::map)
        dy = std::min(dy, float((-k_lowest - pitch()) / 180.0));
      dew_arcball_rotate(_arcball.get(), dx, dy, 0.0f);
    }
    else if (_fps)
      dew_fps_rotate(_fps.get(), dx, dy, 0.0f);
  }
  void roll(float by)
  {
    if (_arcball)
      dew_arcball_rotate(_arcball.get(), 0.0f, 0.0f, by);
    else if (_fps)
      dew_fps_rotate(_fps.get(), 0.0f, 0.0f, by);
  }
  void pan(float dx, float dy)
  {
    if (_arcball)
      dew_arcball_pan(_arcball.get(), dx, dy);
  }
  void pan_ground(float dx, float dy)
  {
    if (_arcball)
      dew_arcball_pan_ground(_arcball.get(), dx, dy);
  }
  void dolly(float by)
  {
    if (_arcball)
      dew_arcball_dolly(_arcball.get(), by);
  }
  void zoom(float by)
  {
    if (_arcball)
      dew_arcball_zoom(_arcball.get(), by);
  }
  // The map is moved by what is seen: a drag takes hold of it, and a zoom goes to it. Places are in the scene's box, in
  // fractions of it from its top left. What is there takes the graphics context to find, so update_map() does it all.
  void press_map(double x, double y)
  {
    if (!_arcball)
      return;
    // One that ended before a frame could be drawn.
    if (_drag && !_drag->taken)
      move_map_now(on_plane(_drag->from));
    _drag = drag_t{.from = {x, y}, .to = {x, y}};
  }
  void move_map(double x, double y)
  {
    if (_drag)
      _drag->to = {x, y};
  }
  void release_map()
  {
    if (_drag)
      _drag->released = true;
  }
  void zoom_map(float by, double x, double y)
  {
    if (!_arcball)
      return;
    const auto now = std::chrono::steady_clock::now();
    // The same place is gone to for as long as the wheel turns and the pointer rests.
    if (now - _zoom.last > std::chrono::milliseconds(400) || std::hypot((x - _zoom.at.x) * _width, (y - _zoom.at.y) * _height) > 3.0)
      _zoom = {.at = {x, y}, .by = _zoom.by};
    _zoom.last = now;
    _zoom.by *= 1.0 + double(by);
  }
  // Once a frame, before it is drawn. `gl` is null where no points are shown.
  void update_map(gl_renderer *gl)
  {
    if (!_arcball || _mode != camera_mode_t::map)
    {
      _drag.reset();
      _zoom = {};
      return;
    }
    if (_drag && !_drag->taken)
    {
      _drag->taken = true;
      _drag->held = under(_drag->from, gl);
    }
    if (const double by = std::exchange(_zoom.by, 1.0); by != 1.0)
    {
      if (_drag && _drag->held)
        _zoom.to = _drag->held;
      else if (!_zoom.to)
        _zoom.to = under(_zoom.at, gl);
      if (!_zoom.to)
      {
        _zoom.to.emplace();
        dew_arcball_get_center(_arcball.get(), _zoom.to->data());
      }
      dew_arcball_zoom_to(_arcball.get(), float(by - 1.0), _zoom.to->data());
    }
    if (_drag)
    {
      move_map_now(_drag->held);
      if (_drag->released)
        _drag.reset();
    }
  }
  // Raise the plane and the camera over it, in steps that are as large as the camera is far off.
  void raise_plane(double steps)
  {
    if (_arcball)
      dew_arcball_raise_plane(_arcball.get(), steps * 0.03 * distance());
  }
  // Put the plane through the point that is seen nearest to a place in the scene's box, in fractions of it. False when
  // there is none.
  bool put_plane_at(double x, double y, gl_renderer &gl)
  {
    if (!_arcball)
      return false;
    const auto nearest = nearest_point({x, y}, gl);
    if (!nearest)
      return false;
    dew_arcball_put_plane_through(_arcball.get(), nearest->data());
    return true;
  }
  // How far up the plane is at its center, along its normal: a level one's height in the dataset.
  [[nodiscard]] double plane_height() const
  {
    if (!_arcball)
      return 0.0;
    vec3d_t center, up;
    dew_arcball_get_center(_arcball.get(), center.data());
    dew_arcball_get_up_axis(_arcball.get(), up.data());
    return plane_fit_detail::dot(center, up) / std::sqrt(plane_fit_detail::dot(up, up));
  }

  void walk(int right, int up, int back)
  {
    if (_mode == camera_mode_t::map && _arcball)
    {
      constexpr float part = 0.05f;
      if (right != 0 || back != 0)
        dew_arcball_pan_ground(_arcball.get(), float(-right) * part, float(back) * part);
      raise_plane(up);
      return;
    }
    constexpr float step = 1.3f;
    if (_fps)
      dew_fps_move(_fps.get(), float(right) * step, float(up) * step, float(back) * step);
  }

  // Orbit in the level plane again, around the same center.
  void level()
  {
    if (!_arcball)
      return;
    double center[3];
    dew_arcball_get_center(_arcball.get(), center);
    dew_arcball_set_plane(_arcball.get(), center, _up.data());
    _fitted.reset();
    _orbit_error.clear();
  }
  // Orbit on the other side of the plane, looking at it from there.
  void flip()
  {
    if (_arcball)
      dew_arcball_flip_plane(_arcball.get());
  }
  // How many degrees the plane the camera orbits in is off level.
  [[nodiscard]] double tilt() const
  {
    vec3d_t up = _up;
    if (_arcball)
      dew_arcball_get_up_axis(_arcball.get(), up.data());
    const double length = std::sqrt(plane_fit_detail::dot(up, up));
    return std::acos(std::clamp(std::abs(plane_fit_detail::dot(_up, up)) / length, 0.0, 1.0)) * 180.0 / 3.14159265358979323846;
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

  // Fit a plane to the points that are seen in `area` and make it the one the arcball orbits in, around their middle.
  void orbit_points_in(const area_t &area, gl_renderer &gl)
  {
    if (!_arcball)
      return;
    double eye[3];
    dew_camera_get_eye(_camera, eye);
    std::vector<vec3d_t> points;
    for (const seen_point_t &point : points_in(area, gl))
      points.push_back(point.at);
    auto plane = fit_plane(points);
    if (!plane)
    {
      _orbit_error = points.empty() ? "There are no points in that area." : "The points in that area do not make out a plane.";
      return;
    }
    // Up is up where the plane is anything like level, and otherwise the side that it is seen from.
    const vec3d_t to_eye = {eye[0] - plane->center[0], eye[1] - plane->center[1], eye[2] - plane->center[2]};
    const double upwards_along_axis = plane_fit_detail::dot(_up, plane->normal);
    const double upwards = std::abs(upwards_along_axis) > 0.5 ? upwards_along_axis : plane_fit_detail::dot(plane->normal, to_eye);
    if (upwards < 0.0)
      for (double &n : plane->normal)
        n = -n;
    dew_arcball_set_plane(_arcball.get(), plane->center.data(), plane->normal.data());
    _orbit_error.clear();
    _fitted = plane;
  }

  void draw_plane(gl_renderer &gl) const
  {
    if (!_arcball)
      return;
    double center[3], up[3], eye[3];
    dew_arcball_get_center(_arcball.get(), center);
    dew_arcball_get_up_axis(_arcball.get(), up);
    dew_camera_get_eye(_camera, eye);
    // As large on the screen at any distance.
    gl.draw_plane(center, up, std::hypot(eye[0] - center[0], eye[1] - center[1], eye[2] - center[2]) * 0.35);
  }

  [[nodiscard]] std::optional<vec3d_t> orbit_center() const
  {
    if (!_arcball)
      return std::nullopt;
    vec3d_t center;
    dew_arcball_get_center(_arcball.get(), center.data());
    return center;
  }
  [[nodiscard]] const dew_aabb_t &aabb() const
  {
    return _aabb;
  }
  [[nodiscard]] const vec3d_t &up() const
  {
    return _up;
  }
  // The sky is above the up axis, or with `follow_plane` above the plane the camera orbits in. The ground is
  // `ground_height` of the way from below all of the data, at 0, to above all of it, at 1.
  [[nodiscard]] sky_t sky(bool follow_plane, double ground_height) const
  {
    vec3d_t up = _up;
    if (follow_plane && _arcball)
    {
      dew_arcball_get_up_axis(_arcball.get(), up.data());
      const double length = std::sqrt(plane_fit_detail::dot(up, up));
      if (!(length > 0.0))
        return sky(false, ground_height);
      for (double &n : up)
        n /= length;
    }
    double lowest = std::numeric_limits<double>::max(), highest = std::numeric_limits<double>::lowest();
    for (int corner = 0; corner < 8; corner++)
    {
      const vec3d_t at = {(corner & 1) ? _extent.max[0] : _extent.min[0], (corner & 2) ? _extent.max[1] : _extent.min[1], (corner & 4) ? _extent.max[2] : _extent.min[2]};
      lowest = std::min(lowest, plane_fit_detail::dot(at, up));
      highest = std::max(highest, plane_fit_detail::dot(at, up));
    }
    return {up, lowest + std::clamp(ground_height, 0.0, 1.0) * (highest - lowest)};
  }
  [[nodiscard]] double grid_size() const
  {
    const size_t a = (_up_index + 1) % 3, b = (_up_index + 2) % 3;
    return std::max(_aabb.max[a] - _aabb.min[a], _aabb.max[b] - _aabb.min[b]) / 10.0;
  }
  // Points can turn up outside the box the dataset gave: the ground goes below those as well.
  void include(const double (&min)[3], const double (&max)[3])
  {
    if (min[0] == std::numeric_limits<double>::max())
      return;
    for (int n = 0; n < 3; n++)
    {
      _extent.min[n] = std::min(_extent.min[n], min[n]);
      _extent.max[n] = std::max(_extent.max[n], max[n]);
    }
  }

private:
  // A point that is seen, and at which pixel, from the top left.
  struct seen_point_t
  {
    vec3d_t at{};
    double x = 0, y = 0;
  };

  // The points that are seen in `area`, or an even part of them where they are many.
  std::vector<seen_point_t> points_in(const area_t &area, gl_renderer &gl)
  {
    const int left = std::clamp(int(std::floor(area.left * _width)), 0, _width - 1);
    const int right = std::clamp(int(std::ceil(area.right * _width)), left + 1, _width);
    const int bottom = std::clamp(int(std::floor((1.0 - area.bottom) * _height)), 0, _height - 1);
    const int top = std::clamp(int(std::ceil((1.0 - area.top) * _height)), bottom + 1, _height);
    const int width = right - left, height = top - bottom;

    double view[16], projection[16], eye[3];
    dew_camera_get_view_matrix(_camera, view);
    dew_camera_get_perspective_matrix(_camera, projection);
    dew_camera_get_eye(_camera, eye);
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
      std::memcpy(fitted, projection, sizeof(fitted));
      fitted[10] = -(far_plane + near_plane) / (far_plane - near_plane);
      fitted[14] = -2.0 * far_plane * near_plane / (far_plane - near_plane);
      dew_camera_set_perspective_matrix(_camera, fitted);
    }

    // Once as single pixels, which are where the points are. Between them what is behind shows through: so once more
    // as discs large enough to close the gaps, and a point that is well behind those is not one that is seen.
    const std::vector<double> depths = gl.point_depths(left, bottom, width, height, _width, _height, 0.0f);
    std::vector<double> found;
    std::copy_if(depths.begin(), depths.end(), std::back_inserter(found), [](double depth) { return std::isfinite(depth); });
    std::vector<seen_point_t> points;
    if (!found.empty())
    {
      std::nth_element(found.begin(), found.begin() + std::ptrdiff_t(found.size() / 2), found.end());
      constexpr double disc_pixels = 8.0;
      const double disc = disc_pixels * found[found.size() / 2] / (projection[5] * _height / 2.0);
      const std::vector<double> surface = gl.point_depths(left, bottom, width, height, _width, _height, float(disc));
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
          const double at[3] = {((left + x + 0.5) / _width * 2.0 - 1.0) * depths[i] / projection[0], ((bottom + y + 0.5) / _height * 2.0 - 1.0) * depths[i] / projection[5], -depths[i]};
          points.push_back({{eye[0] + view[0] * at[0] + view[1] * at[1] + view[2] * at[2], eye[1] + view[4] * at[0] + view[5] * at[1] + view[6] * at[2],
                             eye[2] + view[8] * at[0] + view[9] * at[1] + view[10] * at[2]},
                            left + x + 0.5,
                            _height - (bottom + y + 0.5)});
        }
    }
    dew_camera_set_perspective_matrix(_camera, projection);
    return points;
  }

  struct place_t
  {
    double x = 0, y = 0;
  };
  struct drag_t
  {
    place_t from, to;
    bool taken = false, released = false;
    // What is under the pointer. Without it, at the sky, the camera moves as far as the pointer does.
    std::optional<vec3d_t> held{};
  };
  struct zoom_t
  {
    place_t at;
    std::optional<vec3d_t> to{};
    double by = 1.0;
    std::chrono::steady_clock::time_point last{};
  };

  // The point that is seen nearest to a place, if one is near it.
  std::optional<vec3d_t> nearest_point(const place_t &at, gl_renderer &gl)
  {
    constexpr double around = 24.0;
    const auto points = points_in({at.x - around / _width, at.y - around / _height, at.x + around / _width, at.y + around / _height}, gl);
    const auto off = [&](const seen_point_t &point) { return std::hypot(point.x - at.x * _width, point.y - at.y * _height); };
    const auto nearest = std::min_element(points.begin(), points.end(), [&](const seen_point_t &a, const seen_point_t &b) { return off(a) < off(b); });
    if (nearest == points.end())
      return std::nullopt;
    return nearest->at;
  }

  struct sight_t
  {
    vec3d_t eye{}, ray{}, forward{}, up{}, center{};
  };
  // Along what the camera sees at a place, one ahead for each unit.
  [[nodiscard]] sight_t sight(const place_t &at) const
  {
    sight_t sight;
    double view[16], projection[16];
    dew_camera_get_view_matrix(_camera, view);
    dew_camera_get_perspective_matrix(_camera, projection);
    dew_camera_get_eye(_camera, sight.eye.data());
    dew_camera_get_forward(_camera, sight.forward.data());
    dew_arcball_get_up_axis(_arcball.get(), sight.up.data());
    dew_arcball_get_center(_arcball.get(), sight.center.data());
    const double x = (at.x * 2.0 - 1.0) / projection[0], y = (1.0 - at.y * 2.0) / projection[5];
    for (size_t n = 0; n < 3; n++)
      sight.ray[n] = view[n * 4] * x + view[n * 4 + 1] * y - view[n * 4 + 2];
    return sight;
  }
  static vec3d_t ahead(const sight_t &sight, double depth)
  {
    return {sight.eye[0] + sight.ray[0] * depth, sight.eye[1] + sight.ray[1] * depth, sight.eye[2] + sight.ray[2] * depth};
  }

  // Where the plane is at a place; nothing at the horizon and above it.
  [[nodiscard]] std::optional<vec3d_t> on_plane(const place_t &at) const
  {
    const sight_t sight = this->sight(at);
    const vec3d_t to = {sight.center[0] - sight.eye[0], sight.center[1] - sight.eye[1], sight.center[2] - sight.eye[2]};
    const double depth = plane_fit_detail::dot(to, sight.up) / plane_fit_detail::dot(sight.ray, sight.up);
    if (!(depth > 0.0) || depth > distance() * 10.0)
      return std::nullopt;
    return ahead(sight, depth);
  }

  // What is seen at a place: as far off as the point nearest to it, or else on the plane.
  std::optional<vec3d_t> under(const place_t &at, gl_renderer *gl)
  {
    if (gl)
      if (const auto point = nearest_point(at, *gl))
      {
        const sight_t sight = this->sight(at);
        return ahead(sight, plane_fit_detail::dot({(*point)[0] - sight.eye[0], (*point)[1] - sight.eye[1], (*point)[2] - sight.eye[2]}, sight.forward));
      }
    return on_plane(at);
  }

  void move_map_now(const std::optional<vec3d_t> &held)
  {
    const place_t from = std::exchange(_drag->from, _drag->to);
    if (from.x == _drag->to.x && from.y == _drag->to.y)
      return;
    if (held && well_below(*held))
      dew_arcball_drag_point(_arcball.get(), held->data(), _drag->to.x * 2.0 - 1.0, 1.0 - _drag->to.y * 2.0);
    else
    {
      // For the rest of the drag, or what was far off would be taken hold of where it is by then.
      _drag->held.reset();
      dew_arcball_pan_ground(_arcball.get(), float(_drag->to.x - from.x), float(from.y - _drag->to.y));
    }
  }
  // Not so near the horizon that the camera would go a long way for a small step of the pointer.
  [[nodiscard]] bool well_below(const vec3d_t &at) const
  {
    const sight_t sight = this->sight({0.5, 0.5});
    const vec3d_t to = {at[0] - sight.eye[0], at[1] - sight.eye[1], at[2] - sight.eye[2]};
    const double down = -plane_fit_detail::dot(to, sight.up) / std::sqrt(plane_fit_detail::dot(to, to) * plane_fit_detail::dot(sight.up, sight.up));
    return down >= std::sin(-pitch() * 3.14159265358979323846 / 180.0) * 0.499;
  }

  struct arcball_deleter_t
  {
    void operator()(dew_arcball_t *arcball) const
    {
      dew_arcball_destroy(arcball);
    }
  };
  struct fps_deleter_t
  {
    void operator()(dew_fps_t *fps) const
    {
      dew_fps_destroy(fps);
    }
  };

  // The depth range fits datasets from some metres to kilometres across. One that is smaller than that
  // (an object, in metres) or larger (a scene, in millimetres) gets a range of its own size.
  void set_perspective()
  {
    const double across = diagonal(_aabb);
    const double nearest = across > 0.0 ? std::min(0.1, across / 1000.0) : 0.1;
    dew_camera_set_perspective(_camera, 45, _width, _height, nearest, std::max(100000.0, across * 10.0));
  }

  // How many degrees above the plane the camera looks; below 0 it looks down at it.
  [[nodiscard]] double pitch() const
  {
    double forward[3];
    vec3d_t up;
    dew_camera_get_forward(_camera, forward);
    dew_arcball_get_up_axis(_arcball.get(), up.data());
    const double along = plane_fit_detail::dot({forward[0], forward[1], forward[2]}, up) / std::sqrt(plane_fit_detail::dot(up, up));
    return std::asin(std::clamp(along, -1.0, 1.0)) * 180.0 / 3.14159265358979323846;
  }
  [[nodiscard]] double distance() const
  {
    double center[3], eye[3];
    dew_arcball_get_center(_arcball.get(), center);
    dew_camera_get_eye(_camera, eye);
    return std::hypot(eye[0] - center[0], eye[1] - center[1], eye[2] - center[2]);
  }
  // A map is looked down at. From where it is seen from the side or from below, it is from halfway up.
  void look_down()
  {
    if (_arcball && pitch() > -10.0)
      dew_arcball_rotate(_arcball.get(), 0.0f, float((-45.0 - pitch()) / 180.0), 0.0f);
  }

  void look_around()
  {
    if (_arcball)
      _orbited_from = distance();
    _arcball.reset();
    _fitted.reset();
    _orbit_error.clear();
    _fps.reset(dew_fps_create(_camera));
  }

  void orbit_ahead()
  {
    // Orbit a point ahead of where the FPS camera stands: as far off as the last one was, or else half the dataset's
    // diagonal.
    double eye[3], forward[3];
    dew_camera_get_eye(_camera, eye);
    dew_camera_get_forward(_camera, forward);
    const double distance = _orbited_from.value_or(diagonal(_aabb) * 0.5);
    orbit_around({eye[0] + forward[0] * distance, eye[1] + forward[1] * distance, eye[2] + forward[2] * distance});
  }

  void orbit_around(const vec3d_t &center)
  {
    _fps.reset();
    _fitted.reset();
    _orbit_error.clear();
    _arcball.reset(dew_arcball_create(_camera, center.data()));
    dew_arcball_set_up_axis(_arcball.get(), _up.data());
  }

  // The least a camera over the map looks down, in degrees.
  static constexpr double k_lowest = 3.0;

  dew_camera_t *_camera;
  camera_mode_t _mode = camera_mode_t::orbit;
  std::optional<drag_t> _drag;
  zoom_t _zoom;
  // How far off the center was when the arcball was last let go of.
  std::optional<double> _orbited_from;
  std::unique_ptr<dew_arcball_t, arcball_deleter_t> _arcball;
  std::unique_ptr<dew_fps_t, fps_deleter_t> _fps;
  std::optional<fitted_plane_t> _fitted;
  std::string _orbit_error;
  dew_aabb_t _aabb{};
  // The dataset's box and every point that was found outside it.
  dew_aabb_t _extent{};
  vec3d_t _up = {0.0, 0.0, 1.0};
  size_t _up_index = 2;
  int _width = 1;
  int _height = 1;
};

#endif // RENDERER_EXAMPLE_VIEW_CAMERA_H
