/************************************************************************
** dewfall - point cloud management software.
** Copyright (C) 2024  Jorgen Lind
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
#include <dew/render/camera.h>
#include <dew/render/aabb.h>
#include "camera.hpp"

#include "glm_include.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include <fmt/printf.h>

struct dew_camera_t *dew_camera_create()
{
  auto *ret = new dew_camera_t();
  ret->projection = glm::perspective(45.0, 16.0 / 9.0, 0.01, 1000.0);
  ret->view = glm::mat4(1);
  return ret;
}

void dew_camera_destroy(struct dew_camera_t *camera)
{
  delete camera;
}

void dew_camera_look_at(struct dew_camera_t *camera, const double eye[3], const double center[3], const double up[3])
{
  camera->view = glm::lookAt(glm::make_vec3(eye), glm::make_vec3(center), glm::make_vec3(up));
}

void dew_camera_look_at_aabb(struct dew_camera_t *camera, struct dew_aabb_t *aabb, const double direction[3], const double up[3])
{
  double half_x = (aabb->max[0] - aabb->min[0]) / 2;
  double half_y = (aabb->max[1] - aabb->min[1]) / 2;
  double half_z = (aabb->max[2] - aabb->min[2]) / 2;
  glm::dvec3 aabb_center;
  aabb_center[0] = aabb->min[0] + half_x;
  aabb_center[1] = aabb->min[1] + half_y;
  aabb_center[2] = aabb->min[2] + half_z;

  double longest_half = std::max(half_x, std::max(half_y, half_z));
  double fov = 2.0 * atan(1.0 / camera->projection[1][1]);
  double distance = longest_half / tan(fov / 2.0);
  glm::dvec3 direction_vector = glm::normalize(glm::make_vec3(direction));
  camera->view = glm::lookAt(aabb_center + (direction_vector * distance * 2.0), aabb_center, glm::make_vec3(up));
}

void dew_camera_get_view_matrix(struct dew_camera_t *camera, double data[16])
{
  memcpy(data, glm::value_ptr(camera->view), sizeof(camera->view));
}

void dew_camera_set_view_matrix(struct dew_camera_t *camera, const double data[16])
{
  camera->view = glm::make_mat4(data);
}

void dew_camera_get_perspective_matrix(struct dew_camera_t *camera, double data[16])
{
  memcpy(data, glm::value_ptr(camera->projection), sizeof(camera->projection));
}

void dew_camera_set_perspective_matrix(struct dew_camera_t *camera, const double data[16])
{
  camera->projection = glm::make_mat4(data);
}

void dew_camera_set_perspective(struct dew_camera_t *camera, double fov, double width, double height, double near, double far)
{
  camera->projection = glm::perspective(fov, width / height, near, far);
}

void dew_camera_perspective_properties(struct dew_camera_t *camera, double *fov, double *aspect, double *near, double *far)
{
  if (fov)
    *fov = 2.0 * atan(1.0 / camera->projection[1][1]);
  if (aspect)
    *aspect = camera->projection[1][1] / camera->projection[0][0];
  if (near)
    *near = camera->projection[3][2] / (camera->projection[2][2] - 1.0);
  if (far)
    *far = camera->projection[3][2] / (camera->projection[2][2] + 1.0);
}

// The plane an arcball orbits in: `up` is its normal, and yaw turns from `ahead` towards `right`.
struct arcball_plane_t
{
  glm::dvec3 up;
  glm::dvec3 ahead;
  glm::dvec3 right;
};

// Any direction will do as up. Right is right as seen with up upwards, so that a drag turns the scene the same way
// whichever it is.
static arcball_plane_t arcball_plane(const glm::dvec3 &up)
{
  arcball_plane_t plane;
  plane.up = glm::normalize(up);
  const bool mostly_z = fabs(up.z) >= fabs(up.x) && fabs(up.z) > fabs(up.y);
  const glm::dvec3 reference = mostly_z ? glm::dvec3(0, 1, 0) : glm::dvec3(0, 0, 1);
  plane.ahead = glm::normalize(reference - plane.up * glm::dot(reference, plane.up));
  plane.right = glm::cross(plane.ahead, plane.up);
  return plane;
}

static glm::dvec3 arcball_forward_dir(double yaw, double pitch, const glm::dvec3 &up)
{
  const auto plane = arcball_plane(up);
  return cos(pitch) * (sin(yaw) * plane.right + cos(yaw) * plane.ahead) + sin(pitch) * plane.up;
}

static void arcball_update_view(dew_arcball_t *arcball)
{
  glm::dvec3 forward = arcball_forward_dir(arcball->yaw, arcball->pitch, arcball->up);
  glm::dvec3 eye = arcball->center - forward * arcball->distance;
  arcball->camera->view = glm::lookAt(eye, arcball->center, arcball->up);
}

static void arcball_extract_angles(dew_arcball_t *arcball)
{
  glm::dvec3 eye = glm::dvec3(glm::inverse(arcball->camera->view)[3]);
  glm::dvec3 diff = arcball->center - eye;
  arcball->distance = glm::length(diff);
  if (arcball->distance > 0.0)
  {
    glm::dvec3 f = diff / arcball->distance;
    const auto plane = arcball_plane(arcball->up);
    arcball->pitch = asin(glm::clamp(glm::dot(f, plane.up), -1.0, 1.0));
    arcball->yaw = atan2(glm::dot(f, plane.right), glm::dot(f, plane.ahead));
  }
  else
  {
    arcball->distance = 0.01;
    arcball->pitch = 0.0;
    arcball->yaw = 0.0;
  }
}

// Snapshot the current view as the "home" the reset button returns to.
static void arcball_capture_home(dew_arcball_t *arcball)
{
  arcball->home_center = arcball->center;
  arcball->home_up = arcball->up;
  arcball->home_distance = arcball->distance;
  arcball->home_yaw = arcball->yaw;
  arcball->home_pitch = arcball->pitch;
}

struct dew_arcball_t *dew_arcball_create(struct dew_camera_t *camera, const double center[3])
{
  auto ret = new dew_arcball_t;
  ret->camera = camera;
  ret->center = glm::make_vec3(center);
  ret->up = glm::dvec3(0, 1, 0);
  arcball_extract_angles(ret);
  arcball_update_view(ret);
  arcball_capture_home(ret);
  return ret;
}

void dew_arcball_destroy(struct dew_arcball_t *arcball)
{
  delete arcball;
}

void dew_arcball_reset(struct dew_arcball_t *arcball)
{
  arcball->center = arcball->home_center;
  arcball->up = arcball->home_up;
  arcball->distance = arcball->home_distance;
  arcball->yaw = arcball->home_yaw;
  arcball->pitch = arcball->home_pitch;
  arcball_update_view(arcball);
}

void dew_arcball_detect_upside_down(struct dew_arcball_t *arcball)
{
  (void)arcball;
}

static double normalize_angle(double angle)
{
  constexpr double two_pi = M_PI * 2;
  return angle - two_pi * std::floor((angle + M_PI) / two_pi);
}

void dew_arcball_rotate(struct dew_arcball_t *arcball, float normalized_dx, float normalized_dy, float normalized_dz)
{
  (void)normalized_dz;
  arcball->yaw += normalized_dx * M_PI;
  arcball->pitch += normalized_dy * M_PI;
  constexpr double max_pitch = 89.0 * M_PI / 180.0;
  arcball->pitch = glm::clamp(arcball->pitch, -max_pitch, max_pitch);
  arcball_update_view(arcball);
}

void dew_arcball_pan(struct dew_arcball_t *arcball, float normalized_dx, float normalized_dy)
{
  glm::dvec3 forward = arcball_forward_dir(arcball->yaw, arcball->pitch, arcball->up);
  glm::dvec3 right = glm::normalize(glm::cross(forward, arcball->up));
  glm::dvec3 cam_up = glm::cross(right, forward);
  arcball->center += right * (double(-normalized_dx) * arcball->distance)
                   + cam_up * (double(-normalized_dy) * arcball->distance);
  arcball_update_view(arcball);
}

void dew_arcball_pan_ground(struct dew_arcball_t *arcball, float normalized_dx, float normalized_dy)
{
  glm::dvec3 forward = arcball_forward_dir(arcball->yaw, 0.0, arcball->up);
  glm::dvec3 right = glm::normalize(glm::cross(forward, arcball->up));
  arcball->center += right * (double(-normalized_dx) * arcball->distance)
                   + forward * (double(-normalized_dy) * arcball->distance);
  arcball_update_view(arcball);
}

void dew_arcball_dolly(struct dew_arcball_t *arcball, float normalized_dz)
{
  glm::dvec3 forward = arcball_forward_dir(arcball->yaw, arcball->pitch, arcball->up);
  arcball->center += forward * (double(-normalized_dz) * arcball->distance);
  arcball_update_view(arcball);
}

void dew_arcball_zoom(struct dew_arcball_t *arcball, float normalized_zoom)
{
  arcball->distance *= (1.0 + normalized_zoom);
  arcball->distance = glm::max(arcball->distance, 0.01);
  arcball_update_view(arcball);
}

struct dew_fps_t *dew_fps_create(struct dew_camera_t *camera)
{
  dew_fps_t *ret = new dew_fps_t();
  ret->camera = camera;
  dew_fps_reset(ret);
  return ret;
}

void dew_fps_destroy(struct dew_fps_t *fps)
{
  delete fps;
}

void dew_fps_reset(struct dew_fps_t *fps)
{
  fps->inverse_view = glm::inverse(fps->camera->view);
  fps->pitch = 0.0;
  fps->yaw = 0.0;
  fps->roll = 0.0;
}

void dew_fps_rotate(struct dew_fps_t *fps, float normalized_dx, float normalized_dy, float normalized_dz)
{
  auto view_inverse = fps->inverse_view;
  if (normalized_dx)
  {
    fps->pitch += -normalized_dx * M_PI;
    fps->pitch = normalize_angle(fps->pitch);
  }

  if (normalized_dy)
  {
    fps->yaw +=  -normalized_dy * M_PI;
    fps->yaw = normalize_angle(fps->yaw);
  }

  if (normalized_dz)
  {
    fps->roll += normalized_dz * M_PI;
    fps->roll = normalize_angle(fps->roll);
  }

  auto qrot = glm::dquat(1.0, 0.0, 0.0, 0.0);
  if (fps->pitch)
    qrot = glm::rotate(qrot, fps->pitch, glm::dvec3(view_inverse[1]));
  if (fps->yaw)
    qrot = glm::rotate(qrot, fps->yaw, glm::dvec3(view_inverse[0]));
  if (fps->roll)
    qrot = glm::rotate(qrot, fps->roll, glm::dvec3(view_inverse[2]));

  glm::dvec4 translate = view_inverse[3];
  view_inverse[3] = glm::dvec4(0.0, 0.0, 0.0, 1.0);
  view_inverse = glm::mat4_cast(qrot) * view_inverse;
  view_inverse[3] = translate;

  fps->camera->view = glm::inverse(view_inverse);
}

void dew_fps_move(struct dew_fps_t *fps, float dx, float dy, float dz)
{
  auto view_inverse = glm::inverse(fps->camera->view);

  auto move = glm::dvec4(0.0);
  if (dx)
    move += glm::normalize(view_inverse[0]) * double(dx);
  if (dy)
    move += glm::normalize(view_inverse[1]) * double(dy);
  if (dz)
    move += glm::normalize(view_inverse[2]) * double(dz);

  view_inverse[3] += move;
  fps->camera->view = glm::inverse(view_inverse);
  fps->inverse_view = view_inverse;
  fps->pitch = 0.0;
  fps->yaw = 0.0;
  fps->roll = 0.0;
}

void dew_arcball_set_up_axis(struct dew_arcball_t *arcball, const double up[3])
{
  arcball->up = glm::make_vec3(up);
  arcball_extract_angles(arcball);
  arcball_update_view(arcball);
  arcball_capture_home(arcball);
}

void dew_arcball_set_plane(struct dew_arcball_t *arcball, const double center[3], const double up[3])
{
  const glm::dvec3 new_up = glm::make_vec3(up);
  if (!(glm::length(new_up) > 0.0))
    return;
  const glm::dvec3 camera_up = glm::dvec3(glm::inverse(arcball->camera->view)[1]);
  arcball->center = glm::make_vec3(center);
  arcball->up = glm::normalize(new_up);
  arcball_extract_angles(arcball);
  // Looking almost straight at the plane, what little of the view direction lies in it is no guide to which way is
  // ahead: that is what points up on the screen, or the picture would spin.
  constexpr double steep = 80.0 * M_PI / 180.0;
  constexpr double max_pitch = 89.0 * M_PI / 180.0;
  if (fabs(arcball->pitch) > steep)
  {
    const auto plane = arcball_plane(arcball->up);
    const glm::dvec3 ahead = arcball->pitch < 0.0 ? camera_up : -camera_up;
    arcball->yaw = atan2(glm::dot(ahead, plane.right), glm::dot(ahead, plane.ahead));
    arcball->pitch = glm::clamp(arcball->pitch, -max_pitch, max_pitch);
  }
  arcball_update_view(arcball);
}

void dew_arcball_set_view(struct dew_arcball_t *arcball, const double eye[3], const double center[3], const double up[3])
{
  arcball->camera->view = glm::lookAt(glm::dvec3(glm::make_vec3(eye)), glm::dvec3(glm::make_vec3(center)), glm::dvec3(glm::make_vec3(up)));
  dew_arcball_set_plane(arcball, center, up);
}

void dew_arcball_flip_plane(struct dew_arcball_t *arcball)
{
  const glm::dmat4 world = glm::inverse(arcball->camera->view);
  const glm::dvec3 normal = arcball->up;
  const auto mirrored = [&normal](const glm::dvec3 &v) { return v - 2.0 * glm::dot(v, normal) * normal; };
  const glm::dvec3 center = arcball->center;
  const glm::dvec3 eye = center + mirrored(glm::dvec3(world[3]) - center);
  arcball->camera->view = glm::lookAt(eye, center, mirrored(glm::dvec3(world[1])));
  const glm::dvec3 flipped = -normal;
  dew_arcball_set_plane(arcball, glm::value_ptr(center), glm::value_ptr(flipped));
}

// How far ahead of the eye the camera sees a plane through `point`; nothing where it does not.
static std::optional<double> arcball_ahead(const dew_arcball_t *arcball, const glm::dvec3 &eye, const glm::dvec3 &point)
{
  const glm::dvec3 up = glm::normalize(arcball->up);
  const glm::dvec3 forward = arcball_forward_dir(arcball->yaw, arcball->pitch, arcball->up);
  const double ahead = glm::dot(point - eye, up) / glm::dot(forward, up);
  constexpr double nearest = 0.01;
  if (!(ahead > nearest) || !std::isfinite(ahead))
    return std::nullopt;
  return ahead;
}

void dew_arcball_drag_point(struct dew_arcball_t *arcball, const double point[3], double x, double y)
{
  const glm::dmat4 world = glm::inverse(arcball->camera->view);
  const auto &projection = arcball->camera->projection;
  const glm::dvec3 up = glm::normalize(arcball->up);
  const glm::dvec3 eye(world[3]);
  const glm::dvec3 held = glm::make_vec3(point);
  const double height = glm::dot(eye - held, up);
  const glm::dvec3 ray = glm::normalize(glm::dvec3(world * glm::dvec4(x / projection[0][0], y / projection[1][1], -1.0, 0.0)));
  const glm::dvec3 along = ray - up * glm::dot(ray, up);
  if (!(height > 0.0) || !(glm::length(along) > 0.0))
    return;
  // A step on the picture is four times as long on the ground here as in the middle.
  const double lowest = std::abs(std::sin(arcball->pitch)) * 0.5;
  const double down = std::max(-glm::dot(ray, up), std::max(lowest, 1e-3));
  const glm::dvec3 seen = eye - up * height + glm::normalize(along) * (height * std::sqrt(std::max(1.0 - down * down, 0.0)) / down);
  const glm::dvec3 by = held - seen;
  arcball->center += by - up * glm::dot(by, up);
  arcball_update_view(arcball);
}

void dew_arcball_zoom_to(struct dew_arcball_t *arcball, float normalized_zoom, const double point[3])
{
  const glm::dvec3 up = glm::normalize(arcball->up);
  const glm::dvec3 to = glm::make_vec3(point);
  const glm::dvec3 from(glm::inverse(arcball->camera->view)[3]);
  const double factor = std::clamp(1.0 + double(normalized_zoom), 0.1, 10.0);
  constexpr double nearest = 0.01;
  if (glm::length(from - to) * factor < nearest)
    return;
  const glm::dvec3 eye = to + (from - to) * factor;
  auto ahead = arcball_ahead(arcball, eye, arcball->center);
  if (!ahead || std::abs(glm::dot(eye - arcball->center, up)) < 0.1 * std::abs(glm::dot(eye - to, up)))
    if (const auto through = arcball_ahead(arcball, eye, to))
      ahead = through;
  if (ahead)
  {
    arcball->center = eye + arcball_forward_dir(arcball->yaw, arcball->pitch, arcball->up) * *ahead;
    arcball->distance = *ahead;
  }
  else
  {
    arcball->center = to + (arcball->center - to) * factor;
    arcball->distance *= factor;
  }
  arcball_update_view(arcball);
}

void dew_arcball_raise_plane(struct dew_arcball_t *arcball, double distance)
{
  arcball->center += glm::normalize(arcball->up) * distance;
  arcball_update_view(arcball);
}

void dew_arcball_put_plane_through(struct dew_arcball_t *arcball, const double point[3])
{
  const glm::dvec3 up = glm::normalize(arcball->up);
  const double height = glm::dot(glm::dvec3(glm::make_vec3(point)) - arcball->center, up);
  const glm::dvec3 forward = arcball_forward_dir(arcball->yaw, arcball->pitch, arcball->up);
  // The center goes along the line of sight to where the plane is to be.
  const double distance = arcball->distance + height / glm::dot(forward, up);
  if (!(distance > arcball->distance * 0.01) || !(distance < arcball->distance * 100.0))
  {
    dew_arcball_raise_plane(arcball, height);
    return;
  }
  arcball->center += forward * (distance - arcball->distance);
  arcball->distance = distance;
  arcball_update_view(arcball);
}

void dew_arcball_get_up_axis(struct dew_arcball_t *arcball, double up[3])
{
  memcpy(up, glm::value_ptr(arcball->up), 3 * sizeof(double));
}

void dew_arcball_get_center(struct dew_arcball_t *arcball, double center[3])
{
  memcpy(center, glm::value_ptr(arcball->center), 3 * sizeof(double));
}

void dew_camera_get_eye(struct dew_camera_t *camera, double eye[3])
{
  glm::dvec3 e = glm::dvec3(glm::inverse(camera->view)[3]);
  memcpy(eye, glm::value_ptr(e), 3 * sizeof(double));
}

void dew_camera_get_forward(struct dew_camera_t *camera, double forward[3])
{
  glm::dmat4 inv = glm::inverse(camera->view);
  glm::dvec3 f = -glm::dvec3(inv[2]);
  f = glm::normalize(f);
  memcpy(forward, glm::value_ptr(f), 3 * sizeof(double));
}
