#include <doctest/doctest.h>
#include "approx_abs.h"
#include "render_guards.h"
#include <camera.hpp>
#include <dew/render/camera.h>

#include <cmath>

using namespace dew::render;
using namespace dew::render::camera_manipulator;

static constexpr double MARGIN = 1e-6;

TEST_CASE("arcball create initial state")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  REQUIRE(arc->distance == approx_abs(10.0, MARGIN));

  double arc_center[3];
  dew_arcball_get_center(arc.get(), arc_center);
  REQUIRE(arc_center[0] == approx_abs(0.0, MARGIN));
  REQUIRE(arc_center[1] == approx_abs(0.0, MARGIN));
  REQUIRE(arc_center[2] == approx_abs(0.0, MARGIN));

  double arc_up[3];
  dew_arcball_get_up_axis(arc.get(), arc_up);
  REQUIRE(arc_up[0] == approx_abs(0.0, MARGIN));
  REQUIRE(arc_up[1] == approx_abs(1.0, MARGIN));
  REQUIRE(arc_up[2] == approx_abs(0.0, MARGIN));
}

TEST_CASE("arcball rotate yaw")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));
  double initial_yaw = arc->yaw;

  float dx = 0.25f;
  dew_arcball_rotate(arc.get(), dx, 0.0f, 0.0f);

  REQUIRE(arc->yaw == approx_abs(initial_yaw + dx * M_PI, MARGIN));
  REQUIRE(arc->pitch == approx_abs(0.0, 0.01));

  // Eye should have moved laterally
  double cam_eye[3];
  dew_camera_get_eye(cam.get(), cam_eye);
  // After yaw rotation from (0,0,10), eye should no longer be on Z axis
  REQUIRE(std::abs(cam_eye[0]) > 0.1);
}

TEST_CASE("arcball rotate pitch clamped")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  // Very large pitch rotation — should be clamped to ±89°
  dew_arcball_rotate(arc.get(), 0.0f, 10.0f, 0.0f);

  constexpr double max_pitch = 89.0 * M_PI / 180.0;
  REQUIRE(arc->pitch == approx_abs(max_pitch, MARGIN));

  // Try negative
  dew_arcball_rotate(arc.get(), 0.0f, -20.0f, 0.0f);
  REQUIRE(arc->pitch == approx_abs(-max_pitch, MARGIN));
}

TEST_CASE("arcball pan moves center")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  double center_before[3];
  dew_arcball_get_center(arc.get(), center_before);

  dew_arcball_pan(arc.get(), 0.1f, 0.2f);

  double center_after[3];
  dew_arcball_get_center(arc.get(), center_after);

  // Center should have moved
  double dx = center_after[0] - center_before[0];
  double dy = center_after[1] - center_before[1];
  REQUIRE((std::abs(dx) > 0.01 || std::abs(dy) > 0.01));
}

TEST_CASE("arcball dolly moves center forward")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  double center_before[3];
  dew_arcball_get_center(arc.get(), center_before);

  dew_arcball_dolly(arc.get(), 0.1f);

  double center_after[3];
  dew_arcball_get_center(arc.get(), center_after);

  // Center should have shifted along the forward direction
  double dz = center_after[2] - center_before[2];
  REQUIRE(std::abs(dz) > 0.01);
}

TEST_CASE("arcball zoom changes distance")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));
  double initial_distance = arc->distance;

  // Positive zoom (zoom out)
  dew_arcball_zoom(arc.get(), 0.5f);
  REQUIRE(arc->distance == approx_abs(initial_distance * 1.5, MARGIN));

  // Negative zoom (zoom in)
  double current = arc->distance;
  dew_arcball_zoom(arc.get(), -0.3f);
  REQUIRE(arc->distance == approx_abs(current * 0.7, MARGIN));
}

TEST_CASE("arcball zoom clamps minimum")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 0.02};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  // Zoom in extremely
  dew_arcball_zoom(arc.get(), -0.999f);

  REQUIRE(arc->distance >= 0.01 - MARGIN);
}

TEST_CASE("arcball set up axis Z-up")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 10, 0};
  double center[] = {0, 0, 0};
  double up[] = {0, 0, 1};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  double new_up[] = {0, 0, 1};
  dew_arcball_set_up_axis(arc.get(), new_up);

  double arc_up[3];
  dew_arcball_get_up_axis(arc.get(), arc_up);
  REQUIRE(arc_up[0] == approx_abs(0.0, MARGIN));
  REQUIRE(arc_up[1] == approx_abs(0.0, MARGIN));
  REQUIRE(arc_up[2] == approx_abs(1.0, MARGIN));

  // View matrix should have been recomputed — verify by checking eye position
  double cam_eye[3];
  dew_camera_get_eye(cam.get(), cam_eye);
  double dist = std::sqrt(cam_eye[0] * cam_eye[0] + cam_eye[1] * cam_eye[1] + cam_eye[2] * cam_eye[2]);
  REQUIRE(dist == approx_abs(arc->distance, 0.01));
}

TEST_CASE("arcball orbits in any plane")
{
  const double ups[][3] = {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}, {0, 0, -1}, {0, -1, 0}, {-1, 0, 0}, {0.3, -0.2, 0.9}, {0.6, 0.7, -0.1}, {-0.9, 0.5, 0.4}};
  for (const auto &up : ups)
  {
    CAPTURE(up[0]);
    CAPTURE(up[1]);
    CAPTURE(up[2]);
    unique_camera cam(dew_camera_create());
    const glm::dvec3 normal = glm::normalize(glm::dvec3(up[0], up[1], up[2]));
    const glm::dvec3 middle(3, 4, 5);
    const glm::dvec3 from = middle + normal * 4.0 + glm::cross(normal, glm::dvec3(0.4, 0.5, 0.6)) * 9.0;
    const double start_center[3] = {0, 0, 0};
    const double z_up[3] = {0, 0, 1};
    dew_camera_look_at(cam.get(), glm::value_ptr(from), start_center, z_up);
    unique_arcball arc(dew_arcball_create(cam.get(), start_center));
    const double distance = glm::length(from - middle);

    dew_arcball_set_plane(arc.get(), glm::value_ptr(middle), up);
    auto eye = [&] {
      glm::dvec3 at;
      dew_camera_get_eye(cam.get(), glm::value_ptr(at));
      return at;
    };
    // The eye stayed and looks at the center, with the normal upwards on the screen and not to either side.
    CHECK(glm::length(eye() - from) < 1e-6);
    CHECK(glm::length(glm::dvec3(cam->view * glm::dvec4(middle, 1.0)) - glm::dvec3(0, 0, -distance)) < 1e-6);
    const glm::dvec3 up_on_screen = glm::dmat3(cam->view) * normal;
    CHECK(std::abs(up_on_screen.x) < 1e-9);
    CHECK(up_on_screen.y > 0.0);

    // Dragging sideways keeps the height above the plane, and a point on the near side follows the pointer.
    const glm::dvec3 across = from - middle - normal * glm::dot(from - middle, normal);
    const glm::dvec3 near_side = middle + across * 0.1;
    dew_arcball_rotate(arc.get(), 0.05f, 0.0f, 0.0f);
    CHECK(glm::dot(eye() - middle, normal) == approx_abs(glm::dot(from - middle, normal), 1e-6));
    CHECK(glm::length(eye() - middle) == approx_abs(distance, 1e-6));
    CHECK((cam->view * glm::dvec4(near_side, 1.0)).x > 0.0);
  }
}

TEST_CASE("arcball set plane seen straight on does not spin the picture")
{
  unique_camera cam(dew_camera_create());
  const double eye[3] = {0, -10, 0};
  const double center[3] = {0, 0, 0};
  const double z_up[3] = {0, 0, 1};
  dew_camera_look_at(cam.get(), eye, center, z_up);
  unique_arcball arc(dew_arcball_create(cam.get(), center));
  dew_arcball_set_up_axis(arc.get(), z_up);
  const glm::dmat4 before = cam->view;

  // A wall that the camera faces: its normal points at the eye.
  const double towards_eye[3] = {0.001, -1, 0.001};
  dew_arcball_set_plane(arc.get(), center, towards_eye);
  for (int column = 0; column < 3; column++)
    CHECK(glm::dot(glm::dvec3(glm::inverse(before)[column]), glm::dvec3(glm::inverse(cam->view)[column])) > std::cos(2.0 * M_PI / 180.0));

  // A direction of no length is no plane.
  const glm::dmat4 kept = cam->view;
  const double none[3] = {0, 0, 0};
  dew_arcball_set_plane(arc.get(), center, none);
  CHECK(cam->view == kept);

  // Reset goes back to the view from before, not to the plane.
  dew_arcball_reset(arc.get());
  for (int column = 0; column < 4; column++)
    CHECK(glm::length(cam->view[column] - before[column]) < 1e-9);
}

TEST_CASE("arcball flip plane looks at the plane from the other side")
{
  unique_camera cam(dew_camera_create());
  const glm::dvec3 from = {3, -6, 4};
  const glm::dvec3 middle = {1, 2, 0.5};
  const double z_up[3] = {0, 0, 1};
  dew_camera_look_at(cam.get(), glm::value_ptr(from), glm::value_ptr(middle), z_up);
  unique_arcball arc(dew_arcball_create(cam.get(), glm::value_ptr(middle)));
  const glm::dvec3 normal = glm::normalize(glm::dvec3(0.2, -0.1, 1.0));
  dew_arcball_set_plane(arc.get(), glm::value_ptr(middle), glm::value_ptr(normal));

  dew_arcball_flip_plane(arc.get());

  glm::dvec3 eye;
  dew_camera_get_eye(cam.get(), glm::value_ptr(eye));
  glm::dvec3 up;
  dew_arcball_get_up_axis(arc.get(), glm::value_ptr(up));
  const glm::dvec3 mirrored = from - 2.0 * glm::dot(from - middle, normal) * normal;
  CHECK(glm::length(eye - mirrored) < 1e-6);
  CHECK(glm::length(up + normal) < 1e-9);
  CHECK(glm::length(glm::dvec3(cam->view * glm::dvec4(middle, 1.0)) - glm::dvec3(0, 0, -glm::length(from - middle))) < 1e-6);
  CHECK((glm::dmat3(cam->view) * up).y > 0.0);

  dew_arcball_flip_plane(arc.get());
  dew_camera_get_eye(cam.get(), glm::value_ptr(eye));
  CHECK(glm::length(eye - from) < 1e-6);
}

TEST_CASE("arcball set view takes up an orbit from its eye, center and plane")
{
  const double z_up[3] = {0, 0, 1};
  const double ups[][3] = {{0, 0, 1}, {0, -1, 0}, {0.3, -0.2, 0.9}, {-0.9, 0.5, 0.4}};
  const float pitches[] = {0.0f, 0.2f, 0.45f, -0.45f};
  for (const auto &up : ups)
    for (const float pitch : pitches)
    {
      CAPTURE(up[0]);
      CAPTURE(up[1]);
      CAPTURE(up[2]);
      CAPTURE(pitch);
      unique_camera cam(dew_camera_create());
      const double start_eye[3] = {12, -7, 5};
      const double start_center[3] = {0, 0, 0};
      dew_camera_look_at(cam.get(), start_eye, start_center, z_up);
      unique_arcball arc(dew_arcball_create(cam.get(), start_center));
      dew_arcball_set_up_axis(arc.get(), z_up);
      const double middle[3] = {3, 4, 5};
      dew_arcball_set_plane(arc.get(), middle, up);
      dew_arcball_rotate(arc.get(), 0.3f, pitch, 0.0f);
      dew_arcball_pan(arc.get(), 0.1f, -0.2f);
      dew_arcball_zoom(arc.get(), 0.5f);

      double eye[3], center[3], plane_up[3];
      dew_camera_get_eye(cam.get(), eye);
      dew_arcball_get_center(arc.get(), center);
      dew_arcball_get_up_axis(arc.get(), plane_up);

      unique_camera other_cam(dew_camera_create());
      const double other_eye[3] = {-40, 3, 2};
      const double other_center[3] = {9, 9, 9};
      dew_camera_look_at(other_cam.get(), other_eye, other_center, z_up);
      unique_arcball other(dew_arcball_create(other_cam.get(), other_center));
      dew_arcball_set_up_axis(other.get(), z_up);

      dew_arcball_set_view(other.get(), eye, center, plane_up);

      for (int column = 0; column < 4; column++)
        CHECK(glm::length(other_cam->view[column] - cam->view[column]) < 1e-9);

      // It orbits on from there as the first one does.
      dew_arcball_rotate(arc.get(), -0.1f, 0.05f, 0.0f);
      dew_arcball_rotate(other.get(), -0.1f, 0.05f, 0.0f);
      dew_arcball_pan_ground(arc.get(), 0.2f, 0.1f);
      dew_arcball_pan_ground(other.get(), 0.2f, 0.1f);
      for (int column = 0; column < 4; column++)
        CHECK(glm::length(other_cam->view[column] - cam->view[column]) < 1e-9);
    }
}

TEST_CASE("arcball reset restores the initial fitted view")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  // Capture the initial ("home") view the arcball was created at.
  double view_home[16];
  dew_camera_get_view_matrix(cam.get(), view_home);

  // Rotate to a new orientation — the view must actually change.
  dew_arcball_rotate(arc.get(), 0.3f, 0.2f, 0.0f);
  double view_rotated[16];
  dew_camera_get_view_matrix(cam.get(), view_rotated);
  bool changed = false;
  for (int i = 0; i < 16; i++)
    if (std::abs(view_rotated[i] - view_home[i]) > 1e-3)
      changed = true;
  REQUIRE(changed);

  // Reset restores the initial fitted view (not a no-op re-derivation of the current one).
  dew_arcball_reset(arc.get());

  double view_after[16];
  dew_camera_get_view_matrix(cam.get(), view_after);

  for (int i = 0; i < 16; i++)
    REQUIRE(view_after[i] == approx_abs(view_home[i], 1e-4));
}

TEST_CASE("arcball get center and up axis")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {5, 3, 2};
  double center[] = {1, 2, 3};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  unique_arcball arc(dew_arcball_create(cam.get(), center));

  double arc_center[3];
  dew_arcball_get_center(arc.get(), arc_center);
  REQUIRE(arc_center[0] == approx_abs(1.0, MARGIN));
  REQUIRE(arc_center[1] == approx_abs(2.0, MARGIN));
  REQUIRE(arc_center[2] == approx_abs(3.0, MARGIN));

  double arc_up[3];
  dew_arcball_get_up_axis(arc.get(), arc_up);
  REQUIRE(arc_up[0] == approx_abs(0.0, MARGIN));
  REQUIRE(arc_up[1] == approx_abs(1.0, MARGIN));
  REQUIRE(arc_up[2] == approx_abs(0.0, MARGIN));
}

TEST_CASE("dew_camera_get_eye")
{
  unique_camera cam(dew_camera_create());
  double eye_in[] = {5, 0, 0};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye_in, center, up);

  double eye_out[3];
  dew_camera_get_eye(cam.get(), eye_out);
  REQUIRE(eye_out[0] == approx_abs(5.0, MARGIN));
  REQUIRE(eye_out[1] == approx_abs(0.0, MARGIN));
  REQUIRE(eye_out[2] == approx_abs(0.0, MARGIN));
}

TEST_CASE("dew_camera_get_forward")
{
  unique_camera cam(dew_camera_create());
  double eye[] = {0, 0, 10};
  double center[] = {0, 0, 0};
  double up[] = {0, 1, 0};
  dew_camera_look_at(cam.get(), eye, center, up);

  double forward[3];
  dew_camera_get_forward(cam.get(), forward);
  REQUIRE(forward[0] == approx_abs(0.0, MARGIN));
  REQUIRE(forward[1] == approx_abs(0.0, MARGIN));
  REQUIRE(forward[2] == approx_abs(-1.0, MARGIN));
}

namespace
{
// Over a tilted plane, looking down at it from the side.
struct over_a_plane_t
{
  unique_camera camera{dew_camera_create()};
  double center[3] = {500, -200, 30};
  double up[3] = {0.1, -0.2, 0.97};
  unique_arcball arcball;

  over_a_plane_t()
  {
    dew_camera_set_perspective(camera.get(), 0.8, 1600, 900, 0.1, 100000);
    const double eye[3] = {480, -290, 90};
    dew_camera_look_at(camera.get(), eye, center, up);
    arcball.reset(dew_arcball_create(camera.get(), center));
    dew_arcball_set_view(arcball.get(), eye, center, up);
  }
  // Where the picture has a place in the world.
  [[nodiscard]] glm::dvec2 seen(const glm::dvec3 &at) const
  {
    const glm::dvec4 clip = camera->projection * camera->view * glm::dvec4(at, 1.0);
    return {clip.x / clip.w, clip.y / clip.w};
  }
  [[nodiscard]] double off_plane(const glm::dvec3 &at) const
  {
    return glm::dot(at - glm::dvec3(center[0], center[1], center[2]), glm::normalize(glm::dvec3(up[0], up[1], up[2])));
  }
  // A place on the plane that is off its center.
  [[nodiscard]] glm::dvec3 on_plane(double a, double b) const
  {
    const glm::dvec3 n = glm::normalize(glm::dvec3(up[0], up[1], up[2]));
    const glm::dvec3 u = glm::normalize(glm::cross(n, glm::dvec3(1, 0, 0)));
    return glm::dvec3(center[0], center[1], center[2]) + u * a + glm::cross(n, u) * b;
  }
};
} // namespace

TEST_CASE("arcball: a drag has the point that was taken hold of under the pointer")
{
  const over_a_plane_t scene;
  const double distance = scene.arcball->distance, yaw = scene.arcball->yaw, pitch = scene.arcball->pitch;
  // Off the plane, as terrain is.
  const glm::dvec3 held = scene.on_plane(12, -20) + glm::normalize(glm::dvec3(scene.up[0], scene.up[1], scene.up[2])) * 8.0;
  glm::dvec2 pointer(0);
  for (int i = 0; i < 2000; i++)
  {
    pointer = {0.7 * std::sin(i * 0.05), 0.5 * std::cos(i * 0.03) - 0.3};
    dew_arcball_drag_point(scene.arcball.get(), &held.x, pointer.x, pointer.y);
  }
  CHECK(scene.seen(held).x == approx_abs(pointer.x, MARGIN));
  CHECK(scene.seen(held).y == approx_abs(pointer.y, MARGIN));
  CHECK(scene.off_plane(scene.arcball->center) == approx_abs(0.0, MARGIN));
  CHECK(scene.arcball->distance == approx_abs(distance, MARGIN));
  CHECK(scene.arcball->yaw == approx_abs(yaw, MARGIN));
  CHECK(scene.arcball->pitch == approx_abs(pitch, MARGIN));
}

TEST_CASE("arcball: no small step of a drag is a long one on the ground, at the horizon and above it either")
{
  const over_a_plane_t scene;
  dew_arcball_rotate(scene.arcball.get(), 0.0f, float((-0.15 - scene.arcball->pitch) / M_PI), 0.0f);
  const glm::dvec3 held = scene.arcball->center;
  const double step = 0.002;
  const auto moved = [&](double y) {
    const glm::dvec3 before = scene.arcball->center;
    dew_arcball_drag_point(scene.arcball.get(), &held.x, 0.1, y);
    return glm::length(scene.arcball->center - before);
  };
  moved(0.0);
  const double in_the_middle = moved(step);
  double longest = 0.0;
  for (double y = 2 * step; y < 1.0; y += step)
    longest = std::max(longest, moved(y));
  CHECK(in_the_middle > 0.0);
  CHECK(longest < in_the_middle * 5.0);
  // And it is back where it was when the pointer is.
  moved(0.0);
  CHECK(scene.seen(held).x == approx_abs(0.1, MARGIN));
  CHECK(scene.seen(held).y == approx_abs(0.0, MARGIN));
}

TEST_CASE("arcball: a zoom goes to the point, which stays where it is seen, and the plane keeps its height")
{
  const over_a_plane_t scene;
  const glm::dvec3 up = glm::normalize(glm::dvec3(scene.up[0], scene.up[1], scene.up[2]));
  const auto eye = [&] { return glm::dvec3(glm::inverse(scene.camera->view)[3]); };
  const glm::dvec3 above = scene.on_plane(-15, 25) + up * 6.0;
  const glm::dvec2 pointer = scene.seen(above);
  double off = glm::length(eye() - above);
  for (const float by : {-0.3f, -0.2f, 0.4f, -0.5f, 3.0f})
  {
    dew_arcball_zoom_to(scene.arcball.get(), by, &above.x);
    off *= 1.0 + double(by);
    CHECK(glm::length(eye() - above) == approx_abs(off, 1e-3));
    CHECK(scene.seen(above).x == approx_abs(pointer.x, MARGIN));
    CHECK(scene.seen(above).y == approx_abs(pointer.y, MARGIN));
    CHECK(scene.off_plane(scene.arcball->center) == approx_abs(0.0, MARGIN));
  }
  // To one below the plane, the plane goes along once the camera is through it.
  const glm::dvec3 below = scene.on_plane(5, 5) - up * 40.0;
  const glm::dvec2 at = scene.seen(below);
  for (int i = 0; i < 60; i++)
    dew_arcball_zoom_to(scene.arcball.get(), -0.2f, &below.x);
  CHECK(glm::length(eye() - below) < 0.1);
  CHECK(glm::length(eye() - below) >= 0.01);
  CHECK(scene.seen(below).x == approx_abs(at.x, 1e-3));
  CHECK(scene.seen(below).y == approx_abs(at.y, 1e-3));
  CHECK(scene.off_plane(scene.arcball->center) == approx_abs(-40.0, 0.1));
  CHECK(scene.arcball->distance > 0.0);
}

TEST_CASE("arcball: the plane is raised with the camera, or put through a point with the picture as it was")
{
  const over_a_plane_t scene;
  const auto eye = [&] { return glm::dvec3(glm::inverse(scene.camera->view)[3]); };
  const glm::dvec3 before = eye();
  dew_arcball_raise_plane(scene.arcball.get(), 7.0);
  CHECK(scene.off_plane(scene.arcball->center) == approx_abs(7.0, MARGIN));
  CHECK(scene.off_plane(eye()) == approx_abs(scene.off_plane(before) + 7.0, MARGIN));

  const auto through = [&](double height) {
    const glm::dvec3 point = scene.on_plane(40, 10) + glm::normalize(glm::dvec3(scene.up[0], scene.up[1], scene.up[2])) * height;
    dew_arcball_put_plane_through(scene.arcball.get(), &point.x);
  };
  const glm::dmat4 view = scene.camera->view;
  through(-12.0);
  CHECK(scene.off_plane(scene.arcball->center) == approx_abs(-12.0, MARGIN));
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK(scene.camera->view[c][r] == approx_abs(view[c][r], MARGIN));
  // Above the camera: it goes up with the plane.
  through(500.0);
  CHECK(scene.off_plane(scene.arcball->center) == approx_abs(500.0, MARGIN));
  CHECK(scene.off_plane(eye()) > 500.0);
}
