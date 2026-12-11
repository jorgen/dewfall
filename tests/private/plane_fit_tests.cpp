// The viewer's plane fit (examples/renderer/plane_fit.h), which turns the points of a picked area into the plane the
// camera orbits in.
#include <doctest/doctest.h>

#include "plane_fit.h"

#include <cstdint>

namespace
{
// 0 to 1, the same on every platform.
struct random_t
{
  uint32_t state = 12345;
  double operator()()
  {
    state = state * 1664525u + 1013904223u;
    return double(state >> 8) / double(1u << 24);
  }
};

vec3d_t normalized(const vec3d_t &v)
{
  const double length = std::sqrt(plane_fit_detail::dot(v, v));
  return {v[0] / length, v[1] / length, v[2] / length};
}

// Points within 1 of `middle` along the plane with that normal, and up to `noise` off it.
std::vector<vec3d_t> plane_points(const vec3d_t &middle, const vec3d_t &normal, size_t count, double noise, random_t &random)
{
  const vec3d_t other = std::abs(normal[0]) < 0.9 ? vec3d_t{1, 0, 0} : vec3d_t{0, 1, 0};
  const vec3d_t u = normalized({normal[1] * other[2] - normal[2] * other[1], normal[2] * other[0] - normal[0] * other[2], normal[0] * other[1] - normal[1] * other[0]});
  const vec3d_t v = {normal[1] * u[2] - normal[2] * u[1], normal[2] * u[0] - normal[0] * u[2], normal[0] * u[1] - normal[1] * u[0]};
  std::vector<vec3d_t> points;
  for (size_t i = 0; i < count; i++)
  {
    const double a = random() * 2 - 1, b = random() * 2 - 1, c = (random() * 2 - 1) * noise;
    points.push_back({middle[0] + u[0] * a + v[0] * b + normal[0] * c, middle[1] + u[1] * a + v[1] * b + normal[1] * c, middle[2] + u[2] * a + v[2] * b + normal[2] * c});
  }
  return points;
}

double degrees_between(const vec3d_t &a, const vec3d_t &b)
{
  return std::acos(std::min(std::abs(plane_fit_detail::dot(a, b)), 1.0)) * 180.0 / 3.14159265358979323846;
}
} // namespace

TEST_CASE("plane fit: finds the plane of noisy points, far from the origin too")
{
  random_t random;
  for (const vec3d_t &direction : {vec3d_t{0, 0, 1}, vec3d_t{1, 0, 0}, vec3d_t{0, 1, 0}, vec3d_t{0.3, -0.2, 0.9}, vec3d_t{-1, 1, 0.01}})
  {
    const vec3d_t normal = normalized(direction);
    const vec3d_t middle = {500000.0, 6700000.0, 120.0};
    const auto plane = fit_plane(plane_points(middle, normal, 5000, 0.01, random));
    REQUIRE(plane);
    CHECK(degrees_between(plane->normal, normal) < 0.1);
    CHECK(std::abs(plane_fit_detail::dot(plane->normal, {plane->center[0] - middle[0], plane->center[1] - middle[1], plane->center[2] - middle[2]})) < 0.001);
    CHECK(plane->spread == doctest::Approx(0.01 / std::sqrt(3.0)).epsilon(0.05));
  }
}

TEST_CASE("plane fit: points exactly in a plane are all used")
{
  random_t random;
  const auto plane = fit_plane(plane_points({1, 2, 3}, normalized({1, 2, 3}), 500, 0.0, random));
  REQUIRE(plane);
  CHECK(plane->used == 500);
  CHECK(degrees_between(plane->normal, normalized({1, 2, 3})) < 1e-5);
}

TEST_CASE("plane fit: what is seen past the surface does not tilt it")
{
  random_t random;
  const vec3d_t normal = normalized({0.1, 0.2, 1.0});
  auto points = plane_points({0, 0, 0}, normal, 4000, 0.005, random);
  // A quarter as many, to one side and well behind.
  const auto behind = plane_points({2, 0, -5}, normalized({1, 0, 0.2}), 1000, 0.5, random);
  points.insert(points.end(), behind.begin(), behind.end());
  const auto plane = fit_plane(points);
  REQUIRE(plane);
  CHECK(degrees_between(plane->normal, normal) < 0.2);
  CHECK(plane->used > 3800);
  CHECK(plane->used < 4100);
}

TEST_CASE("plane fit: a curved surface gives its average plane, not that of a part of it")
{
  // A quarter of a wave: flat at one end and steep at the other.
  random_t random;
  std::vector<vec3d_t> points;
  for (int i = 0; i < 5000; i++)
  {
    const double x = random(), y = random();
    points.push_back({x, y, std::sin(x * 1.5)});
  }
  const auto plane = fit_plane(points);
  REQUIRE(plane);
  CHECK(plane->used > 4800);
  // The least squares slope of that along x: 12 times the integral of (x - 1/2) sin(1.5 x).
  const double slope = 12.0 * ((std::sin(1.5) / 2.25 - std::cos(1.5) / 1.5) - 0.5 * (1.0 - std::cos(1.5)) / 1.5);
  CHECK(degrees_between(plane->normal, normalized({-slope, 0, 1})) < 3.0);
}

TEST_CASE("plane fit: points that make out no plane give none")
{
  CHECK_FALSE(fit_plane({}));
  CHECK_FALSE(fit_plane(std::vector<vec3d_t>(100, vec3d_t{1, 2, 3})));
  std::vector<vec3d_t> line;
  for (int i = 0; i < 100; i++)
    line.push_back({double(i), double(i) * 2, 5.0});
  CHECK_FALSE(fit_plane(line));
  random_t random;
  CHECK_FALSE(fit_plane(plane_points({0, 0, 0}, {0, 0, 1}, 15, 0.0, random)));
}
