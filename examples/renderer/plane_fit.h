#ifndef RENDERER_EXAMPLE_PLANE_FIT_H
#define RENDERER_EXAMPLE_PLANE_FIT_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <random>
#include <utility>
#include <vector>

using vec3d_t = std::array<double, 3>;

struct fitted_plane_t
{
  // The middle of the points the plane was fitted to, which it goes through.
  vec3d_t center{};
  // Of length 1; which of the plane's two sides it points to means nothing.
  vec3d_t normal{};
  // How many of the points it was fitted to, and how far they are from it: the root of the mean square.
  size_t used = 0;
  double spread = 0;
};

namespace plane_fit_detail
{
inline double dot(const vec3d_t &a, const vec3d_t &b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// The eigenvalues of a symmetric matrix in ascending order and, as the rows of `vectors`, their directions (Jacobi).
inline void eigen(double (&m)[3][3], double (&values)[3], vec3d_t (&vectors)[3])
{
  double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int sweep = 0; sweep < 32; sweep++)
  {
    const double off = m[0][1] * m[0][1] + m[0][2] * m[0][2] + m[1][2] * m[1][2];
    const double on = m[0][0] * m[0][0] + m[1][1] * m[1][1] + m[2][2] * m[2][2];
    if (!(off > on * 1e-30))
      break;
    for (int p = 0; p < 2; p++)
      for (int q = p + 1; q < 3; q++)
      {
        if (m[p][q] == 0.0)
          continue;
        const double theta = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
        const double t = (theta < 0.0 ? -1.0 : 1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
        const double c = 1.0 / std::sqrt(t * t + 1.0);
        const double s = t * c;
        for (int k = 0; k < 3; k++)
        {
          const double a = m[k][p], b = m[k][q];
          m[k][p] = c * a - s * b;
          m[k][q] = s * a + c * b;
        }
        for (int k = 0; k < 3; k++)
        {
          const double a = m[p][k], b = m[q][k];
          m[p][k] = c * a - s * b;
          m[q][k] = s * a + c * b;
        }
        for (int k = 0; k < 3; k++)
        {
          const double a = v[k][p], b = v[k][q];
          v[k][p] = c * a - s * b;
          v[k][q] = s * a + c * b;
        }
      }
  }
  int order[3] = {0, 1, 2};
  std::sort(order, order + 3, [&m](int a, int b) { return m[a][a] < m[b][b]; });
  for (int i = 0; i < 3; i++)
  {
    values[i] = m[order[i]][order[i]];
    vectors[i] = {v[0][order[i]], v[1][order[i]], v[2][order[i]]};
  }
}

inline double distance(const fitted_plane_t &plane, const vec3d_t &point)
{
  return std::abs(dot(plane.normal, {point[0] - plane.center[0], point[1] - plane.center[1], point[2] - plane.center[2]}));
}

inline double median(std::vector<double> values)
{
  const auto middle = values.begin() + std::ptrdiff_t(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

inline double median_distance(const fitted_plane_t &plane, const std::vector<vec3d_t> &points)
{
  std::vector<double> distances(points.size());
  std::transform(points.begin(), points.end(), distances.begin(), [&plane](const vec3d_t &point) { return distance(plane, point); });
  return median(std::move(distances));
}

// The least squares plane of the `kept` points, and then again of those within a few times the median distance of it,
// until those are the same ones.
inline std::optional<fitted_plane_t> refine(const std::vector<vec3d_t> &points, std::vector<unsigned char> kept)
{
  constexpr size_t fewest = 16;
  // 2.5 standard deviations, were the distances normally distributed.
  constexpr double medians = 2.5 * 1.4826;
  fitted_plane_t plane;
  for (int round = 0; round < 20; round++)
  {
    // Relative to the first point, so that coordinates far from 0 keep their precision.
    vec3d_t sum{};
    size_t used = 0;
    for (size_t i = 0; i < points.size(); i++)
    {
      if (!kept[i])
        continue;
      for (size_t n = 0; n < 3; n++)
        sum[n] += points[i][n] - points[0][n];
      used++;
    }
    if (used < fewest)
      return std::nullopt;
    for (size_t n = 0; n < 3; n++)
      plane.center[n] = points[0][n] + sum[n] / double(used);

    double covariance[3][3] = {};
    for (size_t i = 0; i < points.size(); i++)
    {
      if (!kept[i])
        continue;
      const vec3d_t d = {points[i][0] - plane.center[0], points[i][1] - plane.center[1], points[i][2] - plane.center[2]};
      for (size_t a = 0; a < 3; a++)
        for (size_t b = 0; b < 3; b++)
          covariance[a][b] += d[a] * d[b] / double(used);
    }
    double values[3];
    vec3d_t vectors[3];
    eigen(covariance, values, vectors);
    if (!(values[1] > values[2] * 1e-6))
      return std::nullopt;
    plane.normal = vectors[0];
    plane.used = used;
    plane.spread = std::sqrt(std::max(values[0], 0.0));

    // Not below what rounding leaves of points that are exactly in a plane.
    const double limit = std::max(median_distance(plane, points) * medians, std::sqrt(values[2]) * 1e-6);
    bool changed = false;
    for (size_t i = 0; i < points.size(); i++)
    {
      const unsigned char keep = distance(plane, points[i]) <= limit;
      changed |= keep != kept[i];
      kept[i] = keep;
    }
    if (!changed)
      break;
  }
  return plane;
}

// Of the planes through three of the points, tried at random, the one that half of the points are closest to: what is
// far off has no say in it, up to half of the points.
inline std::optional<fitted_plane_t> sampled(const std::vector<vec3d_t> &points)
{
  std::vector<vec3d_t> some;
  const size_t step = std::max<size_t>(points.size() / 1000, 1);
  for (size_t i = 0; i < points.size(); i += step)
    some.push_back(points[i]);
  std::optional<fitted_plane_t> best;
  double best_median = 0;
  std::minstd_rand random;
  for (int i = 0; i < 100; i++)
  {
    const vec3d_t &a = some[random() % some.size()], &b = some[random() % some.size()], &c = some[random() % some.size()];
    const vec3d_t u = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    vec3d_t normal = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const double length = std::sqrt(dot(normal, normal));
    if (!(length > 1e-9 * std::sqrt(dot(u, u) * dot(v, v))) || !(length > 0.0))
      continue;
    for (double &n : normal)
      n /= length;
    const fitted_plane_t plane{.center = a, .normal = normal};
    const double off = median_distance(plane, some);
    if (!best || off < best_median)
    {
      best = plane;
      best_median = off;
    }
  }
  return best;
}
} // namespace plane_fit_detail

// The average plane of the points: the one they lie closest to, in the least squares sense, but for the few that are
// far off it. Nothing where the points do not make out a plane: too few, or all on a line.
inline std::optional<fitted_plane_t> fit_plane(const std::vector<vec3d_t> &points)
{
  using namespace plane_fit_detail;
  if (points.empty())
    return std::nullopt;
  auto average = refine(points, std::vector<unsigned char>(points.size(), 1));
  if (!average)
    return average;
  // What is seen past the edge of a surface, far behind it, can tilt the average so much that it is no longer what
  // stands out. Then most points are far closer to some other plane. On a surface that is merely curved none is that
  // much closer, and its average is what is asked for.
  if (const auto start = sampled(points))
  {
    const double off = median_distance(*start, points);
    if (off * 4.0 < median_distance(*average, points))
    {
      std::vector<unsigned char> kept(points.size());
      std::transform(points.begin(), points.end(), kept.begin(), [&](const vec3d_t &point) { return static_cast<unsigned char>(distance(*start, point) <= off * 4.0); });
      if (auto majority = refine(points, std::move(kept)))
        return majority;
    }
  }
  return average;
}

#endif // RENDERER_EXAMPLE_PLANE_FIT_H
