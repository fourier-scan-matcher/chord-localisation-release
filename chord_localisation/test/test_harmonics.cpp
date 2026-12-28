// Copyright 2026 Alexandros Filotheou
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>
#include <random>
#include <thread>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/harmonics.hpp"

namespace chord_localisation::test
{
namespace
{

using Harmonics = std::vector<std::complex<double>>;

constexpr double pi = std::numbers::pi;

/** @brief The highest harmonic of the Jacobians under test. */
constexpr std::size_t max_harmonic = 64;
/** @brief The rays of their scans. The harmonics grow with this number and the
 * sampling error does not. */
constexpr std::size_t jacobian_ray_count = 36000;

/** @brief Returns harmonics 0 to K of some values. */
Harmonics harmonicsOf(const std::vector<double>& values, std::size_t highest,
  HarmonicTransform& transform)
{
  Harmonics harmonics(highest + 1);
  transform.compute(values, harmonics);
  return harmonics;
}

/** @brief Returns the products of the entries of two scans. */
std::vector<double> product(const std::vector<double>& a,
  const std::vector<double>& b)
{
  std::vector<double> result(a.size());
  std::transform(a.begin(), a.end(), b.begin(), result.begin(),
    std::multiplies<double>());
  return result;
}

/** @brief Returns the slopes of a scan. */
ScanSlopes slopesOf(const std::vector<double>& ranges, double limit_m)
{
  ScanSlopes slopes{std::vector<double>(ranges.size()),
    std::vector<double>(ranges.size())};
  limitedSlopes(ranges, limit_m, slopes);
  return slopes;
}

/** @brief Returns a function of a pose that gives one value per ray. */
using RayValues = std::function<std::vector<double>(const Pose&)>;

/** @brief Returns the central differences over a step of the harmonics of
 * values that depend on a pose. */
HarmonicJacobian centralDifferences(const Pose& pose, const RayValues& valuesAt,
  double step, HarmonicTransform& transform)
{
  const std::vector<Pose> steps{
    {step, 0.0, 0.0}, {0.0, step, 0.0}, {0.0, 0.0, step}};
  const auto harmonicsAt = [&](double sign, const Pose& d)
  {
    const Pose moved{pose.x + sign * d.x, pose.y + sign * d.y,
      pose.heading + sign * d.heading};
    return harmonicsOf(valuesAt(moved), max_harmonic, transform);
  };

  HarmonicJacobian jacobian(max_harmonic + 1, 3);
  for (std::size_t column = 0; column < steps.size(); ++column)
  {
    const Harmonics ahead = harmonicsAt(1.0, steps[column]);
    const Harmonics behind = harmonicsAt(-1.0, steps[column]);
    for (std::size_t k = 0; k <= max_harmonic; ++k)
    {
      jacobian(k, column) = (ahead[k] - behind[k]) / (2.0 * step);
    }
  }
  return jacobian;
}

/** @brief The largest error of each column of a Jacobian. */
struct ColumnError
{
  double position;
  double heading;
};

/**
 * @brief Returns the most by which the corners of the irregular room can
 * bring a sum over rays away from its integral.
 *
 * @details The derivative of the scan jumps at a corner, by the change of the
 * slope t times 1 for the position, and times the range d of the corner for
 * the heading. A sum over evenly spaced rays misses the integral by at most
 * half of each jump, so the bounds are the halves of the sums of `|t2 - t1|`
 * and of `d * |t2 - t1|`. They do not grow with the ray count, while the
 * harmonics do. The slope t is the tangent of the angle between the ray and
 * the normal of the wall.
 */
ColumnError samplingError(const Pose& pose)
{
  const Polygon room = irregularRoom();
  ColumnError error{0.0, 0.0};
  for (std::size_t i = 0; i < room.size(); ++i)
  {
    const Point& before = room[(i + room.size() - 1) % room.size()];
    const Point& corner = room[i];
    const Point& after = room[(i + 1) % room.size()];
    const double bearing =
      std::atan2(corner.y - pose.y, corner.x - pose.x);
    const double normal_before =
      std::atan2(-(corner.x - before.x), corner.y - before.y);
    const double normal_after =
      std::atan2(-(after.x - corner.x), after.y - corner.y);
    const double half_jump = std::abs(std::tan(bearing - normal_after) -
      std::tan(bearing - normal_before)) / 2.0;
    error.position += half_jump;
    error.heading +=
      half_jump * std::hypot(corner.x - pose.x, corner.y - pose.y);
  }
  return error;
}

/** @brief Expects two Jacobians to agree to within an error per column. */
void expectAgreement(const HarmonicJacobian& actual,
  const HarmonicJacobian& expected, const ColumnError& tolerance)
{
  ASSERT_EQ(actual.rows(), expected.rows());
  for (Eigen::Index k = 0; k < expected.rows(); ++k)
  {
    EXPECT_LE(std::abs(actual(k, 0) - expected(k, 0)), tolerance.position)
      << "x of harmonic " << k;
    EXPECT_LE(std::abs(actual(k, 1) - expected(k, 1)), tolerance.position)
      << "y of harmonic " << k;
    EXPECT_LE(std::abs(actual(k, 2) - expected(k, 2)), tolerance.heading)
      << "heading of harmonic " << k;
  }
}

struct TransformSize
{
  std::size_t ray_count;
  std::size_t harmonic_count;
};

class HarmonicTransformSizes : public ::testing::TestWithParam<TransformSize>
{
};

/**
 * @brief Every harmonic is the sum of `v_i * exp(-j * 2 * pi * k * i / n)`,
 * which the test adds up term by term.
 */
TEST_P(HarmonicTransformSizes, EqualsDirectSum)
{
  const auto [ray_count, harmonic_count] = GetParam();
  const double longest_m = 10.0;
  std::mt19937_64 engine(1);
  std::uniform_real_distribution<double> range(0.0, longest_m);
  std::vector<double> values(ray_count);
  std::generate(values.begin(), values.end(), [&] { return range(engine); });
  const double rounding = 1e-12 * longest_m * static_cast<double>(ray_count);

  HarmonicTransform transform(ray_count);
  const Harmonics harmonics =
    harmonicsOf(values, harmonic_count - 1, transform);

  for (std::size_t k = 0; k < harmonic_count; ++k)
  {
    std::complex<double> sum = 0.0;
    for (std::size_t i = 0; i < ray_count; ++i)
    {
      const double angle = static_cast<double>(k * i) * raySpacing(ray_count);
      sum += values[i] * std::polar(1.0, -angle);
    }
    EXPECT_LE(std::abs(harmonics[k] - sum), rounding) << "harmonic " << k;
  }
}

INSTANTIATE_TEST_SUITE_P(Sizes, HarmonicTransformSizes, ::testing::Values(
  TransformSize{360, 65}, TransformSize{360, 360 / 2 + 1},
  TransformSize{45, 45 / 2 + 1}, TransformSize{8, 1}));

class SlopesOnFlatWall : public ::testing::TestWithParam<std::size_t>
{
};

/**
 * @brief On a flat wall the relative slope is the tangent of the angle between
 * the ray and the normal of the wall, and the slope is the range times that,
 * however small the limit is. At the centre of a square both follow from the
 * bearing alone.
 *
 * @details The tolerance is the error of a central difference of a function f
 * over the ray spacing s, which is `s^2 / 6 * max |f'''|`. For the relative
 * slope f is `-ln cos a`, whose third derivative is `2 * tan a / cos^2 a`. For
 * the slope f is `h / cos a` at the distance h from the wall, whose third
 * derivative is `h * (tan^3 a + 5 * tan a / cos^2 a) / cos a`. Both grow up to
 * the corners of the square at 45 degrees. The change to the last ray before a
 * corner may be cut, so the two rays beside a corner are left out.
 */
TEST_P(SlopesOnFlatWall, FollowAngleToNormal)
{
  const std::size_t ray_count = GetParam();
  const double side_m = 4.0;
  const double distance_m = side_m / 2.0;
  const double small_limit_m = 1e-4;
  const Pose centre{distance_m, distance_m, 0.3};
  const double quarter_turn = pi / 2.0;
  const double corner_angle = pi / 4.0;
  const double spacing = raySpacing(ray_count);
  const double tangent = std::tan(corner_angle);
  const double cosine = std::cos(corner_angle);
  const double error = spacing * spacing / 6.0;
  const double relative_tolerance =
    error * 2.0 * tangent / (cosine * cosine);
  const double tolerance = error * distance_m *
    (std::pow(tangent, 3) + 5.0 * tangent / (cosine * cosine)) / cosine;

  const ScanSlopes slopes = slopesOf(
    scanAt(centre, rectangle(side_m, side_m), ray_count), small_limit_m);

  std::size_t rays_checked = 0;
  for (std::size_t i = 0; i < ray_count; ++i)
  {
    const double angle_to_normal = std::remainder(
      rayBearing(i, ray_count, centre.heading), quarter_turn);
    if (std::abs(angle_to_normal) + 2.0 * spacing < corner_angle)
    {
      EXPECT_NEAR(slopes.relative[i], std::tan(angle_to_normal),
        relative_tolerance) << "ray " << i;
      EXPECT_NEAR(slopes.range[i], distance_m * std::tan(angle_to_normal) /
        std::cos(angle_to_normal), tolerance) << "ray " << i;
      ++rays_checked;
    }
  }
  const std::size_t corner_count = 4;
  const std::size_t rays_beside_corner = 4;
  EXPECT_GE(rays_checked, ray_count - corner_count * rays_beside_corner);
}

INSTANTIATE_TEST_SUITE_P(RayCounts, SlopesOnFlatWall,
  ::testing::Values(360, 3600));

/** @brief The poses in the irregular room at which Jacobians are taken. */
const auto jacobian_poses = ::testing::Values(
  Pose{2.6, 1.9, 0.0}, Pose{1.4, 1.1, 0.7}, Pose{4.3, 2.4, -2.5});

/** @brief Returns the weight of one ray of a scan, which is at most 1. */
using WeightFunction = double (*)(std::size_t ray, std::size_t ray_count);

double unitWeight(std::size_t, std::size_t)
{
  return 1.0;
}

double risingWeight(std::size_t ray, std::size_t ray_count)
{
  return static_cast<double>(ray + 1) / static_cast<double>(ray_count);
}

class RayJacobian :
  public ::testing::TestWithParam<std::tuple<Pose, WeightFunction>>
{
};

/**
 * @brief The ray Jacobian equals the central differences of the harmonics of
 * the weighted scan, to within the sampling error that samplingError derives,
 * which holds for weights of at most 1.
 */
TEST_P(RayJacobian, EqualsCentralDifferencesOfWeightedScan)
{
  const auto [pose, weight] = GetParam();
  HarmonicTransform transform(jacobian_ray_count);
  std::vector<double> weights(jacobian_ray_count);
  for (std::size_t i = 0; i < weights.size(); ++i)
  {
    weights[i] = weight(i, weights.size());
  }
  const double no_limit = std::numeric_limits<double>::infinity();
  const double step = 1e-5;
  const RayValues weightedScan = [&weights](const Pose& moved)
  {
    return product(weights,
      scanAt(moved, irregularRoom(), weights.size()));
  };

  expectAgreement(
    rayJacobian(
      slopesOf(scanAt(pose, irregularRoom(), jacobian_ray_count), no_limit),
      pose.heading, weights, max_harmonic, transform),
    centralDifferences(pose, weightedScan, step, transform),
    samplingError(pose));
}

INSTANTIATE_TEST_SUITE_P(PosesAndWeights, RayJacobian, ::testing::Combine(
  jacobian_poses, ::testing::Values(&unitWeight, &risingWeight)));

/**
 * @brief Where a pillar hides a wall, the ray Jacobian equals the central
 * differences of the harmonics of the limited difference from the scan of the
 * same pose.
 *
 * @details The limit lies above every change of a range on one wall over the
 * step, and far below the jumps at the pillar. A move by the step carries each
 * jump over several rays, and a sum over rays places the jump to within one
 * ray before and after the move. So it misses at most
 * `2 * limit / (2 * step)` for each of the two jumps, and for the heading as
 * much, on top of the sampling error at the corners.
 */
TEST(RayJacobianAtPillar, EqualsCentralDifferencesOfLimitedDifferences)
{
  const double limit_m = 0.05;
  const double step = 2e-3;
  const double jump_count = 2.0;
  const Polygon pillar{{3.4, 1.7}, {3.6, 1.7}, {3.6, 1.9}, {3.4, 1.9}};
  const Pose pose{2.0, 1.8, 0.4};
  HarmonicTransform transform(jacobian_ray_count);
  const auto scanBesidePillar = [&pillar](const Pose& from)
  {
    std::vector<double> scan =
      scanAt(from, irregularRoom(), jacobian_ray_count);
    std::ranges::transform(scan, scanAt(from, pillar, jacobian_ray_count),
      scan.begin(), [](double a, double b) { return std::min(a, b); });
    return scan;
  };
  const std::vector<double> scan = scanBesidePillar(pose);
  const RayValues limitedScan = [&](const Pose& moved)
  {
    std::vector<double> values = scanBesidePillar(moved);
    std::ranges::transform(values, scan, values.begin(),
      [limit_m](double range, double other)
      {
        return std::clamp(range - other, -limit_m, limit_m);
      });
    return values;
  };
  const std::vector<double> unit_weights(jacobian_ray_count, 1.0);

  ColumnError tolerance = samplingError(pose);
  tolerance.position += jump_count * limit_m / step;
  tolerance.heading += jump_count * limit_m / step;
  expectAgreement(
    rayJacobian(slopesOf(scan, limit_m), pose.heading, unit_weights,
      max_harmonic, transform),
    centralDifferences(pose, limitedScan, step, transform), tolerance);
}

/** @brief Transforms may be made and destroyed on several threads at once, and
 * each still gives the right harmonics. Harmonic 0 of ones is their number. */
TEST(HarmonicTransform, IsMadeAndDestroyedOnSeveralThreadsAtOnce)
{
  constexpr std::size_t thread_count = 8;
  constexpr std::size_t transforms_per_thread = 100;
  constexpr std::size_t least_ray_count = 130;
  constexpr double rounding = 1e-6;
  std::vector<std::size_t> right_answers(thread_count, 0);
  std::vector<std::jthread> threads;
  for (std::size_t thread = 0; thread < thread_count; ++thread)
  {
    threads.emplace_back([&right_answers, thread]
    {
      for (std::size_t i = 0; i < transforms_per_thread; ++i)
      {
        const std::size_t rays =
          least_ray_count + thread_count * i + thread;
        HarmonicTransform transform(rays);
        const Harmonics harmonics =
          harmonicsOf(std::vector<double>(rays, 1.0), 0, transform);
        const double difference =
          std::abs(harmonics.front() - static_cast<double>(rays));
        right_answers[thread] += difference < rounding ? 1 : 0;
      }
    });
  }
  threads.clear();

  EXPECT_EQ(right_answers,
    std::vector<std::size_t>(thread_count, transforms_per_thread));
}

}  // namespace
}  // namespace chord_localisation::test
