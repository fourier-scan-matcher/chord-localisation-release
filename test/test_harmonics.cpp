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

class SlopesBesideMissingRays : public ::testing::TestWithParam<double>
{
};

/**
 * @brief A ray beside a ray with no range takes its slope from its wall alone,
 * and a ray with no range has the slope 0. On a flat wall at the distance h the
 * slopes at the bearing b are `h * tan b / cos b` and `tan b`.
 *
 * @details Inside the arc the tolerances are those of the central difference in
 * SlopesOnFlatWall. The first and the last ray have a neighbour on one side
 * only. The error of a one-sided difference of a function f over the ray
 * spacing s is `s / 2 * max |f''|`. The second derivative is
 * `h * (tan^2 b + 1 / cos^2 b) / cos b` for the slope and `1 / cos^2 b` for the
 * relative slope. All of them grow up to the ends of the arc.
 */
TEST_P(SlopesBesideMissingRays, FollowWallAlone)
{
  const std::size_t ray_count = 360;
  const std::size_t rays_to_a_side = 45;
  const std::size_t first = ray_count / 2 - rays_to_a_side;
  const std::size_t last = ray_count / 2 + rays_to_a_side;
  const double distance_m = 2.0;
  const double spacing = raySpacing(ray_count);
  const double end_bearing = rayBearing(last, ray_count, 0.0);
  const double tangent = std::tan(end_bearing);
  const double cosine = std::cos(end_bearing);
  const double central = spacing * spacing / 6.0;
  const double one_sided = spacing / 2.0;
  std::vector<double> ranges(ray_count,
    std::numeric_limits<double>::infinity());
  for (std::size_t i = first; i <= last; ++i)
  {
    ranges[i] = distance_m / std::cos(rayBearing(i, ray_count, 0.0));
  }

  const ScanSlopes slopes = slopesOf(ranges, GetParam());

  for (std::size_t i = 0; i < ray_count; ++i)
  {
    SCOPED_TRACE(i);
    if (i < first || i > last)
    {
      EXPECT_EQ(slopes.range[i], 0.0);
      EXPECT_EQ(slopes.relative[i], 0.0);
      continue;
    }
    const bool is_end = i == first || i == last;
    const double tolerance = distance_m / cosine * (is_end ?
      one_sided * (std::pow(tangent, 2) + 1.0 / (cosine * cosine)) :
      central * (std::pow(tangent, 3) + 5.0 * tangent / (cosine * cosine)));
    const double relative_tolerance = (is_end ? one_sided :
      central * 2.0 * tangent) / (cosine * cosine);
    const double bearing = rayBearing(i, ray_count, 0.0);
    EXPECT_NEAR(slopes.range[i],
      distance_m * std::tan(bearing) / std::cos(bearing), tolerance);
    EXPECT_NEAR(slopes.relative[i], std::tan(bearing), relative_tolerance);
  }
}

/** @brief The limits lie above every change of the range on the wall. */
INSTANTIATE_TEST_SUITE_P(Limits, SlopesBesideMissingRays,
  ::testing::Values(1.0, std::numeric_limits<double>::infinity()));

/** @brief The last ray before a run of missing rays has the slopes 0 when a
 * jump lies between it and its only neighbour, because no wall has the slope of
 * a jump. */
TEST(SlopesBesideJump, AreZeroAtRayWithNoOtherNeighbour)
{
  const std::size_t ray_count = 360;
  const std::size_t measured_count = 90;
  const double near_m = 2.0;
  const double far_m = 5.0;
  const double limit_m = 0.1;
  std::vector<double> ranges(ray_count,
    std::numeric_limits<double>::infinity());
  std::fill_n(ranges.begin(), measured_count, near_m);
  ranges[measured_count - 1] = far_m;

  const ScanSlopes slopes = slopesOf(ranges, limit_m);

  EXPECT_EQ(slopes.range[measured_count - 1], 0.0);
  EXPECT_EQ(slopes.relative[measured_count - 1], 0.0);
}

/** @brief A wall seen at a flat angle, as a sensor in a corridor sees it. The
 * rays that meet it are `measured_count` neighbours, and every other ray has no
 * range. The wall runs along the bearing at which the angle would be 0. */
struct FlatAngleWall
{
  std::size_t ray_count;
  std::size_t first_ray;
  std::size_t measured_count;
  double distance_m;

  /** @brief Returns the ray at a place in the run, on the circle of rays. */
  std::size_t rayAt(std::size_t place) const
  {
    return (first_ray + place) % ray_count;
  }

  /** @brief Returns the angle between the wall and a ray of the run. It is the
   * smallest at the last ray, where it is `least_spacings` ray spacings. */
  double angleAt(std::size_t place) const
  {
    const std::size_t least_spacings = 3;
    return static_cast<double>(measured_count - 1 - place + least_spacings) *
      raySpacing(ray_count);
  }

  /** @brief Returns the range of a ray, `h / sin a` for the angle a to the wall
   * at the distance h. */
  double rangeAt(std::size_t place) const
  {
    return distance_m / std::sin(angleAt(place));
  }

  /** @brief Returns the relative slope at a ray. The angle to the wall falls as
   * the bearing grows, so the slope of `ln(h / sin a)` is `1 / tan a`. */
  double relativeSlopeAt(std::size_t place) const
  {
    return 1.0 / std::tan(angleAt(place));
  }

  /** @brief Returns the scan. */
  std::vector<double> scan() const
  {
    std::vector<double> ranges(ray_count,
      std::numeric_limits<double>::infinity());
    for (std::size_t place = 0; place < measured_count; ++place)
    {
      ranges[rayAt(place)] = rangeAt(place);
    }
    return ranges;
  }
};

/** @brief Returns a scan with its rays in the opposite order. */
std::vector<double> mirrored(std::vector<double> ranges)
{
  std::ranges::reverse(ranges);
  return ranges;
}

/** @brief The rounding error that a slope may have, as a share of it. */
constexpr double slope_rounding = 1e-9;

/** @brief A limit far below the change of the range between the last two rays
 * of the walls at a flat angle, and far above the rounding of a range. */
constexpr double flat_wall_limit_m = 1e-3;

class SlopesAtEndOfFlatAngleWall : public ::testing::TestWithParam<std::size_t>
{
protected:

  const FlatAngleWall wall_{360, GetParam(), 20, 1.2};
  const std::size_t last_place_ = wall_.measured_count - 1;
};

/** @brief The last ray before a ray with no range has the analytic slope of the
 * straight wall that it meets, although the range changes the most there. */
TEST_P(SlopesAtEndOfFlatAngleWall, FollowWallAtLastRay)
{
  const std::size_t last = wall_.rayAt(last_place_);
  const double relative = wall_.relativeSlopeAt(last_place_);
  const double slope = relative * wall_.rangeAt(last_place_);

  const ScanSlopes slopes = slopesOf(wall_.scan(), flat_wall_limit_m);

  EXPECT_NEAR(slopes.relative[last], relative, slope_rounding * relative);
  EXPECT_NEAR(slopes.range[last], slope, slope_rounding * slope);
}

/** @brief The first ray after a ray with no range has the analytic slope of the
 * straight wall too. The mirrored scan has the slopes with the other sign. */
TEST_P(SlopesAtEndOfFlatAngleWall, FollowWallAtFirstRay)
{
  const std::size_t first = wall_.ray_count - 1 - wall_.rayAt(last_place_);
  const double relative = -wall_.relativeSlopeAt(last_place_);
  const double slope = relative * wall_.rangeAt(last_place_);

  const ScanSlopes slopes =
    slopesOf(mirrored(wall_.scan()), flat_wall_limit_m);

  EXPECT_NEAR(slopes.relative[first], relative,
    slope_rounding * std::abs(relative));
  EXPECT_NEAR(slopes.range[first], slope, slope_rounding * std::abs(slope));
}

/** @brief The ray beside the last one has the central difference of the ranges
 * on its two sides, with neither change cut. */
TEST_P(SlopesAtEndOfFlatAngleWall, AreCentralDifferenceBesideLastRay)
{
  const std::size_t beside = wall_.rayAt(last_place_ - 1);
  const double before_m = wall_.rangeAt(last_place_ - 2);
  const double after_m = wall_.rangeAt(last_place_);
  const double two_spacings = 2.0 * raySpacing(wall_.ray_count);
  const double slope = (after_m - before_m) / two_spacings;
  const double relative = std::log(after_m / before_m) / two_spacings;

  const ScanSlopes slopes = slopesOf(wall_.scan(), flat_wall_limit_m);

  EXPECT_NEAR(slopes.range[beside], slope, slope_rounding * slope);
  EXPECT_NEAR(slopes.relative[beside], relative, slope_rounding * relative);
}

/** @brief The runs begin at ray 100, and at ray 345 so that they pass from the
 * last ray of the scan to the first. */
INSTANTIATE_TEST_SUITE_P(FirstRays, SlopesAtEndOfFlatAngleWall,
  ::testing::Values(100, 345));

/** @brief Returns the relative slope at a ray of the straight line through the
 * end-points of the two rays before it. The line runs along e, and its range d
 * changes along the unit vector u of the ray by d' and along the quarter turn v
 * of u by d. So `d' / d` is `(e . u) / (e . v)`. */
double relativeSlopeOfLine(const std::vector<double>& ranges, std::size_t last)
{
  const auto bearingOf = [&ranges](std::size_t ray)
  {
    return rayBearing(ray, ranges.size(), 0.0);
  };
  const auto endPointOf = [&](std::size_t ray)
  {
    return Point{ranges[ray] * std::cos(bearingOf(ray)),
      ranges[ray] * std::sin(bearingOf(ray))};
  };
  const Point from = endPointOf(last - 2);
  const Point to = endPointOf(last - 1);
  const Point along{to.x - from.x, to.y - from.y};
  const double cosine = std::cos(bearingOf(last));
  const double sine = std::sin(bearingOf(last));
  return (along.x * cosine + along.y * sine) /
    (along.y * cosine - along.x * sine);
}

/** @brief A last ray whose wall is seen at a flat angle has the slope of the
 * line of the two rays before it, when the noise of the three ranges is within
 * the limit. That noise moves the last ray from the line by more than the
 * limit, because the line carries it on. The expected slope is that of the line
 * in Cartesian coordinates. */
TEST(SlopesAtNoisyEndOfFlatAngleWall, FollowLineOfTwoRaysBefore)
{
  const FlatAngleWall wall{360, 100, 20, 1.2};
  const std::size_t last_place = wall.measured_count - 1;
  const std::size_t last = wall.rayAt(last_place);
  const double noise_m = 0.4 * flat_wall_limit_m;
  std::vector<double> ranges = wall.scan();
  ranges[last] += noise_m;
  ranges[last - 1] += noise_m;
  ranges[last - 2] -= noise_m;
  const double relative = relativeSlopeOfLine(ranges, last);

  const ScanSlopes slopes = slopesOf(ranges, flat_wall_limit_m);

  EXPECT_NEAR(slopes.relative[last], relative, slope_rounding * relative);
}

/** @brief Without noise and with a limit of 0, the last ray of a wall seen at a
 * flat angle has the analytic slope of the wall, whatever the rounding. */
TEST(SlopesWithoutNoise, FollowWallAtLastRayWithLimitOfZero)
{
  for (const double distance_m : {1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7})
  {
    SCOPED_TRACE(distance_m);
    const FlatAngleWall wall{360, 100, 20, distance_m};
    const std::size_t last_place = wall.measured_count - 1;
    const double relative = wall.relativeSlopeAt(last_place);

    const ScanSlopes slopes = slopesOf(wall.scan(), 0.0);

    EXPECT_NEAR(slopes.relative[wall.rayAt(last_place)], relative,
      slope_rounding * relative);
  }
}

/** @brief A last ray far from the line of the wall has the slopes 0 when the
 * change beside it is cut, although the wall is seen at a flat angle. */
TEST(SlopesBesideJump, AreZeroAtEndOfFlatAngleWall)
{
  const double jump_m = 1.0;
  const FlatAngleWall wall{360, 100, 20, 1.2};
  const std::size_t last_place = wall.measured_count - 1;
  const std::size_t last = wall.rayAt(last_place);
  std::vector<double> ranges = wall.scan();
  ranges[last] += jump_m;

  const ScanSlopes slopes = slopesOf(ranges, flat_wall_limit_m);

  EXPECT_EQ(slopes.range[last], 0.0);
  EXPECT_EQ(slopes.relative[last], 0.0);
}

/** @brief A last ray off the line of the wall takes its slope from the change
 * beside it, when that change is smaller than the one before it and so is not
 * cut. */
TEST(SlopesBesideUncutChange, FollowChangeAtRayOffLineOfWall)
{
  const double change_m = -1.0;
  const FlatAngleWall wall{360, 100, 20, 1.2};
  const std::size_t last = wall.rayAt(wall.measured_count - 1);
  std::vector<double> ranges = wall.scan();
  ranges[last] = ranges[last - 1] + change_m;
  const double spacing = raySpacing(wall.ray_count);
  const double relative = std::log(ranges[last] / ranges[last - 1]) / spacing;

  const ScanSlopes slopes = slopesOf(ranges, flat_wall_limit_m);

  EXPECT_NEAR(slopes.range[last], change_m / spacing,
    slope_rounding * std::abs(change_m / spacing));
  EXPECT_NEAR(slopes.relative[last], relative,
    slope_rounding * std::abs(relative));
}

/** @brief The last of the three rays that have a range in a run of three. */
constexpr std::size_t last_of_three = 102;

/** @brief Returns a scan in which three neighbouring rays have a range. */
std::vector<double> runOfThree(double second_before_m, double before_m,
  double last_m)
{
  const std::size_t ray_count = 360;
  std::vector<double> ranges(ray_count,
    std::numeric_limits<double>::infinity());
  ranges[last_of_three - 2] = second_before_m;
  ranges[last_of_three - 1] = before_m;
  ranges[last_of_three] = last_m;
  return ranges;
}

/** @brief A last ray counts as on the wall of the two rays before it up to
 * sqrt(3) times the limit. The expected bound comes from a wall seen square,
 * where the line of two rays adds a variance of 4 + 1 to that of the last ray,
 * and the limit is made for a variance of 2. */
TEST(SlopesAtEndOfSquareWall, FollowWallUpToTheNoiseOfThreeRanges)
{
  const double wall_m = 5.0;
  const double limit_m = 0.1;
  const double bound_m = std::sqrt((4.0 + 1.0 + 1.0) / 2.0) * limit_m;
  const double spacing = raySpacing(runOfThree(1.0, 1.0, 1.0).size());
  const double relative = std::tan(2.0 * spacing);
  for (const double share_of_bound : {0.9, 1.1})
  {
    SCOPED_TRACE(share_of_bound);

    const ScanSlopes slopes = slopesOf(runOfThree(wall_m,
      wall_m / std::cos(spacing),
      wall_m / std::cos(2.0 * spacing) + share_of_bound * bound_m), limit_m);

    EXPECT_NEAR(slopes.relative[last_of_three],
      share_of_bound < 1.0 ? relative : 0.0, slope_rounding);
  }
}

/** @brief A last ray takes its slope from the change beside it when the line of
 * the two rays before it does not cross it in front of the sensor and no limit
 * cuts that change. */
TEST(SlopesBesideUncutChange, FollowChangeWhereLineOfWallMissesRay)
{
  const std::size_t last = last_of_three;
  const double near_m = 1.0;
  const double far_m = 5.0;
  const double last_m = 4.0;
  const std::vector<double> ranges = runOfThree(near_m, far_m, last_m);
  const double spacing = raySpacing(ranges.size());
  const double slope = (last_m - far_m) / spacing;
  const double relative = std::log(last_m / far_m) / spacing;

  const ScanSlopes slopes =
    slopesOf(ranges, std::numeric_limits<double>::infinity());

  EXPECT_NEAR(slopes.range[last], slope, slope_rounding * std::abs(slope));
  EXPECT_NEAR(slopes.relative[last], relative,
    slope_rounding * std::abs(relative));
}

/** @brief Two rays before the last one that lie on two walls. The line through
 * their end-points crosses the last ray about 160 m away. */
constexpr double jump_from_m = 2.0;
constexpr double jump_to_m = 3.95;

/** @brief A limit far below the changes between these rays, in metres. */
constexpr double jump_limit_m = 0.04;

/** @brief A last ray after a jump between the two rays before it takes its
 * slope from the change beside it, when that change is smaller than the jump
 * and so is not cut. */
TEST(SlopesBesideUncutChange, FollowChangeAfterJumpOfTwoRaysBefore)
{
  const double last_m = 5.0;
  const std::vector<double> ranges =
    runOfThree(jump_from_m, jump_to_m, last_m);
  const double spacing = raySpacing(ranges.size());
  const double slope = (last_m - jump_to_m) / spacing;
  const double relative = std::log(last_m / jump_to_m) / spacing;

  const ScanSlopes slopes = slopesOf(ranges, jump_limit_m);

  EXPECT_NEAR(slopes.range[last_of_three], slope, slope_rounding * slope);
  EXPECT_NEAR(slopes.relative[last_of_three], relative,
    slope_rounding * relative);
}

/** @brief A last ray after a jump between the two rays before it has the slopes
 * 0 when the change beside it is larger than the jump and so is cut. */
TEST(SlopesBesideJump, AreZeroAfterJumpOfTwoRaysBefore)
{
  const double last_m = 8.0;

  const ScanSlopes slopes =
    slopesOf(runOfThree(jump_from_m, jump_to_m, last_m), jump_limit_m);

  EXPECT_EQ(slopes.range[last_of_three], 0.0);
  EXPECT_EQ(slopes.relative[last_of_three], 0.0);
}

/** @brief The limit of 4 deviations at a noise of 0.03 m in both scans. */
const double noisy_limit_m = 4.0 * change_deviations * 0.03;

/** @brief The ranges of three neighbouring rays. */
struct ThreeRanges
{
  double second_before_m;
  double before_m;
  double last_m;
};

/** @brief A last ray has the slopes 0 when the change beside it is cut and the
 * noise of the two rays before it hides whether their line meets it at all. */
TEST(SlopesBesideJump, AreZeroWhereNoiseHidesWhetherLineMeetsRay)
{
  for (const ThreeRanges& run :
    {ThreeRanges{1.0, 1.99, 8.0}, ThreeRanges{2.0, 3.95, 30.0}})
  {
    SCOPED_TRACE(run.last_m);

    const ScanSlopes slopes = slopesOf(
      runOfThree(run.second_before_m, run.before_m, run.last_m),
      noisy_limit_m);

    EXPECT_EQ(slopes.range[last_of_three], 0.0);
    EXPECT_EQ(slopes.relative[last_of_three], 0.0);
  }
}

/** @brief A last ray takes its slope from the change beside it when that change
 * is not cut and the noise of the two rays before it hides whether their line
 * meets it at all. */
TEST(SlopesBesideUncutChange, FollowChangeWhereNoiseHidesWhetherLineMeetsRay)
{
  const double wide_limit_m = 1.0;
  for (const ThreeRanges& run :
    {ThreeRanges{1.0, 1.99, 2.5}, ThreeRanges{2.0, 3.95, 5.0}})
  {
    SCOPED_TRACE(run.last_m);
    const std::vector<double> ranges =
      runOfThree(run.second_before_m, run.before_m, run.last_m);
    const double spacing = raySpacing(ranges.size());
    const double slope = (run.last_m - run.before_m) / spacing;
    const double relative = std::log(run.last_m / run.before_m) / spacing;

    const ScanSlopes slopes = slopesOf(ranges, wide_limit_m);

    EXPECT_NEAR(slopes.range[last_of_three], slope, slope_rounding * slope);
    EXPECT_NEAR(slopes.relative[last_of_three], relative,
      slope_rounding * relative);
  }
}

/** @brief The last ray on a straight wall 1.2 m away has the analytic slope of
 * the wall at every angle to it, also where the wall is seen square. The
 * relative slope is the tangent of the angle between the ray and the normal. */
TEST(SlopesAtEndOfWall, FollowWallAtEveryAngle)
{
  const double distance_m = 1.2;
  const double spacing = raySpacing(360);
  for (const int spacings_off_normal : {-85, -45, -1, 0, 1, 2, 45, 85, 88})
  {
    SCOPED_TRACE(spacings_off_normal);
    const double angle = spacings_off_normal * spacing;
    const auto rangeAt = [distance_m](double angle_to_normal)
    {
      return distance_m / std::cos(angle_to_normal);
    };

    const ScanSlopes slopes = slopesOf(runOfThree(
      rangeAt(angle - 2.0 * spacing), rangeAt(angle - spacing),
      rangeAt(angle)), noisy_limit_m);

    EXPECT_NEAR(slopes.relative[last_of_three], std::tan(angle),
      slope_rounding * std::max(1.0, std::abs(std::tan(angle))));
  }
}

/** @brief Two rays alone show no wall to compare with. Both take their slope
 * from the change between them when it is within the limit, and have the slopes
 * 0 when it is not. */
TEST(SlopesOfTwoRays, FollowTheirChangeWithinLimitOnly)
{
  const FlatAngleWall wall{360, 100, 2, 1.2};
  const std::vector<double> ranges = wall.scan();
  const double change_m = wall.rangeAt(1) - wall.rangeAt(0);
  const double slope = change_m / raySpacing(wall.ray_count);
  const double relative = std::log(wall.rangeAt(1) / wall.rangeAt(0)) /
    raySpacing(wall.ray_count);

  const ScanSlopes within = slopesOf(ranges, 2.0 * change_m);
  const ScanSlopes beyond = slopesOf(ranges, change_m / 2.0);

  for (const std::size_t ray : {wall.rayAt(0), wall.rayAt(1)})
  {
    EXPECT_NEAR(within.range[ray], slope, slope_rounding * slope);
    EXPECT_NEAR(within.relative[ray], relative, slope_rounding * relative);
    EXPECT_EQ(beyond.range[ray], 0.0);
    EXPECT_EQ(beyond.relative[ray], 0.0);
  }
}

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
