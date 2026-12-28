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
#include <cstddef>
#include <limits>
#include <numbers>
#include <numeric>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/scan_layout.hpp"

namespace chord_localisation::test
{
namespace
{

constexpr double pi = std::numbers::pi;
constexpr double infinity = std::numeric_limits<double>::infinity();

/** @brief What the single precision of a LaserScan may add to the angle of a
 * ray. */
constexpr double rounding_rad = 1e-6;

constexpr std::size_t ray_count = 360;
/** @brief The rays of a sensor that sees 270 degrees, one degree apart. */
constexpr std::size_t narrow_ray_count = 271;

constexpr double min_range_m = 0.5;
constexpr double max_range_m = 1000.0;

/**
 * @brief Returns a scan whose range on ray i is i + 1 metres, so that a range
 * tells its ray. The angles go through the single precision of a LaserScan.
 */
SensorScan numberedScan(double first_angle_rad, double spacing_rad,
  std::size_t rays)
{
  std::vector<double> ranges(rays);
  std::iota(ranges.begin(), ranges.end(), 1.0);
  return {
    .first_angle_rad = static_cast<float>(first_angle_rad),
    .spacing_rad = static_cast<float>(spacing_rad),
    .min_range_m = min_range_m,
    .max_range_m = max_range_m,
    .ranges = ranges};
}

/**
 * @brief Requires each range of a numbered scan to lie on the laid-out ray
 * that points along its own angle, and every other laid-out ray to be missing.
 */
void expectEachRayAtItsAngle(const SensorScan& scan,
  std::size_t laid_out_count)
{
  const WholeTurnScan laid_out = layOutScan(scan, laid_out_count);
  ASSERT_EQ(laid_out.ranges.size(), laid_out_count);

  std::size_t measured = 0;
  for (std::size_t ray = 0; ray < laid_out_count; ++ray)
  {
    const double range = laid_out.ranges[ray];
    if (isMissing(range))
    {
      continue;
    }
    ++measured;
    const double angle = scan.first_angle_rad +
      (range - 1.0) * scan.spacing_rad;
    EXPECT_NEAR(
      wrapAngle(rayBearing(ray, laid_out_count, laid_out.turn_rad) - angle),
      0.0, rounding_rad) << "ray " << ray;
  }
  EXPECT_EQ(measured, scan.ranges.size());
}

/** @brief A whole turn that begins straight behind the sensor keeps the order
 * of its rays. */
TEST(ScanLayout, WholeTurnFromBehindIsLaidOutAsItIs)
{
  const SensorScan scan = numberedScan(-pi, raySpacing(ray_count), ray_count);

  const WholeTurnScan laid_out = layOutScan(scan, ray_count);

  EXPECT_EQ(laid_out.ranges, scan.ranges);
  EXPECT_NEAR(laid_out.turn_rad, 0.0, rounding_rad);
}

/** @brief Ray 0 lies straight behind the sensor wherever the scan begins. */
TEST(ScanLayout, WholeTurnFromTheFrontIsLaidOutFromBehind)
{
  const SensorScan scan = numberedScan(0.0, raySpacing(ray_count), ray_count);

  expectEachRayAtItsAngle(scan, ray_count);
  EXPECT_NEAR(layOutScan(scan, ray_count).turn_rad, 0.0, rounding_rad);
}

/** @brief The rays that a narrower sensor does not cover are missing. */
TEST(ScanLayout, RaysOutsideTheFieldOfViewAreMissing)
{
  const double half_view_rad = 0.75 * pi;

  expectEachRayAtItsAngle(numberedScan(
    -half_view_rad, raySpacing(ray_count), narrow_ray_count), ray_count);
}

/**
 * @brief A scan whose rays point between those of a turn from straight behind
 * keeps every ray, and the turn of the layout says how far off they point.
 */
TEST(ScanLayout, RaysBetweenThoseOfTheLayoutTurnIt)
{
  const double half_spacing_rad = 0.5 * raySpacing(ray_count);
  const SensorScan scan = numberedScan(
    -pi + half_spacing_rad, raySpacing(ray_count), ray_count);

  expectEachRayAtItsAngle(scan, ray_count);
  EXPECT_NEAR(std::abs(layOutScan(scan, ray_count).turn_rad),
    half_spacing_rad, rounding_rad);
}

/** @brief A scan whose angles fall from ray to ray, which is how a sensor
 * mounted upside down sees its surroundings, is laid out by them too. */
TEST(ScanLayout, ClockwiseScanIsLaidOutByItsAngles)
{
  expectEachRayAtItsAngle(
    numberedScan(pi, -raySpacing(ray_count), ray_count), ray_count);
}

/** @brief At half the rays, each laid-out ray takes the ray that points along
 * it and not the one beside that. */
TEST(ScanLayout, FewerRaysTakeTheRayThatPointsAlongThem)
{
  const std::size_t laid_out_count = ray_count / 2;
  const SensorScan scan = numberedScan(-pi, raySpacing(ray_count), ray_count);

  const WholeTurnScan laid_out = layOutScan(scan, laid_out_count);

  ASSERT_EQ(laid_out.ranges.size(), laid_out_count);
  for (std::size_t ray = 0; ray < laid_out_count; ++ray)
  {
    EXPECT_EQ(laid_out.ranges[ray], scan.ranges[2 * ray]) << "ray " << ray;
  }
}

/** @brief At twice the rays, the laid-out rays that no ray points along are
 * missing. */
TEST(ScanLayout, MoreRaysThanTheScanHasAreMissing)
{
  expectEachRayAtItsAngle(
    numberedScan(-pi, raySpacing(ray_count), ray_count), 2 * ray_count);
}

/** @brief A whole turn read along the rays of the scan that was laid out gives
 * the ranges of that scan back, wherever it begins and whichever way it
 * runs. */
TEST(ScanLayout, ReadingAlongTheRaysOfTheScanGivesItsRangesBack)
{
  const double spacing_rad = raySpacing(ray_count);
  const std::vector<SensorScan> scans{
    numberedScan(-pi, spacing_rad, ray_count),
    numberedScan(-pi + 0.5 * spacing_rad, spacing_rad, ray_count),
    numberedScan(pi, -spacing_rad, ray_count),
    numberedScan(-0.75 * pi, spacing_rad, narrow_ray_count)};

  for (const SensorScan& scan : scans)
  {
    EXPECT_EQ(rangesAlongRays(layOutScan(scan, ray_count), scan), scan.ranges)
      << "first angle " << scan.first_angle_rad;
  }
}

/** @brief A range that is not finite, below the least or above the greatest
 * valid range is missing, and the two limits themselves are valid. */
TEST(ScanLayout, RangesOutsideTheLimitsAreMissing)
{
  const std::vector<double> valid{min_range_m, 1.0, max_range_m};
  const std::vector<double> invalid{std::nextafter(min_range_m, 0.0),
    std::nextafter(max_range_m, infinity), 0.0, -1.0, infinity, -infinity,
    std::numeric_limits<double>::quiet_NaN()};
  SensorScan scan = numberedScan(
    -pi, raySpacing(valid.size() + invalid.size()), 0);
  scan.ranges = valid;
  scan.ranges.insert(scan.ranges.end(), invalid.begin(), invalid.end());

  const std::vector<double> laid_out =
    layOutScan(scan, scan.ranges.size()).ranges;

  ASSERT_EQ(laid_out.size(), scan.ranges.size());
  for (std::size_t ray = 0; ray < valid.size(); ++ray)
  {
    EXPECT_EQ(laid_out[ray], valid[ray]) << "ray " << ray;
  }
  for (std::size_t ray = valid.size(); ray < laid_out.size(); ++ray)
  {
    EXPECT_TRUE(isMissing(laid_out[ray])) << "ray " << ray;
  }
}

/** @brief The rays of a whole turn follow from the angle between two rays,
 * whichever way they run and whatever the scan covers. */
TEST(ScanLayout, RaysPerTurnFollowFromTheSpacing)
{
  for (const std::size_t rays : {130, 360, 1440, 5760})
  {
    const double spacing_rad = static_cast<float>(raySpacing(rays));
    EXPECT_EQ(raysPerTurn(spacing_rad), rays);
    EXPECT_EQ(raysPerTurn(-spacing_rad), rays);
  }
}

/** @brief An angle between two rays that gives more rays than the most, or no
 * number of rays, gives one more than the most. */
TEST(ScanLayout, RaysPerTurnStopOneBeyondTheMost)
{
  EXPECT_EQ(raysPerTurn(raySpacing(most_rays_per_turn)), most_rays_per_turn);
  for (const double spacing_rad :
    {1e-12, 0.0, std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_EQ(raysPerTurn(spacing_rad), most_rays_per_turn + 1)
      << spacing_rad;
  }
  EXPECT_EQ(raysPerTurn(infinity), 0U);
}

/** @brief The end-points of a scan go around the sensor unless about half a
 * turn of it or more is missing in one block. */
TEST(ScanLayout, AScanThatMissesMoreThanHalfATurnDoesNotGoAroundTheSensor)
{
  const auto scanWithout = [](std::size_t missing_rays)
  {
    std::vector<double> ranges(ray_count, 2.0);
    std::fill_n(ranges.begin(), missing_rays, infinity);
    return ranges;
  };

  EXPECT_TRUE(goesAroundSensor(scanWithout(0)));
  EXPECT_TRUE(goesAroundSensor(scanWithout(ray_count * 45 / 100)));
  EXPECT_FALSE(goesAroundSensor(scanWithout(ray_count * 55 / 100)));
  EXPECT_FALSE(goesAroundSensor(scanWithout(ray_count)));
}

/** @brief A first angle of any size is laid out, whatever is left of it after
 * whole turns. */
TEST(ScanLayout, AFirstAngleOfManyTurnsIsLaidOut)
{
  const double huge_angle_rad = 3e20;

  const SensorScan scan =
    numberedScan(huge_angle_rad, raySpacing(ray_count), ray_count);

  const WholeTurnScan laid_out = layOutScan(scan, ray_count);
  EXPECT_EQ(laid_out.ranges.size(), ray_count);
  EXPECT_EQ(rangesAlongRays(laid_out, scan).size(), ray_count);
}

/** @brief Only a scan that covers more than a turn and one ray spans more than
 * a turn. Many drivers repeat the first ray of a turn at its end. */
TEST(ScanLayout, ScanSpansMoreThanATurnBeyondOneRepeatedRay)
{
  const double spacing_rad = raySpacing(ray_count);

  EXPECT_FALSE(spansMoreThanATurn(
    numberedScan(-pi, spacing_rad, ray_count)));
  EXPECT_FALSE(spansMoreThanATurn(
    numberedScan(-pi, spacing_rad, ray_count + 1)));
  EXPECT_TRUE(spansMoreThanATurn(
    numberedScan(-1.5 * pi, spacing_rad, ray_count * 3 / 2)));
}

/** @brief A scan is centred when its rays reach as far to the left of the
 * heading of the sensor as to the right, to within one ray. */
TEST(ScanLayout, ScanIsCentredWhenItsRaysLieEvenlyAroundTheHeading)
{
  const double spacing_rad = raySpacing(ray_count);

  EXPECT_TRUE(isCentred(numberedScan(-pi, spacing_rad, ray_count)));
  EXPECT_TRUE(isCentred(
    numberedScan(-pi + 0.5 * spacing_rad, spacing_rad, ray_count)));
  EXPECT_TRUE(isCentred(
    numberedScan(-0.75 * pi, spacing_rad, narrow_ray_count)));

  EXPECT_FALSE(isCentred(numberedScan(0.0, spacing_rad, ray_count)));
  EXPECT_FALSE(isCentred(
    numberedScan(-0.5 * pi, spacing_rad, narrow_ray_count)));
  EXPECT_FALSE(isCentred(numberedScan(
    std::numeric_limits<double>::quiet_NaN(), spacing_rad, ray_count)));
}

}  // namespace
}  // namespace chord_localisation::test
