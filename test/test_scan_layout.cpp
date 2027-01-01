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
#include "chord_localisation/odometry.hpp"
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
/** @brief What rounding may add to a length of a few metres. */
constexpr double rounding_m = 1e-9;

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

/** @brief The rays in view are the laid-out rays to which a ray of the scan
 * goes, whether it has a range or not, wherever the scan begins. */
TEST(ScanLayout, RaysInViewAreThoseOfTheSensor)
{
  SensorScan without_ranges =
    numberedScan(0.0, raySpacing(ray_count), narrow_ray_count);
  std::ranges::fill(without_ranges.ranges, infinity);
  const SensorScan whole =
    numberedScan(-pi, raySpacing(ray_count), ray_count);

  EXPECT_EQ(layOutScan(without_ranges, ray_count).rays_in_view,
    narrow_ray_count);
  EXPECT_EQ(layOutScan(whole, ray_count).rays_in_view, ray_count);
  EXPECT_EQ(layOutScan(whole, ray_count / 2).rays_in_view, ray_count / 2);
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

/** @brief The time of one turn of a scanner, in seconds. */
constexpr double turn_s = 0.1;

/** @brief Returns the times of the rays of one turn around its middle, for a
 * scanner that turns counter-clockwise or clockwise. */
RayTimes timesAroundMiddle(bool is_clockwise)
{
  const double sign = is_clockwise ? -1.0 : 1.0;
  return {-sign * 0.5 * turn_s,
    sign * turn_s / static_cast<double>(ray_count)};
}

/** @brief A sensor that stands still keeps its scan as it came, with its
 * missing rays. */
TEST(ScanFromOnePose, KeepsScanOfStandingSensor)
{
  std::vector<double> scan =
    scanAt({2.6, 1.9, 0.4}, irregularRoom(), ray_count);
  scan[ray_count / 3] = infinity;

  EXPECT_EQ(scanFromOnePose(scan, {0.0, 0.0, 0.0}, timesAroundMiddle(false)),
    scan);
}

/** @brief A motion of a sensor and the way its scanner turns. */
struct Sweep
{
  /** @brief The motion in one second, in the frame of the sensor. */
  Pose velocity;
  bool is_clockwise;
};

class ScanOfMovingSensor : public ::testing::TestWithParam<Sweep>
{
};

/**
 * @brief A scan that was taken ray by ray from a moving sensor becomes the scan
 * of the sensor standing at its pose at the time 0, which the cast gives.
 *
 * @details An end-point moves by at most half a ray spacing s along its wall.
 * On a wall with the relative slope t the second derivative of the range r is
 * `r * (1 + 2 * t^2)`. The step along the slope leaves an eighth of it times
 * s^2, and the slope itself is off by half of it times s, which counts over
 * half a spacing. Both together stay below half of it times s^2. The motion
 * from one ray to the next changes the slope too, by at most the change of the
 * range over that time. Within two rays of a corner the slope can be that of
 * the other wall. Between the last ray and the first one the sensor has moved
 * for a whole turn, so there the slope can be wrong too. In both places the
 * bound is the largest change between two rays.
 *
 * The bearing of an end-point changes by at most an angle b. Around the turn
 * that change rises and falls at most twice, so the end-points leave at most
 * the angle 4 * b empty.
 */
TEST_P(ScanOfMovingSensor, BecomesScanOfStandingSensor)
{
  const auto [velocity, is_clockwise] = GetParam();
  const Pose pose{2.6, 1.9, 0.4};
  const Polygon room = irregularRoom();
  const RayTimes times = timesAroundMiddle(is_clockwise);
  const std::vector<double> swept = sweptScan([&](double time_s)
    {
      return compose(pose, {time_s * velocity.x, time_s * velocity.y,
        time_s * velocity.heading});
    }, times, room, ray_count);
  const double spacing_rad = raySpacing(ray_count);
  const double speed_m_s = std::hypot(velocity.x, velocity.y);
  const double ray_s = std::abs(times.spacing_s);
  const std::vector<double> expected = scanAt(pose, room, ray_count);
  const double most_moved_rad = 0.5 * turn_s * (std::abs(velocity.heading) +
    speed_m_s / std::ranges::min(expected));

  const std::vector<double> still = scanFromOnePose(swept, velocity, times);

  ASSERT_EQ(still.size(), ray_count);
  std::size_t missing_count = 0;
  double swept_error_m = 0.0;
  double still_error_m = 0.0;
  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    if (isMissing(still[ray]))
    {
      ++missing_count;
      continue;
    }
    double change_m = 0.0;
    for (std::size_t j = ray + ray_count - 2; j < ray + ray_count + 2; ++j)
    {
      change_m = std::max(change_m, std::abs(
        expected[(j + 1) % ray_count] - expected[j % ray_count]));
    }
    const double bearing = rayBearing(ray, ray_count, pose.heading);
    const bool is_beside_corner = std::ranges::any_of(room,
      [&](const Point& corner)
      {
        return std::abs(wrapAngle(std::atan2(corner.y - pose.y,
          corner.x - pose.x) - bearing)) < 2.0 * spacing_rad;
      });
    const double from_first_ray_rad = spacing_rad *
      static_cast<double>(std::min(ray, ray_count - ray));
    const bool is_beside_first_ray =
      from_first_ray_rad < most_moved_rad + 2.0 * spacing_rad;
    const double range = expected[ray];
    const double slope = change_m / (range * spacing_rad);
    const double curve_m =
      0.5 * range * (1.0 + 2.0 * slope * slope) * spacing_rad * spacing_rad;
    const double motion_m = ray_s * (speed_m_s * std::hypot(1.0, slope) +
      std::abs(velocity.heading) * range * slope);
    EXPECT_NEAR(still[ray], range,
      (is_beside_corner || is_beside_first_ray ? change_m : curve_m) +
      motion_m) << "ray " << ray;
    swept_error_m = std::max(swept_error_m, std::abs(swept[ray] - range));
    still_error_m = std::max(still_error_m, std::abs(still[ray] - range));
  }
  EXPECT_LT(still_error_m, swept_error_m);

  EXPECT_LE(static_cast<double>(missing_count),
    1.0 + 4.0 * most_moved_rad / spacing_rad);
}

INSTANTIATE_TEST_SUITE_P(Sweeps, ScanOfMovingSensor, ::testing::Values(
  Sweep{{1.5, 0.0, 0.0}, false}, Sweep{{1.5, 0.0, 0.0}, true},
  Sweep{{0.0, -1.0, 0.0}, false}, Sweep{{0.0, 0.0, 1.0}, false},
  Sweep{{0.0, 0.0, 1.0}, true}, Sweep{{0.0, 0.0, -1.0}, false},
  Sweep{{1.0, 0.3, 0.8}, false}, Sweep{{1.0, 0.3, 0.8}, true}));

/** @brief When every ray was taken at one instant, after a turn by a whole
 * number of rays, the scan moves on by that number, and its missing ray moves
 * with it. */
TEST(ScanFromOnePose, TurnsScanAndItsMissingRay)
{
  const std::size_t turned_rays = 7;
  const std::size_t missing_ray = 50;
  std::vector<double> scan =
    scanAt({2.6, 1.9, 0.4}, irregularRoom(), ray_count);
  scan[missing_ray] = infinity;
  const Pose velocity{0.0, 0.0,
    static_cast<double>(turned_rays) * raySpacing(ray_count)};

  const std::vector<double> still = scanFromOnePose(scan, velocity, {1.0, 0.0});

  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const std::size_t moved = (ray + turned_rays) % ray_count;
    if (ray == missing_ray)
    {
      EXPECT_TRUE(isMissing(still[moved]));
      continue;
    }
    EXPECT_NEAR(still[moved], scan[ray], rounding_m) << "ray " << ray;
  }
}

/**
 * @brief The nearer of two end-points on one ray counts, and a ray to which no
 * end-point goes is missing. The sensor turns by one ray spacing from each ray
 * to the next, so that ray i and the ray half a turn after it both go to ray
 * 2 * i, and none goes to a ray with an odd number.
 */
TEST(ScanFromOnePose, TakesNearerOfTwoEndPointsOnOneRay)
{
  const double near_m = 1.0;
  const double far_m = 2.0;
  const std::size_t half_turn = ray_count / 2;
  std::vector<double> scan(ray_count, far_m);
  std::fill(scan.begin() + half_turn / 2,
    scan.begin() + half_turn / 2 + half_turn, near_m);
  std::fill(scan.begin(), scan.begin() + half_turn / 4, infinity);

  const std::vector<double> still =
    scanFromOnePose(scan, {0.0, 0.0, raySpacing(ray_count)}, {0.0, 1.0});

  for (std::size_t ray = 0; ray < half_turn; ++ray)
  {
    EXPECT_NEAR(still[2 * ray], std::min(scan[ray], scan[ray + half_turn]),
      rounding_m) << "ray " << 2 * ray;
    EXPECT_TRUE(isMissing(still[2 * ray + 1])) << "ray " << 2 * ray + 1;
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
