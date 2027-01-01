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

#ifndef CHORD_LOCALISATION_TEST_ROOMS_HPP
#define CHORD_LOCALISATION_TEST_ROOMS_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>
#include <vector>

#include "chord_localisation/geometry.hpp"
#include "chord_localisation/scan_layout.hpp"

namespace chord_localisation::test
{

/** @brief Returns a rectangle with one corner at the origin, in metres. */
inline Polygon rectangle(double width, double height)
{
  return {{0.0, 0.0}, {width, 0.0}, {width, height}, {0.0, height}};
}

/**
 * @brief Returns a convex room without any symmetry, in metres, with its
 * vertices in the counter-clockwise order.
 */
inline Polygon irregularRoom()
{
  return {{0.0, 0.0}, {5.0, 0.0}, {6.0, 2.5}, {3.5, 4.5}, {0.5, 3.5}};
}

/** @brief Returns the angle between two rays of a whole-turn scan. */
inline double raySpacing(std::size_t ray_count)
{
  return 2.0 * std::numbers::pi / static_cast<double>(ray_count);
}

/** @brief Returns the world bearing of one ray of a scan. */
inline double rayBearing(std::size_t ray, std::size_t ray_count,
  double heading)
{
  return static_cast<double>(ray) * raySpacing(ray_count) + heading -
    std::numbers::pi;
}

/** @brief Returns the scan that castScan gives for a number of rays. */
inline std::vector<double> scanAt(const Pose& pose, const Polygon& polygon,
  std::size_t ray_count)
{
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);
  castScan(pose, {polygon}, ranges, known);
  return ranges;
}

/** @brief Returns the scan of a sensor that moves while its scanner turns. Each
 * ray is that of the scan at the pose of the sensor at the time of the ray. */
inline std::vector<double> sweptScan(
  const std::function<Pose(double time_s)>& poseAt, const RayTimes& times,
  const Polygon& polygon, std::size_t ray_count)
{
  std::vector<double> ranges(ray_count);
  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const double time_s =
      times.first_s + static_cast<double>(ray) * times.spacing_s;
    ranges[ray] = scanAt(poseAt(time_s), polygon, ray_count)[ray];
  }
  return ranges;
}

/** @brief What rounding may add to the bearing of a ray, in radians. */
inline constexpr double bearing_rounding_rad = 1e-9;

/**
 * @brief Returns the scan of a sensor with a field of view that is centred on
 * its heading. Every ray outside the field of view is infinite, and the rays at
 * its two ends lie within it.
 */
inline std::vector<double> scanWithFieldOfView(const Pose& pose,
  const Polygon& polygon, std::size_t ray_count, double field_of_view_rad)
{
  std::vector<double> ranges = scanAt(pose, polygon, ray_count);
  for (std::size_t i = 0; i < ray_count; ++i)
  {
    const double from_heading = std::abs(rayBearing(i, ray_count, 0.0));
    if (from_heading > field_of_view_rad / 2.0 + bearing_rounding_rad)
    {
      ranges[i] = std::numeric_limits<double>::infinity();
    }
  }
  return ranges;
}

/**
 * @brief Returns how far behind its sensor the straight line between the two
 * end-points beside the blind sector of a scan lies, along the heading.
 *
 * @details For the ranges a and b at the two ends and the blind sector B it is
 * the bisector of the triangle of the sensor and the two end-points, which is
 * `2 * a * b * cos(B / 2) / (a + b)`.
 */
inline double lineBehindSensor(const std::vector<double>& ranges,
  double field_of_view_rad)
{
  const auto is_measured = [](double range) { return !isMissing(range); };
  const double first =
    *std::find_if(ranges.begin(), ranges.end(), is_measured);
  const double last =
    *std::find_if(ranges.rbegin(), ranges.rend(), is_measured);
  const double blind_sector_rad = 2.0 * std::numbers::pi - field_of_view_rad;
  return 2.0 * first * last * std::cos(blind_sector_rad / 2.0) /
    (first + last);
}

/** @brief Returns a pose moved straight back along its heading. */
inline Pose movedBack(const Pose& pose, double distance_m)
{
  return {pose.x - distance_m * std::cos(pose.heading),
    pose.y - distance_m * std::sin(pose.heading), pose.heading};
}

/** @brief Returns the distance between the positions of two poses. */
inline double positionDifference(const Pose& a, const Pose& b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

/** @brief Returns the size of the turn between two poses. */
inline double headingDifference(const Pose& a, const Pose& b)
{
  return std::abs(std::remainder(a.heading - b.heading,
    2.0 * std::numbers::pi));
}

}  // namespace chord_localisation::test

#endif  // CHORD_LOCALISATION_TEST_ROOMS_HPP
