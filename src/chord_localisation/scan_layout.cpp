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

#include "chord_localisation/scan_layout.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

namespace
{

/** @brief A whole turn, in radians. */
constexpr double whole_turn_rad = 2.0 * std::numbers::pi;

/** @brief The range of a laid-out ray that is missing, and the distance of one
 * to which no ray has gone yet. */
constexpr double none = std::numeric_limits<double>::infinity();

/** @brief The laid-out ray nearest to a ray of a scan. */
struct NearestRay
{
  std::size_t ray;
  /** @brief How far off it lies, as a share of the angle between two laid-out
   * rays. */
  double distance;
};

double angleOf(const SensorScan& scan, std::size_t ray)
{
  return scan.first_angle_rad + static_cast<double>(ray) * scan.spacing_rad;
}

/** @brief Returns the laid-out ray nearest to an angle from the heading of the
 * sensor, for a turn of the layout. The angle is finite and may be of any
 * size, because whole turns are taken off it first. */
NearestRay nearestRay(double angle_rad, double turn_rad,
  std::size_t ray_count)
{
  const double rays = static_cast<double>(ray_count);
  const double from_behind_rad = std::remainder(
    angle_rad + std::numbers::pi - turn_rad, whole_turn_rad);
  const double position = from_behind_rad * rays / whole_turn_rad;
  const double nearest = std::round(position);
  const double wrapped = nearest - rays * std::floor(nearest / rays);
  return {static_cast<std::size_t>(wrapped), std::abs(position - nearest)};
}

/** @brief Returns the change of a range from one ray to the next, which is the
 * smaller one of those on the two sides of a ray, or 0 when they differ in
 * sign. So it follows a wall and does not reach across a jump. */
double slopeAt(std::span<const double> ranges, std::size_t ray)
{
  const std::size_t count = ranges.size();
  const double before = ranges[(ray + count - 1) % count];
  const double after = ranges[(ray + 1) % count];
  if (isMissing(before) || isMissing(after))
  {
    return 0.0;
  }
  const double rise = ranges[ray] - before;
  const double next_rise = after - ranges[ray];
  if (rise * next_rise <= 0.0)
  {
    return 0.0;
  }
  return std::abs(rise) < std::abs(next_rise) ? rise : next_rise;
}

}  // namespace

WholeTurnScan layOutScan(const SensorScan& scan, std::size_t ray_count)
{
  const double turn_rad = std::remainder(
    scan.first_angle_rad + std::numbers::pi,
    whole_turn_rad / static_cast<double>(ray_count));
  WholeTurnScan laid_out{std::vector<double>(ray_count, none), turn_rad};
  std::vector<double> distances(ray_count, none);
  for (std::size_t i = 0; i < scan.ranges.size(); ++i)
  {
    const NearestRay nearest =
      nearestRay(angleOf(scan, i), turn_rad, ray_count);
    if (nearest.distance >= distances[nearest.ray])
    {
      continue;
    }
    const double range = scan.ranges[i];
    const bool is_valid =
      range >= scan.min_range_m && range <= scan.max_range_m;
    distances[nearest.ray] = nearest.distance;
    laid_out.ranges[nearest.ray] = is_valid ? range : none;
  }
  laid_out.rays_in_view = static_cast<std::size_t>(std::ranges::count_if(
    distances, [](double distance) { return distance < none; }));
  return laid_out;
}

std::vector<double> rangesAlongRays(const WholeTurnScan& whole_turn,
  const SensorScan& scan)
{
  std::vector<double> ranges(scan.ranges.size());
  for (std::size_t i = 0; i < ranges.size(); ++i)
  {
    ranges[i] = whole_turn.ranges[nearestRay(angleOf(scan, i),
      whole_turn.turn_rad, whole_turn.ranges.size()).ray];
  }
  return ranges;
}

/** @details Each end-point moves to where the still sensor sees it, and goes to
 * the ray nearest to it. Its range follows the wall from the end-point to that
 * ray. Of several end-points on one ray the nearest hides the others. A ray to
 * which none goes is missing, because the still sensor sees there what the
 * moving one did not. */
std::vector<double> scanFromOnePose(std::span<const double> ranges,
  const Pose& velocity, const RayTimes& times)
{
  const std::size_t count = ranges.size();
  const double rays = static_cast<double>(count);
  const std::vector<Point>& directions = rayDirections(count);
  std::vector<double> still(count, none);
  for (std::size_t i = 0; i < count; ++i)
  {
    if (isMissing(ranges[i]))
    {
      continue;
    }
    const double ray = static_cast<double>(i);
    const double time_s = times.first_s + ray * times.spacing_s;
    const double turn = time_s * velocity.heading;
    const Point& direction = directions[i];
    const Point along{
      std::cos(turn) * direction.x - std::sin(turn) * direction.y,
      std::sin(turn) * direction.x + std::cos(turn) * direction.y};
    const Point shift{-time_s * velocity.x, -time_s * velocity.y};
    const double seen_ahead =
      ranges[i] + along.x * shift.x + along.y * shift.y;
    const double seen_left = along.x * shift.y - along.y * shift.x;
    const double position = ray + (turn + std::atan2(seen_left, seen_ahead)) *
      rays / whole_turn_rad;
    const double nearest = std::round(position);
    const double range = std::hypot(seen_ahead, seen_left) +
      (nearest - position) * slopeAt(ranges, i);
    const auto target = static_cast<std::size_t>(
      nearest - rays * std::floor(nearest / rays));
    still[target] = std::min(still[target], range);
  }
  return still;
}

/** @details The comparison is false for a number of rays that is infinite or
 * not a number, so only one that fits becomes an integer. */
std::size_t raysPerTurn(double spacing_rad)
{
  const double rays = std::round(whole_turn_rad / std::abs(spacing_rad));
  return rays <= static_cast<double>(most_rays_per_turn) ?
    static_cast<std::size_t>(rays) : most_rays_per_turn + 1;
}

bool spansMoreThanATurn(const SensorScan& scan)
{
  return scan.ranges.size() > raysPerTurn(scan.spacing_rad) + 1;
}

bool goesAroundSensor(std::span<const double> ranges)
{
  const Pose sensor{};
  return isInside(sensor, {scanToPolygon(ranges, sensor)});
}

/** @details The rays lie evenly around the heading when the middle of the scan
 * lies on it. A comparison with an angle that is not a number is false. */
bool isCentred(const SensorScan& scan)
{
  const double last_ray = static_cast<double>(scan.ranges.size()) - 1.0;
  const double middle_rad =
    scan.first_angle_rad + 0.5 * last_ray * scan.spacing_rad;
  return std::abs(wrapAngle(middle_rad)) <= std::abs(scan.spacing_rad);
}

}  // namespace chord_localisation
