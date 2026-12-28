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

#include "chord_localisation/geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <ranges>
#include <span>
#include <vector>

#include "chord_localisation/joint_estimator.hpp"

namespace chord_localisation
{

namespace
{

/** @brief A whole turn, in radians. */
constexpr double turn_rad = 2.0 * std::numbers::pi;

/** @brief The coefficients of `atan(x) / x` for x in [0, 1] in powers of the
 * square of x, the highest first. The error of atan(x) is below 2e-8 rad
 * (Abramowitz and Stegun, Handbook of Mathematical Functions, 4.4.49). */
constexpr std::array arctangent_coefficients{0.0028662257, -0.0161657367,
  0.0429096138, -0.0752896400, 0.1065626393, -0.1420889944, 0.1999355085,
  -0.3333314528, 1.0};

/** @brief How far a ray may pass beyond the end of an edge and still meet it,
 * as a share of the length of the edge. */
constexpr double edge_tolerance = 1e-12;

/** @brief The range of a ray that meets no edge. */
constexpr double no_range = std::numeric_limits<double>::infinity();

/** @brief How many rays a jump is judged by: the two of its edge and one
 * beside each of them. */
constexpr std::size_t rays_of_a_jump = 4;

/** @brief The deviation of the second difference of three ranges with
 * independent noise, in deviations of one range. */
const double second_difference_deviations = std::sqrt(6.0);

/** @brief The deviation of the change between two such ranges, in the same
 * unit. */
constexpr double change_deviations = std::numbers::sqrt2;

/** @brief How far the span of an edge is widened at both ends, in rays. It
 * covers the error of the bearings for scans of up to 3e5 rays. */
constexpr double span_margin_rays = 1e-3;

/**
 * @brief A vertex in the frame of the sensor, whose x axis is ray 0. Its
 * bearing is in rays, and is offset by a whole turn so that it is positive.
 */
struct SeenVertex
{
  double x;
  double y;
  double bearing_rays;
};

/** @brief Returns the bearing of a point to within 2e-8 rad, in [-pi, pi]. It
 * has no branches, and takes less time than `std::atan2`. */
double approximateBearing(double x, double y)
{
  const double across = std::abs(x);
  const double up = std::abs(y);
  const double longer = std::max(std::max(across, up),
    std::numeric_limits<double>::min());
  const double ratio = std::min(across, up) / longer;
  const double square = ratio * ratio;
  double quotient = 0.0;
  for (const double coefficient : arctangent_coefficients)
  {
    quotient = quotient * square + coefficient;
  }
  const double octant = quotient * ratio;
  const double quadrant =
    up > across ? 0.5 * std::numbers::pi - octant : octant;
  const double half_turn =
    x < 0.0 ? std::numbers::pi - quadrant : quadrant;
  return std::copysign(half_turn, y);
}

/** @brief Returns the ray after a ray of a whole-turn scan. */
std::size_t rayAfter(std::size_t ray, std::size_t ray_count)
{
  return ray + 1 == ray_count ? 0 : ray + 1;
}

/** @brief Lowers the ranges of the rays that meet the edge between two
 * vertices to their distance from that edge. A ray may pass beyond an end of
 * the edge by the tolerance, as a share of its length, and still meet it.
 * With a negative tolerance a ray through an end does not meet the edge. */
void castEdge(const SeenVertex& tail, const SeenVertex& head,
  const std::vector<Point>& directions, std::span<double> ranges,
  double tolerance = edge_tolerance)
{
  const std::size_t ray_count = ranges.size();
  const double turn_rays = static_cast<double>(ray_count);
  const double low = std::min(tail.bearing_rays, head.bearing_rays);
  const double high = std::max(tail.bearing_rays, head.bearing_rays);
  const bool wraps = high - low > 0.5 * turn_rays;
  const double begin = (wraps ? high : low) - span_margin_rays;
  const double end = (wraps ? low + turn_rays : high) + span_margin_rays;
  const std::size_t first = static_cast<std::size_t>(begin) + 1;
  const std::size_t last = static_cast<std::size_t>(end);
  if (first > last)
  {
    return;
  }

  const double edge_x = head.x - tail.x;
  const double edge_y = head.y - tail.y;
  const double tail_cross_edge = tail.x * edge_y - tail.y * edge_x;
  std::size_t ray = first % ray_count;
  for (std::size_t i = first; i <= last; ++i)
  {
    const Point& direction = directions[ray];
    const double scale =
      1.0 / (direction.x * edge_y - direction.y * edge_x);
    const double range = tail_cross_edge * scale;
    const double along =
      (tail.x * direction.y - tail.y * direction.x) * scale;
    const bool meets = (range > 0.0) & (along >= -tolerance) &
      (along <= 1.0 + tolerance);
    ranges[ray] = std::min(ranges[ray], meets ? range : no_range);
    ray = rayAfter(ray, ray_count);
  }
}

/** @brief Calls a function with the vertices at the two ends of every edge of
 * the rings of an outline, in the order of the vertices at the heads. */
template <typename Visit>
void visitEdges(std::size_t vertex_count,
  std::span<const std::size_t> ring_starts, Visit visit)
{
  std::size_t head = 0;
  const auto visitRing = [&](std::size_t end)
  {
    for (std::size_t tail = end - 1; head < end; ++head)
    {
      visit(tail, head);
      tail = head;
    }
  };
  std::ranges::for_each(ring_starts, visitRing);
  visitRing(vertex_count);
}

/**
 * @brief Returns whether the edge between two vertices crosses the line that
 * runs from a position along x.
 * @details This is the crossings test of E. Haines, "Point in Polygon
 * Strategies", Graphics Gems IV, 1994.
 */
bool crossesLineFrom(const Pose& pose, const Point& tail, const Point& head)
{
  const bool tail_above = tail.y >= pose.y;
  const bool head_above = head.y >= pose.y;
  const bool crosses =
    ((head.y - pose.y) * (tail.x - head.x) >=
      (head.x - pose.x) * (tail.y - head.y)) == head_above;
  return (tail_above != head_above) & crosses;
}

/** @brief Returns the vertices of a polygon as the sensor sees them. */
std::vector<SeenVertex> seenVertices(const Pose& pose, const Polygon& polygon,
  std::size_t ray_count)
{
  const double turn_rays = static_cast<double>(ray_count);
  const double rays_per_rad = turn_rays / turn_rad;
  const double axis_x = -std::cos(pose.heading);
  const double axis_y = -std::sin(pose.heading);

  std::vector<SeenVertex> vertices(polygon.size());
  std::ranges::transform(polygon, vertices.begin(),
    [&](const Point& vertex)
    {
      const double dx = vertex.x - pose.x;
      const double dy = vertex.y - pose.y;
      const double x = axis_x * dx + axis_y * dy;
      const double y = axis_x * dy - axis_y * dx;
      return SeenVertex{
        x, y, turn_rays + rays_per_rad * approximateBearing(x, y)};
    });
  return vertices;
}

/**
 * @brief Makes every ray that stops at a jump of a reference unknown, and
 * gives each run of such rays the range of the farther of the two rays beside
 * it.
 *
 * @param[in,out] at_jump The distance of every ray to the nearest jump. It
 * leaves 1 for a ray that stops at a jump and 0 for every other.
 */
void hideRaysAtJumps(std::span<double> at_jump, std::span<double> ranges,
  std::span<double> known)
{
  const std::size_t ray_count = ranges.size();
  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const bool stops_at_jump = known[ray] > 0.0 &&
      at_jump[ray] <= ranges[ray] * (1.0 + edge_tolerance);
    at_jump[ray] = stops_at_jump ? 1.0 : 0.0;
  }

  std::size_t before = ray_count - 1;
  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const bool starts_run = at_jump[ray] > at_jump[before];
    if (starts_run)
    {
      std::size_t after = rayAfter(ray, ray_count);
      while (at_jump[after] > 0.0)
      {
        after = rayAfter(after, ray_count);
      }
      const double farther = std::max(ranges[before], ranges[after]);
      for (std::size_t hidden = ray; hidden != after;
        hidden = rayAfter(hidden, ray_count))
      {
        ranges[hidden] = farther;
        known[hidden] = 0.0;
      }
    }
    before = ray;
  }
}

/**
 * @brief Returns the jumps of the ring of a scan, each named by the vertex at
 * the end of its edge, in ascending order.
 *
 * @details An edge is a jump when the range changes over it by more than
 * `jump_deviations` deviations of the change that the noise of the scan alone
 * gives, beyond the larger change of the same sign beside it. A ring of
 * `rays_of_a_jump` measured rays or fewer has no jump. The page
 * `doc/chord_maintenance.md` derives the rule.
 */
std::vector<std::size_t> jumpsOf(std::span<const double> ranges,
  double jump_deviations)
{
  std::vector<double> measured;
  std::ranges::copy_if(ranges, std::back_inserter(measured),
    [](double range) { return !isMissing(range); });
  const std::size_t count = measured.size();
  std::vector<std::size_t> jumps;
  if (count <= rays_of_a_jump)
  {
    return jumps;
  }

  const auto rangeAt = [&](std::size_t ray, std::size_t rays_before)
  {
    return measured[(ray + count - rays_before) % count];
  };
  std::vector<double> second_differences(count);
  for (std::size_t ray = 0; ray < count; ++ray)
  {
    second_differences[ray] = std::abs(rangeAt(ray, 1) -
      2.0 * measured[ray] + measured[(ray + 1) % count]);
  }
  const auto middle = second_differences.begin() +
    static_cast<std::ptrdiff_t>(count / 2);
  std::ranges::nth_element(second_differences, middle);
  const double deviation_m =
    median_to_deviation * *middle / second_difference_deviations;
  const double limit_m = jump_deviations * change_deviations * deviation_m;

  for (std::size_t head = 0; head < count; ++head)
  {
    const double change = measured[head] - rangeAt(head, 1);
    const double before = rangeAt(head, 1) - rangeAt(head, 2);
    const double after = measured[(head + 1) % count] - measured[head];
    const double beside = std::max(
      before * change > 0.0 ? std::abs(before) : 0.0,
      after * change > 0.0 ? std::abs(after) : 0.0);
    if (std::abs(change) > limit_m + beside)
    {
      jumps.push_back(head);
    }
  }
  return jumps;
}

}  // namespace

const std::vector<Point>& rayDirections(std::size_t ray_count)
{
  thread_local std::vector<Point> directions;
  if (directions.size() != ray_count)
  {
    directions.resize(ray_count);
    for (std::size_t i = 0; i < ray_count; ++i)
    {
      const double bearing = static_cast<double>(i) * turn_rad /
        static_cast<double>(ray_count);
      directions[i] = {std::cos(bearing), std::sin(bearing)};
    }
  }
  return directions;
}

/**
 * @details It goes over the edges once, and tests each edge against only the
 * rays between the bearings of its two ends. No edge spans more than half a
 * turn. When two bearings differ by more, the edge passes behind ray 0, where
 * the bearing jumps by a turn.
 *
 * It keeps the nearest wall, the nearest gap and the nearest jump of a ray
 * apart. A ray with a gap before its wall stops at that gap. A ray through the
 * end that a wall and a gap share stops at the wall, whatever the rounding.
 * Seen from outside the outline, a ray can also miss every edge.
 */
void castScan(const Pose& pose, const Reference& reference,
  std::span<double> ranges, std::span<double> known, JumpEdges jump_edges)
{
  const std::vector<Point>& directions = rayDirections(ranges.size());
  const std::vector<SeenVertex> vertices =
    seenVertices(pose, reference.outline, ranges.size());
  const bool has_gaps = !reference.gaps.empty();
  const bool hides_jumps =
    jump_edges == JumpEdges::unseen && !reference.jumps.empty();
  std::vector<double> at_gap(has_gaps ? ranges.size() : 0, no_range);
  std::vector<double> at_jump(hides_jumps ? ranges.size() : 0, no_range);

  std::ranges::fill(ranges, no_range);
  auto gap = reference.gaps.begin();
  auto jump = reference.jumps.begin();
  visitEdges(vertices.size(), reference.ring_starts,
    [&](std::size_t tail, std::size_t head)
    {
      const bool is_gap = gap != reference.gaps.end() && *gap == head;
      gap += is_gap ? 1 : 0;
      castEdge(vertices[tail], vertices[head], directions,
        is_gap ? std::span(at_gap) : ranges);
      if (hides_jumps && jump != reference.jumps.end() && *jump == head)
      {
        ++jump;
        castEdge(vertices[tail], vertices[head], directions, at_jump,
          -edge_tolerance);
      }
    });

  std::ranges::transform(ranges, known.begin(),
    [](double range) { return range < no_range ? 1.0 : 0.0; });
  for (std::size_t ray = 0; ray < at_gap.size(); ++ray)
  {
    const bool is_wall = at_gap[ray] >= ranges[ray] * (1.0 - edge_tolerance);
    known[ray] = is_wall ? known[ray] : 0.0;
    ranges[ray] = std::min(ranges[ray], at_gap[ray]);
  }
  if (hides_jumps)
  {
    hideRaysAtJumps(at_jump, ranges, known);
  }
}

/** @details The loop uses the first cast again for the first reference. A ray
 * that no reference knows keeps the range of that cast. */
void castScan(const Pose& pose, std::span<const Reference> references,
  double margin_m, std::span<double> ranges, std::span<double> known,
  JumpEdges jump_edges)
{
  castScan(pose, references.front(), ranges, known, jump_edges);
  if (references.size() == 1)
  {
    return;
  }

  const std::size_t ray_count = ranges.size();
  std::vector<double> walls(references.size() * ray_count, 0.0);
  std::vector<double> reference_ranges(ranges.begin(), ranges.end());
  std::vector<double> reference_known(known.begin(), known.end());
  std::vector<double> farthest(ray_count, 0.0);
  for (std::size_t j = 0; j < references.size(); ++j)
  {
    if (!isInside(pose, references[j]))
    {
      continue;
    }
    if (j > 0)
    {
      castScan(pose, references[j], reference_ranges, reference_known,
        jump_edges);
    }
    for (std::size_t i = 0; i < ray_count; ++i)
    {
      const double wall =
        reference_known[i] > 0.0 ? reference_ranges[i] : 0.0;
      walls[j * ray_count + i] = wall;
      farthest[i] = std::max(farthest[i], wall);
    }
  }

  for (std::size_t i = 0; i < ray_count; ++i)
  {
    double sum = 0.0;
    std::size_t count = 0;
    for (std::size_t j = 0; j < references.size(); ++j)
    {
      const double wall = walls[j * ray_count + i];
      const bool counts = (wall > 0.0) & (wall >= farthest[i] - margin_m);
      sum += counts ? wall : 0.0;
      count += counts ? 1 : 0;
    }
    known[i] = count > 0 ? 1.0 : 0.0;
    ranges[i] = count > 0 ? sum / static_cast<double>(count) : ranges[i];
  }
}

/** @details A position lies inside when an odd number of edges crosses the
 * line from it along x. */
bool isInside(const Pose& pose, const Reference& reference)
{
  const Polygon& outline = reference.outline;
  bool inside = false;
  visitEdges(outline.size(), reference.ring_starts,
    [&](std::size_t tail, std::size_t head)
    {
      inside ^= crossesLineFrom(pose, outline[tail], outline[head]);
    });
  return inside;
}

bool isMissing(double range)
{
  return !(range > 0.0 && range < no_range);
}

Polygon scanToPolygon(std::span<const double> ranges, const Pose& pose)
{
  const double ray_count = static_cast<double>(ranges.size());
  Polygon polygon;
  polygon.reserve(ranges.size());
  for (std::size_t i = 0; i < ranges.size(); ++i)
  {
    if (isMissing(ranges[i]))
    {
      continue;
    }
    const double bearing = static_cast<double>(i) * turn_rad / ray_count +
      pose.heading - std::numbers::pi;
    polygon.push_back({pose.x + ranges[i] * std::cos(bearing),
      pose.y + ranges[i] * std::sin(bearing)});
  }
  return polygon;
}

Reference scanToReference(std::span<const double> ranges, const Pose& pose,
  const Parameters& parameters)
{
  Reference reference{scanToPolygon(ranges, pose)};
  const double spacing_rad = turn_rad / static_cast<double>(ranges.size());
  const auto backwards = ranges | std::views::reverse;
  std::ptrdiff_t spacings =
    std::ranges::find_if_not(backwards, isMissing) - backwards.begin();
  std::size_t vertex = 0;
  for (const double range : ranges)
  {
    ++spacings;
    if (isMissing(range))
    {
      continue;
    }
    if (spacings > 1 &&
      static_cast<double>(spacings) * spacing_rad >
        parameters.widest_bridge_rad)
    {
      reference.gaps.push_back(vertex);
    }
    spacings = 0;
    ++vertex;
  }
  reference.jumps = jumpsOf(ranges, parameters.limit_deviations);
  return reference;
}

/**
 * @details The remainder has the sign of its dividend, so a negative one is
 * raised by a turn.
 */
double wrapAngle(double angle)
{
  const double remainder =
    std::fmod(angle + 5.0 * std::numbers::pi, turn_rad);
  return remainder + (remainder < 0.0 ? turn_rad : 0.0) - std::numbers::pi;
}

}  // namespace chord_localisation
