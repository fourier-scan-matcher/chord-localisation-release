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
#include <utility>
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

/** @brief The range of a ray that meets no edge. */
constexpr double no_range = std::numeric_limits<double>::infinity();

/** @brief How many rays a jump is judged by: the two of its edge and one
 * beside each of them. */
constexpr std::size_t rays_of_a_jump = 4;

/** @brief The deviation of the second difference of three ranges with
 * independent noise, in deviations of one range. */
const double second_difference_deviations = std::sqrt(6.0);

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

/** @brief Returns the cross product of the tail of an edge and the edge. It is
 * positive when the sensor lies on the left of the edge. */
double tailCrossEdge(const SeenVertex& tail, const SeenVertex& head)
{
  return tail.x * (head.y - tail.y) - tail.y * (head.x - tail.x);
}

/**
 * @brief Raises the inverse ranges of the rays that meet the edge between two
 * vertices to the inverse of their distance from that edge. A ray may pass
 * beyond an end of the edge by the tolerance, as a share of its length, and
 * still meet it. With a negative tolerance a ray through an end does not meet
 * the edge.
 *
 * @details The inverse of the distance to a line is linear in the direction of
 * the ray, so no ray needs a division. With `d` the direction, `e` the edge and
 * `t` its tail, a ray crosses the line at the share `(t x d) / (d x e)` of the
 * edge, and the inverse of its range is `(d x e) / (t x e)`.
 */
void castEdge(const SeenVertex& tail, const SeenVertex& head,
  const std::vector<Point>& directions, std::span<double> inverse_ranges,
  double tolerance = edge_tolerance)
{
  const std::size_t ray_count = inverse_ranges.size();
  const double turn_rays = static_cast<double>(ray_count);
  const double low = std::min(tail.bearing_rays, head.bearing_rays);
  const double high = std::max(tail.bearing_rays, head.bearing_rays);
  const bool wraps = high - low > 0.5 * turn_rays;
  const double begin = (wraps ? high : low) - span_margin_rays;
  const double end = (wraps ? low + turn_rays : high) + span_margin_rays;
  const std::size_t first = static_cast<std::size_t>(begin) + 1;
  const std::size_t last = static_cast<std::size_t>(end);
  const Point along{head.x - tail.x, head.y - tail.y};
  const double tail_cross_edge = tailCrossEdge(tail, head);
  if (first > last || tail_cross_edge == 0.0)
  {
    return;
  }

  const double side = std::copysign(1.0, tail_cross_edge);
  const Point edge{side * along.x, side * along.y};
  const Point start{side * tail.x, side * tail.y};
  const double scale = side / tail_cross_edge;
  const auto castRays = [&](std::size_t from, std::size_t to)
  {
    for (std::size_t ray = from; ray < to; ++ray)
    {
      const Point& direction = directions[ray];
      const double whole = direction.x * edge.y - direction.y * edge.x;
      const double part = start.x * direction.y - start.y * direction.x;
      const double beyond = -tolerance * whole;
      const double inverse = whole * scale;
      const bool meets = (part >= beyond) & (whole - part >= beyond);
      inverse_ranges[ray] =
        std::max(inverse_ranges[ray], meets ? inverse : 0.0);
    }
  };
  const std::size_t from = first < ray_count ? first : first - ray_count;
  const std::size_t to = from + (last - first) + 1;
  castRays(from, std::min(to, ray_count));
  if (to > ray_count)
  {
    castRays(0, to - ray_count);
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

/** @brief Returns the vertices of a polygon as the sensor sees them. The
 * result holds until the thread asks for those of another polygon. */
const std::vector<SeenVertex>& seenVertices(const Pose& pose,
  const Polygon& polygon, std::size_t ray_count)
{
  const double turn_rays = static_cast<double>(ray_count);
  const double rays_per_rad = turn_rays / turn_rad;
  const double axis_x = -std::cos(pose.heading);
  const double axis_y = -std::sin(pose.heading);

  thread_local std::vector<SeenVertex> vertices;
  vertices.resize(polygon.size());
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

/** @brief Turns inverse ranges into ranges. The range of a ray that meets no
 * edge has the inverse 0. */
void invert(std::span<double> inverse_ranges)
{
  std::ranges::transform(inverse_ranges, inverse_ranges.begin(),
    [](double inverse) { return 1.0 / inverse; });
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

/** @brief Returns the robust deviation of the noise of measured ranges, from
 * their second differences around the turn. */
double noiseDeviation(std::span<const double> measured)
{
  const std::size_t count = measured.size();
  std::vector<double> second_differences(count);
  for (std::size_t ray = 0; ray < count; ++ray)
  {
    second_differences[ray] = std::abs(measured[(ray + count - 1) % count] -
      2.0 * measured[ray] + measured[(ray + 1) % count]);
  }
  const auto middle = second_differences.begin() +
    static_cast<std::ptrdiff_t>(count / 2);
  std::ranges::nth_element(second_differences, middle);
  return median_to_deviation * *middle / second_difference_deviations;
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
  const double limit_m =
    jump_deviations * change_deviations * noiseDeviation(measured);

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
 * apart, as inverse ranges until the last edge. A ray with a gap before its
 * wall stops at that gap. A ray through the end that a wall and a gap share
 * stops at the wall, unless rounding sends it to the gap. The share of such
 * rays grows with the number of rays and with the distance of the outline from
 * the origin. Seen from outside the outline, a ray can also miss every edge.
 *
 * With one-sided walls it leaves the gaps out, and keeps the nearest edge that
 * a ray meets from behind apart. A ray with such an edge before its wall has no
 * range. A ray through the end that a wall shares with an edge met from behind
 * stops at the wall, unless that edge is nearly parallel to the ray. The
 * rounding error of the range to such an edge can exceed the tolerance, and the
 * ray then has no range.
 */
void castScan(const Pose& pose, const Reference& reference,
  std::span<double> ranges, std::span<double> known, JumpEdges jump_edges)
{
  const std::vector<Point>& directions = rayDirections(ranges.size());
  const std::vector<SeenVertex>& vertices =
    seenVertices(pose, reference.outline, ranges.size());
  const bool one_sided = reference.one_sided;
  const bool has_gaps = !one_sided && !reference.gaps.empty();
  const bool hides_jumps =
    jump_edges == JumpEdges::unseen && !reference.jumps.empty();
  std::vector<double> at_gap(has_gaps ? ranges.size() : 0, 0.0);
  std::vector<double> at_jump(hides_jumps ? ranges.size() : 0, 0.0);
  std::vector<double> at_back(one_sided ? ranges.size() : 0, 0.0);

  std::ranges::fill(ranges, 0.0);
  auto gap = reference.gaps.begin();
  auto jump = reference.jumps.begin();
  visitEdges(vertices.size(), reference.ring_starts,
    [&](std::size_t tail, std::size_t head)
    {
      const bool is_gap = gap != reference.gaps.end() && *gap == head;
      gap += is_gap ? 1 : 0;
      const bool is_jump =
        hides_jumps && jump != reference.jumps.end() && *jump == head;
      jump += is_jump ? 1 : 0;
      if (one_sided && is_gap)
      {
        return;
      }
      if (one_sided && tailCrossEdge(vertices[tail], vertices[head]) <= 0.0)
      {
        castEdge(vertices[tail], vertices[head], directions, at_back);
        return;
      }
      castEdge(vertices[tail], vertices[head], directions,
        is_gap ? std::span(at_gap) : ranges);
      if (is_jump)
      {
        castEdge(vertices[tail], vertices[head], directions, at_jump,
          -edge_tolerance);
      }
    });
  invert(ranges);
  invert(at_gap);
  invert(at_jump);
  invert(at_back);

  std::ranges::transform(ranges, known.begin(),
    [](double range) { return range < no_range ? 1.0 : 0.0; });
  for (std::size_t ray = 0; ray < at_gap.size(); ++ray)
  {
    const bool is_wall = at_gap[ray] >= ranges[ray] * (1.0 - edge_tolerance);
    known[ray] = is_wall ? known[ray] : 0.0;
    ranges[ray] = std::min(ranges[ray], at_gap[ray]);
  }
  for (std::size_t ray = 0; ray < at_back.size(); ++ray)
  {
    const bool is_behind =
      at_back[ray] < ranges[ray] * (1.0 - edge_tolerance);
    known[ray] = is_behind ? 0.0 : known[ray];
    ranges[ray] = is_behind ? no_range : ranges[ray];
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
    if (!isInsideOneOfSeveral(pose, references[j]))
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
 * line from it along x. On a vertex the rounding would decide that count. The
 * place of a sensor is a vertex of its ring, so for a ring equal coordinates
 * decide there, without a tolerance. */
bool isInside(const Pose& pose, const Reference& reference)
{
  const Polygon& outline = reference.outline;
  bool inside = false;
  bool is_vertex = false;
  visitEdges(outline.size(), reference.ring_starts,
    [&](std::size_t tail, std::size_t head)
    {
      inside ^= crossesLineFrom(pose, outline[tail], outline[head]);
      is_vertex |=
        (outline[head].x == pose.x) & (outline[head].y == pose.y);
    });
  return inside || (reference.one_sided && is_vertex);
}

/** @details The gaps of a ring come in pairs, one before and one after a vertex
 * at which its sensor stands. The rule leaves these vertices out. */
bool isInsideOneOfSeveral(const Pose& pose, const Reference& reference)
{
  if (!reference.one_sided)
  {
    return isInside(pose, reference);
  }
  Polygon closed;
  auto gap = reference.gaps.begin();
  for (std::size_t vertex = 0; vertex < reference.outline.size(); ++vertex)
  {
    gap = std::find_if(gap, reference.gaps.end(),
      [vertex](std::size_t head) { return head >= vertex; });
    const bool is_sensor = std::distance(gap, reference.gaps.end()) > 1 &&
      *gap == vertex && *std::next(gap) == vertex + 1;
    if (is_sensor)
    {
      std::advance(gap, 2);
      continue;
    }
    closed.push_back(reference.outline[vertex]);
  }
  return isInside(pose, {closed});
}

/** @details The edge of a ring of one vertex joins that vertex to itself, so it
 * is no wall. */
bool hasWall(const Reference& reference)
{
  bool has_wall = false;
  visitEdges(reference.outline.size(), reference.ring_starts,
    [&](std::size_t tail, std::size_t head)
    {
      has_wall |= tail != head &&
        !std::ranges::binary_search(reference.gaps, head) &&
        !std::ranges::binary_search(reference.jumps, head);
    });
  return has_wall;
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

/** @details The walk over the rays counts the spacings since the last measured
 * ray. The jumps come named by the measured rays, and are named anew by the
 * vertices, because a sensor that is a vertex shifts the end-points after it.
 * No wall ends at that vertex, because both its edges are gaps. */
Reference scanToReference(std::span<const double> ranges, const Pose& pose,
  const Parameters& parameters)
{
  const Polygon end_points = scanToPolygon(ranges, pose);
  const std::vector<std::size_t> jumps =
    jumpsOf(ranges, parameters.limit_deviations);
  Reference reference{};
  const double spacing_rad = turn_rad / static_cast<double>(ranges.size());
  const auto backwards = ranges | std::views::reverse;
  std::ptrdiff_t spacings =
    std::ranges::find_if_not(backwards, isMissing) - backwards.begin();
  auto end_point = end_points.begin();
  auto jump = jumps.begin();
  for (const double range : ranges)
  {
    ++spacings;
    if (isMissing(range))
    {
      continue;
    }
    const bool is_gap = spacings > 1 &&
      static_cast<double>(spacings) * spacing_rad >
        parameters.widest_bridge_rad;
    if (is_gap)
    {
      const std::size_t sensor = reference.outline.size();
      reference.outline.push_back({pose.x, pose.y});
      reference.gaps.push_back(sensor);
      reference.gaps.push_back(sensor + 1);
    }
    const std::ptrdiff_t measured_ray = end_point - end_points.begin();
    if (jump != jumps.end() && std::cmp_equal(*jump, measured_ray))
    {
      reference.jumps.push_back(reference.outline.size());
      ++jump;
    }
    reference.outline.push_back(*end_point);
    ++end_point;
    spacings = 0;
  }
  reference.one_sided = true;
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
