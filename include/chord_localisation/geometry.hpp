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

#ifndef CHORD_LOCALISATION_GEOMETRY_HPP
#define CHORD_LOCALISATION_GEOMETRY_HPP

#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

namespace chord_localisation
{

/** @brief The standard deviation of Gaussian noise over the median of its
 * absolute value. */
inline constexpr double median_to_deviation = 1.4826;

/** @brief The deviation of the difference between two ranges with independent
 * noise, in deviations of one range. */
inline constexpr double change_deviations = std::numbers::sqrt2;

/** @brief How far a ray may pass beyond the end of an edge and still meet it,
 * as a share of the length of the edge. It also covers the rounding error of a
 * range, as a share of the range. */
inline constexpr double edge_tolerance = 1e-12;

/** @brief A position in metres and a heading in radians, in the world frame. */
struct Pose
{
  double x;
  double y;
  double heading;
};

/** @brief A position in metres, in the world frame. */
struct Point
{
  double x;
  double y;
};

/** @brief A closed polygon. The last vertex joins the first. */
using Polygon = std::vector<Point>;

/**
 * @brief What a scan is matched against, which is a map or the ring of
 * end-points of another scan.
 */
struct Reference
{
  /**
   * @brief The vertices of one closed polygon, or of several, called rings,
   * one after the other. The last vertex of a ring joins its first. A position
   * lies inside when an odd number of rings go around it, so a ring within
   * another one is a hole.
   */
  Polygon outline;
  /**
   * @brief The edges at which no wall is known, because many rays of the other
   * scan are missing there or a cell of a grid is unknown. Each is named by
   * the vertex at its end, in ascending order.
   */
  std::vector<std::size_t> gaps{};
  /** @brief The first vertex of every ring after the first ring, in ascending
   * order. */
  std::vector<std::size_t> ring_starts{};
  /**
   * @brief The edges at which the other scan jumped from one wall to another.
   * Such an edge is no wall, and the space beyond it was not seen. Each is
   * named by the vertex at its end, in ascending order.
   */
  std::vector<std::size_t> jumps{};
  /**
   * @brief Whether the walls were seen from one side only, as those of the ring
   * of an earlier scan. That side is the left of every edge from its tail to
   * its head. A gap then stops no ray, because nothing was seen there. A ray
   * that meets a wall from its other side stops there and does not count.
   */
  bool one_sided{false};
};

/** @brief What a cast makes of the jumps of a reference. */
enum class JumpEdges
{
  /** @brief A jump stops a ray as a wall does. */
  walls,
  /** @brief A ray that stops at a jump is unknown. It gets the range of the
   * farther of the two rays beside the run of such rays, so that the scan
   * jumps where the nearer wall ends. */
  unseen
};

/** @brief Returns the unit vectors of the rays of a whole-turn scan in the
 * frame of the sensor, whose x axis is ray 0. Each thread keeps those of the
 * last number of rays that it asked for. The result holds until the thread asks
 * for another number. */
const std::vector<Point>& rayDirections(std::size_t ray_count);

/**
 * @brief Casts a whole-turn scan from a pose against a reference.
 *
 * Ray i of n points along `i * 2 * pi / n + heading - pi` in the world frame.
 * The pose may lie outside the reference.
 *
 * @param[in]  pose      The pose of the sensor.
 * @param[in]  reference The reference to cast against.
 * @param[out] ranges    One range per ray, in metres. Its size sets n. A gap
 * stops a ray as a wall does, unless the walls of the reference are one-sided.
 * A ray gets infinity when it meets no edge, or when the first edge on its way
 * is a one-sided one that it meets from behind.
 * @param[out] known     One value per ray, 1 for a ray that stops at a wall and
 * 0 for every other. A one-sided wall that is met from behind gives 0.
 * @param[in]  jump_edges What the cast makes of the jumps of the reference.
 */
void castScan(const Pose& pose, const Reference& reference,
  std::span<double> ranges, std::span<double> known,
  JumpEdges jump_edges = JumpEdges::unseen);

/**
 * @brief Casts a whole-turn scan from a pose against several references of one
 * place, such as the rings of several earlier scans.
 *
 * Each ray gets the mean of the ranges to the farthest wall that a reference
 * shows on it and to every wall that lies at most the margin nearer. A wall
 * that is nearer than that counts as a false edge, because another reference
 * shows free space there. A reference that the pose lies outside of takes no
 * part, as `isInsideOneOfSeveral` says, also when it is the first one.
 *
 * @param[in]  pose       The pose of the sensor.
 * @param[in]  references The references, all in one frame. There is at least
 * one. With one, the ranges are those of the other castScan.
 * @param[in]  margin_m   The margin, in metres.
 * @param[out] ranges     One range per ray, in metres.
 * @param[out] known      One value per ray, 1 for a ray that stops at a wall of
 * a reference and 0 for every other.
 * @param[in]  jump_edges What the cast makes of the jumps of each reference.
 */
void castScan(const Pose& pose, std::span<const Reference> references,
  double margin_m, std::span<double> ranges, std::span<double> known,
  JumpEdges jump_edges = JumpEdges::unseen);

/** @brief Returns whether the position of a pose lies inside a reference. None
 * lies inside a reference with no vertex. A position that equals a vertex of a
 * reference with one-sided walls lies inside, so the place where an earlier
 * scan was taken lies inside its ring. */
bool isInside(const Pose& pose, const Reference& reference);

/**
 * @brief Returns whether the position of a pose lies inside a reference that is
 * one of several.
 *
 * It lies inside a ring when it lies inside the end-points of the ring, with a
 * straight edge across every gap. The part of a blind sector up to that edge
 * then counts as inside. For a map it is the answer of `isInside`.
 *
 * @remark A match against several rings takes no pose outside the first one,
 * while a match against one ring with a gap does.
 */
bool isInsideOneOfSeveral(const Pose& pose, const Reference& reference);

/** @brief Returns whether a reference has a wall, which is an edge between two
 * vertices that is neither a gap nor a jump. */
bool hasWall(const Reference& reference);

/** @brief Returns whether a ray is missing, which a range that is zero,
 * negative, infinite or not a number says. */
bool isMissing(double range);

/**
 * @brief Returns the end-points of a whole-turn scan taken at a pose, in the
 * order of its rays. A missing ray has no end-point.
 */
Polygon scanToPolygon(std::span<const double> ranges, const Pose& pose);

/** @brief Returns an angle wrapped to [-pi, pi). */
double wrapAngle(double angle);

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_GEOMETRY_HPP
