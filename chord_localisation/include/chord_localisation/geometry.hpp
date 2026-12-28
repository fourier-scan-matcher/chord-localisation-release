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
#include <span>
#include <vector>

namespace chord_localisation
{

/** @brief The standard deviation of Gaussian noise over the median of its
 * absolute value. */
inline constexpr double median_to_deviation = 1.4826;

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
 *
 * @param[in]  pose      The pose of the sensor.
 * @param[in]  reference The reference to cast against.
 * @param[out] ranges    One range per ray, in metres. Its size sets n. A gap
 * stops a ray as a wall does. A ray that meets no edge gets infinity.
 * @param[out] known     One value per ray, 1 for a ray that stops at a wall and
 * 0 for every other.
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
 * part.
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
 * lies inside a reference with no vertex. */
bool isInside(const Pose& pose, const Reference& reference);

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
