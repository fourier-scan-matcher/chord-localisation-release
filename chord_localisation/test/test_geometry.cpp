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
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"

namespace chord_localisation::test
{
namespace
{

constexpr double pi = std::numbers::pi;
constexpr double infinity = std::numeric_limits<double>::infinity();

/** @brief What rounding may add to a length of a few metres. */
constexpr double rounding_m = 1e-9;
/** @brief What rounding may add to an angle of a few turns. */
constexpr double rounding_rad = 1e-12;

/** @brief A scan of four rays, which point along the axes at heading 0. */
constexpr std::size_t axis_ray_count = 4;
/** @brief The rays of that scan, by the direction in which they point. */
constexpr std::size_t ray_minus_x = 0;
constexpr std::size_t ray_minus_y = 1;
constexpr std::size_t ray_plus_x = 2;
constexpr std::size_t ray_plus_y = 3;

/** @brief The sides of a room that a partition divides, in metres. */
constexpr double divided_width_m = 4.0;
constexpr double divided_height_m = 3.0;
/** @brief The two faces and the free end of the partition, in metres. */
constexpr double partition_left_m = 2.0;
constexpr double partition_right_m = 2.25;
constexpr double partition_end_m = 1.0;

/** @brief The ranges of the two walls of a stepped scan, in metres, its rays,
 * and the run of rays that meet the nearer wall. */
constexpr double near_wall_m = 2.0;
constexpr double far_wall_m = 5.0;
constexpr std::size_t stepped_ray_count = 360;
constexpr std::size_t first_near_ray = 100;
constexpr std::size_t near_ray_count = 60;

/** @brief The corners of a pillar in the irregular room, in metres. */
const Polygon pillar_corners{{2.0, 1.5}, {2.5, 1.5}, {2.5, 2.2}};

/** @brief Returns a room with a partition that hangs from its top wall. */
Polygon dividedRoom()
{
  return {{0.0, 0.0}, {divided_width_m, 0.0},
    {divided_width_m, divided_height_m},
    {partition_right_m, divided_height_m},
    {partition_right_m, partition_end_m},
    {partition_left_m, partition_end_m},
    {partition_left_m, divided_height_m}, {0.0, divided_height_m}};
}

/** @brief Returns a scan that meets a far wall on all rays but one run, on
 * which it meets a nearer one. */
std::vector<double> steppedScan(std::size_t first, std::size_t count)
{
  std::vector<double> ranges(stepped_ray_count, far_wall_m);
  std::fill_n(ranges.begin() + static_cast<std::ptrdiff_t>(first), count,
    near_wall_m);
  return ranges;
}

/** @brief Returns the ring of a scan that bridges the runs of missing rays
 * up to an angle. */
Reference ringOf(const std::vector<double>& ranges, const Pose& pose,
  double widest_bridge_rad)
{
  Parameters parameters;
  parameters.widest_bridge_rad = widest_bridge_rad;
  return scanToReference(ranges, pose, parameters);
}

/** @brief Returns the ring of a scan taken at the origin. */
Reference ringAtOrigin(const std::vector<double>& ranges)
{
  return ringOf(ranges, {0.0, 0.0, 0.0}, 2.5 * raySpacing(ranges.size()));
}

/** @brief Returns a pose one metre from the origin, beside the first jump of
 * the stepped ring and on the side of its far wall. */
Pose besideJump()
{
  const double bearing =
    rayBearing(first_near_ray - 10, stepped_ray_count, 0.0);
  return {std::cos(bearing), std::sin(bearing), 0.0};
}

/**
 * @brief Returns the distance from a pose inside a rectangle to its nearer
 * wall along a bearing.
 */
double rectangleRange(const Pose& pose, double bearing, double width,
  double height)
{
  const double along_x = std::cos(bearing);
  const double along_y = std::sin(bearing);
  const double gap_x = along_x > 0.0 ? width - pose.x : pose.x;
  const double gap_y = along_y > 0.0 ? height - pose.y : pose.y;
  return std::min(gap_x / std::abs(along_x), gap_y / std::abs(along_y));
}

class CastScanInRectangle : public ::testing::TestWithParam<Pose>
{
};

/**
 * @brief Every range is the distance to the nearer wall along its ray, which
 * the test computes from the sides of the rectangle.
 */
TEST_P(CastScanInRectangle, GivesDistanceToNearerWall)
{
  const double width_m = 5.0;
  const double height_m = 3.0;
  const std::size_t ray_count = 360;
  const Pose pose = GetParam();

  const std::vector<double> ranges =
    scanAt(pose, rectangle(width_m, height_m), ray_count);

  for (std::size_t i = 0; i < ray_count; ++i)
  {
    const double bearing = rayBearing(i, ray_count, pose.heading);
    EXPECT_NEAR(ranges[i], rectangleRange(pose, bearing, width_m, height_m),
      rounding_m) << "ray " << i;
  }
}

INSTANTIATE_TEST_SUITE_P(Poses, CastScanInRectangle, ::testing::Values(
  Pose{2.5, 1.5, 0.0}, Pose{1.2, 2.3, 0.7}, Pose{4.6, 0.3, -2.9}));

/**
 * @brief From either side of the partition a ray stops at the first wall that
 * it meets, at the distance that the coordinates of the walls give.
 */
TEST(CastScan, StopsAtWallThatHidesAnother)
{
  const Pose left{1.0, 2.0, 0.0};
  const Pose right{3.0, 2.0, 0.0};
  const std::vector<double> from_left =
    scanAt(left, dividedRoom(), axis_ray_count);
  const std::vector<double> from_right =
    scanAt(right, dividedRoom(), axis_ray_count);

  EXPECT_NEAR(from_left[ray_minus_x], left.x, rounding_m);
  EXPECT_NEAR(from_left[ray_minus_y], left.y, rounding_m);
  EXPECT_NEAR(from_left[ray_plus_x], partition_left_m - left.x, rounding_m);
  EXPECT_NEAR(from_left[ray_plus_y], divided_height_m - left.y, rounding_m);
  EXPECT_NEAR(from_right[ray_minus_x], right.x - partition_right_m,
    rounding_m);
  EXPECT_NEAR(from_right[ray_plus_x], divided_width_m - right.x, rounding_m);
}

/**
 * @brief A ray that passes under the partition meets the wall behind it, at
 * the distance that the width of the room gives.
 */
TEST(CastScan, ReachesFarWallPastPartition)
{
  const Pose under_partition{1.0, 0.5, 0.0};
  const std::vector<double> ranges =
    scanAt(under_partition, dividedRoom(), axis_ray_count);

  EXPECT_NEAR(ranges[ray_plus_x], divided_width_m - under_partition.x,
    rounding_m);
}

/**
 * @brief A ray that points exactly at a corner of a convex room gets the
 * distance to that corner.
 */
TEST(CastScan, GivesRangeToCorner)
{
  const Polygon room = irregularRoom();
  const std::vector<Pose> positions{
    {2.0, 1.5, 0.0}, {4.1, 2.2, 0.0}, {0.9, 3.0, 0.0}};

  for (const Pose& position : positions)
  {
    for (const Point& corner : room)
    {
      const double dx = corner.x - position.x;
      const double dy = corner.y - position.y;
      const Pose pose{position.x, position.y, std::atan2(dy, dx) + pi};

      EXPECT_NEAR(scanAt(pose, room, axis_ray_count).front(),
        std::hypot(dx, dy), rounding_m);
    }
  }
}

/**
 * @brief From outside a rectangle a ray that meets no wall gets infinity, and
 * the ray towards the rectangle gets the distance to the near wall.
 */
TEST(CastScan, GivesInfinityWhereNoWallIsMet)
{
  const double width_m = 5.0;
  const double height_m = 3.0;
  const double gap_m = 1.0;
  const Pose outside{-gap_m, height_m / 2.0, 0.0};

  const std::vector<double> ranges =
    scanAt(outside, rectangle(width_m, height_m), axis_ray_count);

  EXPECT_EQ(ranges[ray_minus_x], infinity);
  EXPECT_EQ(ranges[ray_minus_y], infinity);
  EXPECT_NEAR(ranges[ray_plus_x], gap_m, rounding_m);
  EXPECT_EQ(ranges[ray_plus_y], infinity);
}

/**
 * @brief The end-point of a ray lies at its range along its bearing, which
 * the test computes with the sine and the cosine.
 */
TEST(ScanToPolygon, PutsEndPointsAlongRays)
{
  const Pose pose{1.5, -0.5, 0.8};
  const std::vector<double> ranges{1.0, 2.0, 3.0, 4.0, 5.0};

  const Polygon ring = scanToPolygon(ranges, pose);

  ASSERT_EQ(ring.size(), ranges.size());
  for (std::size_t i = 0; i < ranges.size(); ++i)
  {
    const double bearing = rayBearing(i, ranges.size(), pose.heading);
    EXPECT_NEAR(ring[i].x, pose.x + ranges[i] * std::cos(bearing),
      rounding_m);
    EXPECT_NEAR(ring[i].y, pose.y + ranges[i] * std::sin(bearing),
      rounding_m);
  }
}

/**
 * @brief A scan cast against the ring of its own end-points, from the pose at
 * which it was taken, is the scan itself.
 */
TEST(ScanToPolygon, IsInverseOfCastScan)
{
  const std::size_t ray_count = 360;
  const double shortest_m = 1.0;
  const double longest_m = 4.0;
  const Pose pose{-2.0, 3.0, 1.1};
  std::mt19937_64 engine(1);
  std::uniform_real_distribution<double> range(shortest_m, longest_m);
  std::vector<double> scan(ray_count);
  std::generate(scan.begin(), scan.end(), [&] { return range(engine); });

  const std::vector<double> cast =
    scanAt(pose, scanToPolygon(scan, pose), ray_count);

  for (std::size_t i = 0; i < ray_count; ++i)
  {
    EXPECT_NEAR(cast[i], scan[i], rounding_m) << "ray " << i;
  }
}

/**
 * @brief A missing ray has no end-point in the ring, and the others keep their
 * order. An edge across one missing ray is a wall and an edge across two is a
 * gap, when the widest bridge lies between the two.
 */
TEST(ScanToReference, LeavesGapWhereManyRaysAreMissing)
{
  const Pose pose{1.5, -0.5, 0.8};
  const std::vector<double> complete{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  const std::vector<double> ranges{
    1.0, 0.0, 3.0, infinity, std::numeric_limits<double>::quiet_NaN(), 6.0};
  const std::vector<std::size_t> present{0, 2, 5};
  const std::vector<std::size_t> gaps{2};
  const double bridge_rad = 2.5 * raySpacing(ranges.size());

  const Reference reference = ringOf(ranges, pose, bridge_rad);

  const Polygon all = scanToPolygon(complete, pose);
  ASSERT_EQ(reference.outline.size(), present.size());
  for (std::size_t i = 0; i < present.size(); ++i)
  {
    EXPECT_EQ(reference.outline[i].x, all[present[i]].x);
    EXPECT_EQ(reference.outline[i].y, all[present[i]].y);
  }
  EXPECT_EQ(reference.gaps, gaps);
}

/** @brief Where a scan steps from a far wall to a nearer one and back, the
 * two edges of the steps are jumps, and no other edge is. */
TEST(ScanToReference, MarksJumpAtEachEndOfNearerWall)
{
  const std::vector<std::size_t> jumps{
    first_near_ray, first_near_ray + near_ray_count};

  EXPECT_EQ(
    ringAtOrigin(steppedScan(first_near_ray, near_ray_count)).jumps, jumps);
}

/** @brief One ray that is far nearer than both its neighbours gives two
 * jumps, because a change of the other sign beside a change does not excuse
 * it. */
TEST(ScanToReference, MarksBothEdgesOfSingleNearRay)
{
  const std::vector<std::size_t> jumps{first_near_ray, first_near_ray + 1};

  EXPECT_EQ(ringAtOrigin(steppedScan(first_near_ray, 1)).jumps, jumps);
}

/** @brief A range that rises and falls in equal steps has no jump, because
 * no change exceeds the change of the same sign beside it. */
TEST(ScanToReference, LeavesEvenSlopeWithoutJump)
{
  const double step_m = 0.01;
  std::vector<double> ranges(stepped_ray_count);
  for (std::size_t i = 0; i < stepped_ray_count; ++i)
  {
    ranges[i] = near_wall_m +
      step_m * static_cast<double>(std::min(i, stepped_ray_count - i));
  }

  EXPECT_TRUE(ringAtOrigin(ranges).jumps.empty());
}

/** @brief A complete scan leaves no gap, however few rays it has. */
TEST(ScanToReference, LeavesNoGapInCompleteScan)
{
  const std::vector<double> ranges{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  const double bridge_rad = 0.5 * raySpacing(ranges.size());

  EXPECT_TRUE(ringOf(ranges, {1.5, -0.5, 0.8}, bridge_rad).gaps.empty());
}

/** @brief Missing rays at the end and at the start of a scan leave one gap,
 * at the edge that closes the ring. */
TEST(ScanToReference, LeavesGapAcrossRayZero)
{
  const Pose pose{1.5, -0.5, 0.8};
  const std::vector<double> ranges{0.0, 2.0, 3.0, 4.0, 5.0, 0.0};
  const std::vector<std::size_t> closing_edge{0};
  const double bridge_rad = 2.5 * raySpacing(ranges.size());

  EXPECT_EQ(ringOf(ranges, pose, bridge_rad).gaps, closing_edge);
}

/**
 * @brief In a rectangle whose right wall is a gap, the rays that stop at that
 * wall are not known, and every range is that of the closed rectangle.
 */
TEST(CastScan, SaysWhichRaysStopAtGap)
{
  const std::size_t ray_count = 360;
  const double width = 4.0;
  const Polygon room = rectangle(width, 3.0);
  const std::size_t right_wall = 2;
  const Pose pose{1.5, 1.2, 0.3};
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);

  castScan(pose, {room, {right_wall}}, ranges, known);

  const std::vector<double> closed = scanAt(pose, room, ray_count);
  for (std::size_t i = 0; i < ray_count; ++i)
  {
    const double end_x = pose.x +
      closed[i] * std::cos(rayBearing(i, ray_count, pose.heading));
    EXPECT_EQ(ranges[i], closed[i]) << "ray " << i;
    EXPECT_EQ(known[i], end_x > width - rounding_m ? 0.0 : 1.0)
      << "ray " << i;
  }
}

/** @brief From the pose at which a scan with a gap was taken, exactly its
 * measured rays stop at a wall, and that holds for the rays beside the gap. */
TEST(CastScan, KnowsMeasuredRaysOfOwnScan)
{
  const std::size_t ray_count = 360;
  const std::size_t first_missing = 250;
  const std::size_t missing_count = 60;
  const double bridge_rad = 0.09;
  for (const double heading : {0.0, 0.3, 0.7, 1.1, 1.9, 2.6})
  {
    const Pose pose{2.6, 1.9, heading};
    std::vector<double> scan = scanAt(pose, irregularRoom(), ray_count);
    std::fill_n(scan.begin() + first_missing, missing_count, 0.0);
    std::vector<double> ranges(ray_count);
    std::vector<double> known(ray_count);

    castScan(pose, ringOf(scan, pose, bridge_rad), ranges, known);

    for (std::size_t i = 0; i < ray_count; ++i)
    {
      EXPECT_EQ(known[i], isMissing(scan[i]) ? 0.0 : 1.0) << "ray " << i;
    }
  }
}

/**
 * @brief A ray that stops at a jump is unknown, and the rays of such a run
 * get the range of the farther of the two rays beside the run. Every other
 * ray is as it is when the jumps count as walls, and then every ray is known.
 */
TEST(CastScan, HidesRaysThatStopAtJump)
{
  const Reference ring =
    ringAtOrigin(steppedScan(first_near_ray, near_ray_count));
  const Pose pose = besideJump();
  std::vector<double> ranges(stepped_ray_count);
  std::vector<double> known(stepped_ray_count);
  std::vector<double> wall_ranges(stepped_ray_count);
  std::vector<double> wall_known(stepped_ray_count);

  castScan(pose, ring, ranges, known);
  castScan(pose, ring, wall_ranges, wall_known, JumpEdges::walls);

  std::size_t hidden = 0;
  for (std::size_t i = 0; i < stepped_ray_count; ++i)
  {
    EXPECT_EQ(wall_known[i], 1.0) << "ray " << i;
    if (known[i] == 1.0)
    {
      EXPECT_EQ(ranges[i], wall_ranges[i]) << "ray " << i;
      continue;
    }
    ++hidden;
    std::size_t before = i;
    while (known[before] == 0.0)
    {
      before = (before + stepped_ray_count - 1) % stepped_ray_count;
    }
    std::size_t after = i;
    while (known[after] == 0.0)
    {
      after = (after + 1) % stepped_ray_count;
    }
    EXPECT_EQ(ranges[i], std::max(ranges[before], ranges[after]))
      << "ray " << i;
    EXPECT_LT(wall_ranges[i], ranges[i]) << "ray " << i;
  }
  EXPECT_GT(hidden, 0U);
}

/**
 * @brief Against several references, a ray that stops at a jump of one of
 * them shows no wall of that one. A second ring, which lies nearer than the
 * jump, then gives the range of that ray. With the jumps as walls, the jump
 * is the farthest wall on that ray and gives its range.
 */
TEST(CastScanAgainstSeveral, ShowsNoWallOfReferenceAtItsJump)
{
  const double inner_wall_m = 1.5;
  const double margin_m = 0.1;
  const Pose pose = besideJump();
  const std::vector<Reference> references{
    ringAtOrigin(steppedScan(first_near_ray, near_ray_count)),
    ringAtOrigin(std::vector<double>(stepped_ray_count, inner_wall_m))};
  std::vector<double> ranges(stepped_ray_count);
  std::vector<double> known(stepped_ray_count);
  std::vector<double> wall_ranges(stepped_ray_count);
  std::vector<double> inner_ranges(stepped_ray_count);
  std::vector<double> hidden(stepped_ray_count);

  castScan(pose, references, margin_m, ranges, known);
  castScan(pose, references, margin_m, wall_ranges, known, JumpEdges::walls);
  castScan(pose, references.back(), inner_ranges, known);
  castScan(pose, references.front(), hidden, known);

  std::size_t hidden_count = 0;
  for (std::size_t i = 0; i < stepped_ray_count; ++i)
  {
    if (known[i] == 1.0)
    {
      continue;
    }
    ++hidden_count;
    EXPECT_EQ(ranges[i], inner_ranges[i]) << "ray " << i;
    EXPECT_GT(wall_ranges[i], inner_ranges[i] + margin_m) << "ray " << i;
  }
  EXPECT_GT(hidden_count, 0U);
}

/**
 * @brief Against two rooms whose right walls lie closer together than the
 * margin, a ray gets the mean of the distances to both. When the walls lie
 * further apart, it gets the distance to the farther one alone. The widths of
 * the rooms give the distances.
 */
TEST(CastScanAgainstSeveral, AveragesWallsWithinMarginOfFarthest)
{
  const double margin_m = 0.05;
  const double width = 4.0;
  const Pose pose{1.5, 1.2, 0.0};
  for (const double excess : {0.4 * margin_m, 2.0 * margin_m})
  {
    const std::vector<Reference> rooms{
      {rectangle(width, 3.0)}, {rectangle(width + excess, 3.0)}};
    std::vector<double> ranges(axis_ray_count);
    std::vector<double> known(axis_ray_count);

    castScan(pose, rooms, margin_m, ranges, known);

    const double shift = excess < margin_m ? 0.5 * excess : excess;
    EXPECT_NEAR(ranges[ray_plus_x], width - pose.x + shift, rounding_m);
    EXPECT_NEAR(ranges[ray_minus_x], pose.x, rounding_m);
    EXPECT_EQ(known, std::vector<double>(axis_ray_count, 1.0));
  }
}

/** @brief A room that the pose lies outside of changes no range. */
TEST(CastScanAgainstSeveral, LeavesOutRoomAroundAnotherPlace)
{
  const Pose pose{1.5, 1.2, 0.3};
  const std::size_t ray_count = 360;
  const std::vector<Reference> rooms{{rectangle(4.0, 3.0)},
    {{{10.0, 0.0}, {20.0, 0.0}, {20.0, 9.0}, {10.0, 9.0}}}};
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);

  castScan(pose, rooms, 0.05, ranges, known);

  EXPECT_EQ(ranges, scanAt(pose, rooms.front().outline, ray_count));
  EXPECT_EQ(known, std::vector<double>(ray_count, 1.0));
}

/**
 * @brief A ray that stops at a gap of one room gets the wall of the other, even
 * when the gap lies farther away. It is not known when both rooms have a gap
 * there.
 */
TEST(CastScanAgainstSeveral, TakesWallWhereAnotherRoomHasGap)
{
  const std::size_t right_wall = 2;
  const double width = 4.0;
  const Pose pose{1.5, 1.2, 0.0};
  const Reference with_gap{rectangle(width + 1.0, 3.0), {right_wall}};
  std::vector<double> ranges(axis_ray_count);
  std::vector<double> known(axis_ray_count);

  castScan(pose, std::vector<Reference>{with_gap, {rectangle(width, 3.0)}},
    0.05, ranges, known);
  EXPECT_NEAR(ranges[ray_plus_x], width - pose.x, rounding_m);
  EXPECT_EQ(known[ray_plus_x], 1.0);

  castScan(pose, std::vector<Reference>{with_gap, with_gap}, 0.05, ranges,
    known);
  EXPECT_EQ(known[ray_plus_x], 0.0);
}

/** @brief From outside a rectangle a ray that meets no wall is not known. */
TEST(CastScan, SaysThatRayWithoutWallIsNotKnown)
{
  const Pose left_of_room{-1.0, 1.0, 0.0};
  const std::vector<double> bearings_known{0.0, 0.0, 1.0, 0.0};
  std::vector<double> ranges(bearings_known.size());
  std::vector<double> known(bearings_known.size());

  castScan(left_of_room, {rectangle(4.0, 3.0)}, ranges, known);

  EXPECT_EQ(known, bearings_known);
}

/** @brief Returns the irregular room with a triangular pillar in it, whose
 * edge from its last to its first corner is a gap. */
Reference roomWithPillar()
{
  Reference reference{irregularRoom()};
  const std::size_t pillar = reference.outline.size();
  reference.outline.insert(reference.outline.end(), pillar_corners.begin(),
    pillar_corners.end());
  reference.ring_starts = {pillar};
  reference.gaps = {pillar};
  return reference;
}

/** @brief A ray stops at the nearer of the room and a pillar in it, which are
 * the two rings of one reference. It is not known where it meets the side of
 * the pillar that is a gap. */
TEST(CastScan, StopsAtNearestRing)
{
  const std::size_t ray_count = 360;
  const Pose pose{1.2, 1.0, 0.3};
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);

  castScan(pose, roomWithPillar(), ranges, known);

  const std::vector<double> room =
    scanAt(pose, irregularRoom(), ray_count);
  const std::vector<double> pillar =
    scanAt(pose, pillar_corners, ray_count);
  const std::vector<double> gap = scanAt(pose,
    {pillar_corners.back(), pillar_corners.front()}, ray_count);
  std::size_t gap_count = 0;
  for (std::size_t i = 0; i < ray_count; ++i)
  {
    const bool stops_at_gap = std::abs(gap[i] - ranges[i]) < rounding_m;
    EXPECT_EQ(ranges[i], std::min(room[i], pillar[i])) << "ray " << i;
    EXPECT_EQ(known[i], stops_at_gap ? 0.0 : 1.0) << "ray " << i;
    gap_count += stops_at_gap ? 1 : 0;
  }
  EXPECT_GT(gap_count, 0u);
}

struct PositionCase
{
  Pose pose;
  bool inside;
};

class IsInside : public ::testing::TestWithParam<PositionCase>
{
};

/**
 * @brief A position is inside the divided room when it lies between the outer
 * walls and not within the partition, as its coordinates show.
 */
TEST_P(IsInside, FollowsWallsOfRoom)
{
  EXPECT_EQ(isInside(GetParam().pose, {dividedRoom()}), GetParam().inside);
}

/** @brief A position in a pillar does not lie inside the reference, and one
 * beside the pillar does. */
TEST(IsInsideReference, LeavesPillarOut)
{
  EXPECT_FALSE(isInside({2.2, 1.7, 0.0}, roomWithPillar()));
  EXPECT_TRUE(isInside({1.2, 1.0, 0.0}, roomWithPillar()));
  EXPECT_FALSE(isInside({-1.0, 1.7, 0.0}, roomWithPillar()));
}

constexpr double partition_middle_m =
  (partition_left_m + partition_right_m) / 2.0;

INSTANTIATE_TEST_SUITE_P(Positions, IsInside, ::testing::Values(
  PositionCase{{1.0, 2.0, 0.0}, true},
  PositionCase{{3.0, 2.0, 2.0}, true},
  PositionCase{{partition_middle_m, partition_end_m / 2.0, 0.0}, true},
  PositionCase{{partition_middle_m, partition_end_m * 2.0, 0.0}, false},
  PositionCase{{-1.0, 2.0, 0.0}, false},
  PositionCase{{divided_width_m + 1.0, 2.0, 0.0}, false},
  PositionCase{{1.0, -1.0, 0.0}, false},
  PositionCase{{1.0, divided_height_m + 1.0, 0.0}, false}));

class WrapAngle : public ::testing::TestWithParam<double>
{
};

/**
 * @brief The wrapped angle lies in [-pi, pi) and differs from the angle by
 * whole turns, for angles up to five turns either way.
 */
TEST_P(WrapAngle, StaysInRangeAndKeepsDirection)
{
  const int most_turns = 5;
  for (int turns = -most_turns; turns <= most_turns; ++turns)
  {
    const double angle = GetParam() + 2.0 * pi * turns;

    const double wrapped = wrapAngle(angle);

    EXPECT_GE(wrapped, -pi) << "angle " << angle;
    EXPECT_LT(wrapped, pi) << "angle " << angle;
    EXPECT_NEAR(std::remainder(wrapped - angle, 2.0 * pi), 0.0,
      rounding_rad) << "angle " << angle;
  }
}

INSTANTIATE_TEST_SUITE_P(Angles, WrapAngle, ::testing::Values(
  0.0, 1.0, -1.0, pi - 0.1, pi, pi + 0.1, -pi + 0.1, -pi, -pi - 0.1));

}  // namespace
}  // namespace chord_localisation::test
