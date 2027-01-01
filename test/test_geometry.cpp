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

/** @brief The rays of a scan with a blind sector and of the casts against its
 * ring. */
constexpr std::size_t narrow_ray_count = 360;
/** @brief How far to each side of the heading a ray counts as a forward one,
 * in radians. */
constexpr double forward_cone_rad = pi / 3.0;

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

/** @brief An edge that lies on one line with the sensor stops no ray, so no
 * ray has a range when the reference has no other edge. */
TEST(CastScan, MeetsNoEdgeOnOneLineWithSensor)
{
  const Pose sensor{0.0, 0.0, 0.0};
  const Reference edge_ahead{{{1.0, 0.0}, {2.0, 0.0}}};
  std::vector<double> ranges(axis_ray_count);
  std::vector<double> known(axis_ray_count);

  castScan(sensor, edge_ahead, ranges, known);

  EXPECT_EQ(ranges, std::vector<double>(axis_ray_count, infinity));
  EXPECT_EQ(known, std::vector<double>(axis_ray_count, 0.0));
}

/** @brief A wall that is drawn as many short edges gives the ranges of the
 * whole wall, to the rounding of the coordinates of its ends. The distances to
 * the walls come from the sides of the rectangle. */
TEST(CastScan, KeepsDigitsAgainstShortEdges)
{
  const double width_m = 4.0;
  const double height_m = 3.0;
  const std::size_t edges_per_wall = 4000;
  const std::size_t ray_count = 3600;
  const double coordinate_rounding_m = 1e-13;
  const Pose pose{1.3, 1.1, 0.4};
  const Polygon corners = rectangle(width_m, height_m);
  Polygon room;
  for (std::size_t i = 0; i < corners.size(); ++i)
  {
    const Point& from = corners[i];
    const Point& to = corners[(i + 1) % corners.size()];
    for (std::size_t edge = 0; edge < edges_per_wall; ++edge)
    {
      const double share =
        static_cast<double>(edge) / static_cast<double>(edges_per_wall);
      room.push_back({from.x + share * (to.x - from.x),
        from.y + share * (to.y - from.y)});
    }
  }

  const std::vector<double> ranges = scanAt(pose, room, ray_count);

  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    EXPECT_NEAR(ranges[ray], rectangleRange(pose,
      rayBearing(ray, ray_count, pose.heading), width_m, height_m),
      coordinate_rounding_m) << "ray " << ray;
  }
}

/** @brief A wall on which the sensor stands stops no ray that crosses it. The
 * distances to the other walls come from the sides of the rectangle. */
TEST(CastScan, MeetsOtherWallsFromPlaceOnWall)
{
  const double width_m = 4.0;
  const double height_m = 3.0;
  const Pose on_lower_wall{width_m / 2.0, 0.0, 0.0};

  const std::vector<double> ranges =
    scanAt(on_lower_wall, rectangle(width_m, height_m), axis_ray_count);

  EXPECT_NEAR(ranges[ray_minus_x], width_m / 2.0, rounding_m);
  EXPECT_EQ(ranges[ray_minus_y], infinity);
  EXPECT_NEAR(ranges[ray_plus_x], width_m / 2.0, rounding_m);
  EXPECT_NEAR(ranges[ray_plus_y], height_m, rounding_m);
}

/**
 * @brief A ray along the face of the partition stops at the end of the
 * partition, at the distance that the coordinates of the end give.
 */
TEST(CastScan, StopsAtEndOfWallOnOneLineWithSensor)
{
  const Pose below_face{partition_left_m, 0.5, 0.0};

  const std::vector<double> ranges =
    scanAt(below_face, dividedRoom(), axis_ray_count);

  EXPECT_NEAR(ranges[ray_plus_y], partition_end_m - below_face.y, rounding_m);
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
 * order. An edge across one missing ray is a wall. Across two missing rays the
 * ring has the sensor as a vertex with a gap on each side, when the widest
 * bridge lies between the two runs.
 */
TEST(ScanToReference, LeavesGapWhereManyRaysAreMissing)
{
  const Pose pose{1.5, -0.5, 0.8};
  const std::vector<double> complete{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0};
  const std::vector<double> ranges{1.0, 0.0, 3.0, infinity,
    std::numeric_limits<double>::quiet_NaN(), 6.0, 7.0};
  const std::vector<std::size_t> gaps{2, 3};
  const double bridge_rad = 2.5 * raySpacing(ranges.size());

  const Reference reference = ringOf(ranges, pose, bridge_rad);

  const Polygon all = scanToPolygon(complete, pose);
  const Polygon expected{all[0], all[2], {pose.x, pose.y}, all[5], all[6]};
  ASSERT_EQ(reference.outline.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i)
  {
    EXPECT_EQ(reference.outline[i].x, expected[i].x) << "vertex " << i;
    EXPECT_EQ(reference.outline[i].y, expected[i].y) << "vertex " << i;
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

/** @brief Adds noise to every measured range of a scan. */
void addNoise(std::vector<double>& scan, double noise_m,
  std::mt19937_64& engine)
{
  std::normal_distribution<double> noise(0.0, noise_m);
  for (double& range : scan)
  {
    range += isMissing(range) ? 0.0 : noise(engine);
  }
}

/**
 * @brief A noisy scan has a vertex on every measured ray, the sensor with a gap
 * on each side in its long run of missing rays, and a jump at each end of its
 * nearer wall. The places where the test puts them give the numbers of the
 * vertices.
 */
TEST(ScanToReference, KeepsGapsAndJumpsOfNoisyScan)
{
  const double noise_m = 0.1;
  const std::size_t single_missing_ray = 30;
  const std::size_t first_missing_ray = 200;
  const std::size_t missing_count = 20;
  std::vector<double> scan = steppedScan(first_near_ray, near_ray_count);
  scan[single_missing_ray] = infinity;
  std::fill_n(scan.begin() + first_missing_ray, missing_count, infinity);
  std::mt19937_64 engine(1);
  addNoise(scan, noise_m, engine);

  const Reference ring = ringAtOrigin(scan);

  const std::vector<std::size_t> jumps{
    first_near_ray - 1, first_near_ray + near_ray_count - 1};
  const std::size_t sensor = first_missing_ray - 1;
  const std::vector<std::size_t> gaps{sensor, sensor + 1};
  EXPECT_EQ(ring.jumps, jumps);
  EXPECT_EQ(ring.gaps, gaps);
  ASSERT_EQ(ring.outline.size(), stepped_ray_count - missing_count);
  EXPECT_EQ(ring.outline[sensor].x, 0.0);
  EXPECT_EQ(ring.outline[sensor].y, 0.0);
  std::size_t vertex = 0;
  for (std::size_t ray = 0; ray < stepped_ray_count; ++ray)
  {
    if (isMissing(scan[ray]))
    {
      continue;
    }
    vertex += vertex == sensor ? 1 : 0;
    const Point& point = ring.outline[vertex++];
    EXPECT_NEAR(wrapAngle(std::atan2(point.y, point.x) -
      rayBearing(ray, stepped_ray_count, 0.0)), 0.0, rounding_m)
      << "ray " << ray;
  }
}

/** @brief A complete scan leaves no gap, however few rays it has. */
TEST(ScanToReference, LeavesNoGapInCompleteScan)
{
  const std::vector<double> ranges{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  const double bridge_rad = 0.5 * raySpacing(ranges.size());

  EXPECT_TRUE(ringOf(ranges, {1.5, -0.5, 0.8}, bridge_rad).gaps.empty());
}

/** @brief Missing rays at the end and at the start of a scan leave one run,
 * so the ring begins with the sensor between its two gaps. */
TEST(ScanToReference, LeavesGapAcrossRayZero)
{
  const Pose pose{1.5, -0.5, 0.8};
  const std::vector<double> ranges{0.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0.0};
  const std::vector<std::size_t> gaps{0, 1};
  const double bridge_rad = 2.5 * raySpacing(ranges.size());

  EXPECT_EQ(ringOf(ranges, pose, bridge_rad).gaps, gaps);
}

/** @brief The ring of a scan with a blind sector encloses what the scan saw. A
 * pose a little ahead of the sensor lies inside, and one a little behind it
 * does not, also when the blind sector is narrower than half a turn. */
TEST(ScanToReference, EnclosesWhatNarrowScanSaw)
{
  const double step_m = 0.3;
  const Pose sensor{2.6, 1.9, 0.4};
  for (const double field_of_view_rad :
    {11.0 * pi / 6.0, 1.5 * pi, pi, 2.0 * pi / 3.0})
  {
    SCOPED_TRACE(field_of_view_rad);

    const Reference ring = scanToReference(scanWithFieldOfView(sensor,
      irregularRoom(), narrow_ray_count, field_of_view_rad), sensor,
      Parameters{});

    EXPECT_TRUE(isInside(movedBack(sensor, -step_m), ring));
    EXPECT_FALSE(isInside(movedBack(sensor, step_m), ring));
  }
}

/** @brief The place where a scan with a gap was taken lies inside its ring at
 * every heading. A small step into the blind sector leads outside, and one the
 * other way stays inside. */
TEST(ScanToReference, HoldsPlaceOfSensorInside)
{
  const std::size_t heading_count = 72;
  const double small_step_m = 1e-6;
  for (const double field_of_view_rad : {11.0 * pi / 6.0, 1.5 * pi, pi})
  {
    for (std::size_t i = 0; i < heading_count; ++i)
    {
      const Pose sensor{2.6, 1.9, rayBearing(i, heading_count, 0.0)};
      SCOPED_TRACE(field_of_view_rad);
      SCOPED_TRACE(sensor.heading);

      const Reference ring = scanToReference(scanWithFieldOfView(sensor,
        irregularRoom(), narrow_ray_count, field_of_view_rad), sensor,
        Parameters{});

      EXPECT_TRUE(isInside(sensor, ring));
      EXPECT_TRUE(isInside(movedBack(sensor, -small_step_m), ring));
      EXPECT_FALSE(isInside(movedBack(sensor, small_step_m), ring));
    }
  }
}

/** @brief The corner of a map is no place that a scan was taken from, so the
 * crossings decide there as everywhere else on a wall. At the lowest left
 * corner of a rectangle no edge crosses the line along x. */
TEST(IsInside, LeavesTheCornerOfAMapToTheCrossings)
{
  EXPECT_FALSE(isInside({0.0, 0.0, 0.0}, {rectangle(4.0, 3.0)}));
}

/** @brief The ring of a scan of 270 degrees has the sensor and the end-points
 * of the scan and no other vertex. Its two gaps lie beside the sensor. */
TEST(ScanToReference, HoldsSensorAndEndPointsOfWideScan)
{
  const Pose sensor{2.6, 1.9, 0.4};
  const std::vector<double> scan = scanWithFieldOfView(sensor,
    irregularRoom(), narrow_ray_count, 1.5 * pi);

  const Reference ring = scanToReference(scan, sensor, Parameters{});

  Polygon expected = scanToPolygon(scan, sensor);
  expected.insert(expected.begin(), {sensor.x, sensor.y});
  ASSERT_EQ(ring.outline.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i)
  {
    EXPECT_EQ(ring.outline[i].x, expected[i].x) << "vertex " << i;
    EXPECT_EQ(ring.outline[i].y, expected[i].y) << "vertex " << i;
  }
  EXPECT_EQ(ring.gaps, (std::vector<std::size_t>{0, 1}));
}

/** @brief The jumps of a scan of a third of a turn lie at the end-points at
 * which its range steps to a nearer wall and back. */
TEST(ScanToReference, NamesJumpsOfNarrowScanByTheirEndPoints)
{
  const std::size_t first_near = 150;
  const std::size_t near_count = 30;
  const std::size_t first_seen = stepped_ray_count / 3;
  const std::size_t seen_count = stepped_ray_count / 3;
  const Pose sensor{0.0, 0.0, 0.0};
  const std::vector<double> complete = steppedScan(first_near, near_count);
  std::vector<double> scan(stepped_ray_count, infinity);
  std::copy_n(complete.begin() + first_seen, seen_count,
    scan.begin() + first_seen);

  const Reference ring = ringAtOrigin(scan);

  const Polygon end_points = scanToPolygon(complete, sensor);
  const std::vector<std::size_t> steps{first_near, first_near + near_count};
  ASSERT_EQ(ring.jumps.size(), steps.size());
  for (std::size_t i = 0; i < steps.size(); ++i)
  {
    EXPECT_EQ(ring.outline[ring.jumps[i]].x, end_points[steps[i]].x);
    EXPECT_EQ(ring.outline[ring.jumps[i]].y, end_points[steps[i]].y);
  }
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

/**
 * @brief Returns whether a point lies within one ray of a corner of a room, as
 * the sensor of a scan sees the two. The ring of that scan may cut the corner
 * there. Everywhere else in a convex room it lies on the walls.
 */
bool isBesideCorner(const Point& point, const Pose& sensor,
  const Polygon& room)
{
  const auto bearingOf = [&sensor](const Point& seen)
  {
    return std::atan2(seen.y - sensor.y, seen.x - sensor.x);
  };
  return std::ranges::any_of(room, [&](const Point& corner)
  {
    return std::abs(std::remainder(bearingOf(point) - bearingOf(corner),
      2.0 * pi)) <= raySpacing(narrow_ray_count);
  });
}

/** @brief What a cast gives, which is a range and whether it counts for every
 * ray. */
struct Cast
{
  std::vector<double> ranges;
  std::vector<double> known;
};

/** @brief Returns the cast from a pose against the ring of an earlier scan with
 * a field of view. */
Cast castAgainstNarrowScan(const Pose& pose, const Pose& earlier,
  const Polygon& room, double field_of_view_rad, JumpEdges jump_edges)
{
  const Reference ring = scanToReference(scanWithFieldOfView(earlier, room,
    narrow_ray_count, field_of_view_rad), earlier, Parameters{});
  Cast cast{std::vector<double>(narrow_ray_count),
    std::vector<double>(narrow_ray_count)};
  castScan(pose, ring, cast.ranges, cast.known, jump_edges);
  return cast;
}

/** @brief Expects every forward ray to count, and to have the range that it has
 * in the room itself unless the ring may cut a corner there. */
void expectForwardRaysOfRoom(const Cast& cast, const Pose& pose,
  const Pose& earlier, const Polygon& room)
{
  const std::vector<double> of_room = scanAt(pose, room, narrow_ray_count);
  const Polygon hits = scanToPolygon(of_room, pose);
  std::size_t rays_compared = 0;
  for (std::size_t i = 0; i < narrow_ray_count; ++i)
  {
    if (std::abs(rayBearing(i, narrow_ray_count, 0.0)) > forward_cone_rad)
    {
      continue;
    }
    EXPECT_EQ(cast.known[i], 1.0) << "ray " << i;
    if (!isBesideCorner(hits[i], earlier, room))
    {
      EXPECT_NEAR(cast.ranges[i], of_room[i], rounding_m) << "ray " << i;
      ++rays_compared;
    }
  }
  EXPECT_GT(rays_compared, 0U);
}

/**
 * @brief From behind the place of an earlier scan of half a turn, the forward
 * rays meet the walls that this scan saw, at the ranges that the room gives.
 * No ray that points backwards counts, because the scan saw nothing there. The
 * jumps count as walls, because the ring may have one beside a corner.
 */
TEST(CastScanAgainstNarrowScan, MeetsSeenWallsFromBehindItsSensor)
{
  const double step_back_m = 0.3;
  const Polygon room = irregularRoom();
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose pose = movedBack(earlier, step_back_m);
  ASSERT_TRUE(isInside(pose, {room}));

  const Cast cast = castAgainstNarrowScan(pose, earlier, room, pi,
    JumpEdges::walls);

  expectForwardRaysOfRoom(cast, pose, earlier, room);
  for (std::size_t i = 0; i < narrow_ray_count; ++i)
  {
    if (std::abs(rayBearing(i, narrow_ray_count, 0.0)) >
      pi / 2.0 + bearing_rounding_rad)
    {
      EXPECT_EQ(cast.known[i], 0.0) << "ray " << i;
    }
  }
}

/**
 * @brief From the place of an earlier scan of half a turn, exactly the rays
 * that this scan measured count, and they have its ranges.
 */
TEST(CastScanAgainstNarrowScan, GivesHalfTurnScanAtItsOwnPlace)
{
  for (const double heading : {0.0, 0.3, 0.7, 1.1, 1.9, 2.6})
  {
    SCOPED_TRACE(heading);
    const Pose pose{2.6, 1.9, heading};
    const std::vector<double> scan =
      scanWithFieldOfView(pose, irregularRoom(), narrow_ray_count, pi);

    const Cast cast =
      castAgainstNarrowScan(pose, pose, irregularRoom(), pi,
        JumpEdges::unseen);

    for (std::size_t i = 0; i < narrow_ray_count; ++i)
    {
      EXPECT_EQ(cast.known[i], isMissing(scan[i]) ? 0.0 : 1.0) << "ray " << i;
      if (!isMissing(scan[i]))
      {
        EXPECT_NEAR(cast.ranges[i], scan[i], rounding_m) << "ray " << i;
      }
    }
  }
}

/**
 * @brief The forward rays meet the walls of an earlier scan of 270 degrees also
 * from behind the straight line across its blind sector. The ranges are those
 * that the room gives. The jumps count as walls, as in the test from behind.
 */
TEST(CastScanAgainstNarrowScan, MeetsSeenWallsFromBeyondItsBlindSector)
{
  const double field_of_view_rad = 1.5 * pi;
  const double beyond_line_m = 0.3;
  const Polygon room = rectangle(6.0, 2.0);
  const Pose earlier{2.5, 1.0, 0.0};
  const double line_m = lineBehindSensor(scanWithFieldOfView(earlier, room,
    narrow_ray_count, field_of_view_rad), field_of_view_rad);
  const Pose pose = movedBack(earlier, line_m + beyond_line_m);
  ASSERT_GT(line_m, 0.0);
  ASSERT_TRUE(isInside(pose, {room}));

  expectForwardRaysOfRoom(
    castAgainstNarrowScan(pose, earlier, room, field_of_view_rad,
      JumpEdges::walls), pose, earlier, room);
}

/**
 * @brief The cast against the ring of a narrow scan is the same as against its
 * end-points closed by one straight gap, from in front of the sensor, from its
 * place and from behind it.
 */
TEST(CastScanAgainstNarrowScan, IsThatOfItsEndPointsClosedByOneGap)
{
  const Pose sensor{2.6, 1.9, 0.4};
  for (const double field_of_view_rad :
    {11.0 * pi / 6.0, 1.5 * pi, pi, 2.0 * pi / 3.0})
  {
    const std::vector<double> scan = scanWithFieldOfView(sensor,
      irregularRoom(), narrow_ray_count, field_of_view_rad);
    Reference closed_by_one_gap{scanToPolygon(scan, sensor)};
    closed_by_one_gap.gaps = {0};
    closed_by_one_gap.one_sided = true;
    std::vector<double> ranges(narrow_ray_count);
    std::vector<double> known(narrow_ray_count);
    for (const double step_back_m : {-0.3, 0.0, 0.3})
    {
      SCOPED_TRACE(step_back_m);
      const Pose pose = movedBack(sensor, step_back_m);

      const Cast cast = castAgainstNarrowScan(pose, sensor, irregularRoom(),
        field_of_view_rad, JumpEdges::walls);

      castScan(pose, closed_by_one_gap, ranges, known, JumpEdges::walls);
      EXPECT_EQ(cast.ranges, ranges);
      EXPECT_EQ(cast.known, known);
    }
  }
}

/** @brief From outside a room no ray counts against the ring of a whole scan
 * taken inside it, because every ray meets its first wall from behind. */
TEST(CastScan, CountsNoWallOfRingMetFromBehind)
{
  const double beyond_wall_m = 0.3;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose outside{earlier.x, -beyond_wall_m, pi / 2.0};
  const Reference ring = scanToReference(
    scanAt(earlier, irregularRoom(), narrow_ray_count), earlier, Parameters{});
  ASSERT_FALSE(isInside(outside, {irregularRoom()}));
  std::vector<double> ranges(narrow_ray_count);
  std::vector<double> known(narrow_ray_count);

  castScan(outside, ring, ranges, known);

  EXPECT_EQ(std::ranges::count(known, 1.0), 0);
}

/** @brief A jump of a ring stays unseen when an edge before it is a gap and a
 * jump at once. No ray counts at either edge, and every other ray does. */
TEST(CastScan, HidesJumpAfterEdgeThatIsGapAndJump)
{
  const std::size_t gap_and_jump = 1;
  const std::size_t jump = 3;
  const Pose pose{2.6, 1.9, 0.4};
  Reference ring{irregularRoom()};
  ring.gaps = {gap_and_jump};
  ring.jumps = {gap_and_jump, jump};
  ring.one_sided = true;
  Reference both_edges_open{irregularRoom()};
  both_edges_open.gaps = {gap_and_jump, jump};
  std::vector<double> ranges(narrow_ray_count);
  std::vector<double> known(narrow_ray_count);
  std::vector<double> expected(narrow_ray_count);

  castScan(pose, both_edges_open, ranges, expected);
  castScan(pose, ring, ranges, known);

  EXPECT_EQ(known, expected);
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

/** @brief The ring of a whole scan has a wall. That of a scan with one measured
 * ray, or with none, has no wall, because a wall joins two end-points. */
TEST(HasWall, NeedsTwoEndPoints)
{
  const std::vector<double> none(stepped_ray_count, infinity);
  std::vector<double> single = none;
  single.front() = far_wall_m;

  EXPECT_TRUE(hasWall(ringAtOrigin(steppedScan(first_near_ray,
    near_ray_count))));
  EXPECT_FALSE(hasWall(ringAtOrigin(single)));
  EXPECT_FALSE(hasWall(ringAtOrigin(none)));
}

/** @brief Two measured rays make a wall when they are neighbours, and none
 * when a wide run of missing rays lies on both sides between them. */
TEST(HasWall, NeedsNeighbouringRays)
{
  std::vector<double> neighbours(stepped_ray_count, infinity);
  neighbours[0] = far_wall_m;
  std::vector<double> apart = neighbours;
  neighbours[1] = far_wall_m;
  apart[stepped_ray_count / 2] = far_wall_m;

  EXPECT_TRUE(hasWall(ringAtOrigin(neighbours)));
  EXPECT_FALSE(hasWall(ringAtOrigin(apart)));
}

/** @brief An edge that is a gap, a jump or both is no wall, in every ring of
 * the reference. One other edge in any ring is enough. */
TEST(HasWall, CountsNoGapAndNoJump)
{
  Reference reference{pillar_corners};
  reference.gaps = {0, 1};
  reference.jumps = {1, 2};
  EXPECT_FALSE(hasWall(reference));

  reference.jumps = {1};
  EXPECT_TRUE(hasWall(reference));

  Reference two_rings = roomWithPillar();
  const std::size_t pillar = two_rings.ring_starts.front();
  two_rings.jumps.resize(pillar);
  std::iota(two_rings.jumps.begin(), two_rings.jumps.end(), 0);
  EXPECT_TRUE(hasWall(two_rings));
}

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
