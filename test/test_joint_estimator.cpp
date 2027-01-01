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

#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/LU>
#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"

namespace chord_localisation::test
{
namespace
{

constexpr double pi = std::numbers::pi;
constexpr std::size_t ray_count = 360;

/** @brief What rounding may add to a bound of the estimate. */
constexpr double rounding = 1e-12;

/** @brief The rays that a disturbed scan has wrong, and by how much. */
constexpr std::size_t first_wrong_ray = 100;
constexpr std::size_t wrong_ray_count = 12;
constexpr double excess_m = 5.0;

/** @brief The noise of a range difference that leaves the acceptance test
 * with its offset alone. */
constexpr double no_noise_m = 0.0;

/** @brief A limit on the range differences, in robust deviations, that no
 * difference of these tests reaches. */
constexpr double no_limit_deviations = 1e9;

/** @brief Returns a noiseless scan of the irregular room. */
std::vector<double> cleanScan(const Pose& truth)
{
  return scanAt(truth, irregularRoom(), ray_count);
}

/** @brief Returns the clean scan with a few ranges made far too long. */
std::vector<double> disturbedScan(const Pose& truth)
{
  std::vector<double> scan = cleanScan(truth);
  for (std::size_t i = 0; i < wrong_ray_count; ++i)
  {
    scan[first_wrong_ray + i] += excess_m;
  }
  return scan;
}

/** @brief Returns the clean scan with a run of its rays set to one value. */
std::vector<double> scanWithRun(const Pose& truth, std::size_t first,
  std::size_t count, double value)
{
  std::vector<double> scan = cleanScan(truth);
  std::fill_n(scan.begin() + static_cast<std::ptrdiff_t>(first), count,
    value);
  return scan;
}

/** @brief Returns the clean scan with every other ray set to one value. */
std::vector<double> scanWithEveryOther(const Pose& truth, double value)
{
  std::vector<double> scan = cleanScan(truth);
  for (std::size_t i = 0; i < scan.size(); i += 2)
  {
    scan[i] = value;
  }
  return scan;
}

/** @brief Returns the mean absolute difference between two scans. */
double meanDifference(const std::vector<double>& a,
  const std::vector<double>& b)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
  {
    sum += std::abs(a[i] - b[i]);
  }
  return sum / static_cast<double>(a.size());
}

/** @brief Returns the limit on the range differences between two scans, which
 * is a number of robust deviations of them. */
double limitOf(const std::vector<double>& a, const std::vector<double>& b,
  const Parameters& parameters)
{
  std::vector<double> differences(a.size());
  std::ranges::transform(a, b, differences.begin(),
    [](double x, double y) { return std::abs(x - y); });
  std::ranges::sort(differences);
  const std::size_t middle = differences.size() / 2;
  const double median = differences.size() % 2 == 1 ? differences[middle] :
    0.5 * (differences[middle - 1] + differences[middle]);
  return parameters.limit_deviations * median_to_deviation * median;
}

/** @brief Returns the mean over the rays of the squared range differences, each
 * cut to a limit. */
double limitedCost(const std::vector<double>& a, const std::vector<double>& b,
  double limit)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
  {
    const double difference = std::min(std::abs(a[i] - b[i]), limit);
    sum += difference * difference;
  }
  return sum / static_cast<double>(a.size());
}

/** @brief Eight rays that meet one wall of the irregular room from the pose
 * (2.6, 1.9, 0.4). They fix no position along that wall. */
constexpr std::array<std::size_t, 8> rays_of_one_wall{
  20, 24, 28, 32, 36, 40, 44, 48};

/** @brief Returns the clean scan with every ray missing but those of one wall
 * and the ones given. */
std::vector<double> scanOfOneWallAnd(const Pose& truth,
  const std::vector<std::size_t>& others)
{
  const std::vector<double> clean = cleanScan(truth);
  std::vector<double> scan(ray_count, 0.0);
  const auto keep = [&](std::size_t ray) { scan[ray] = clean[ray]; };
  std::ranges::for_each(rays_of_one_wall, keep);
  std::ranges::for_each(others, keep);
  return scan;
}

/** @brief Adds noise to every measured range of a scan. */
void addNoise(std::vector<double>& scan,
  std::normal_distribution<double>& noise, std::mt19937_64& engine)
{
  for (double& range : scan)
  {
    range += range > 0.0 ? noise(engine) : 0.0;
  }
}

/** @brief Returns the RMS error of a number of results over the RMS deviation
 * that their covariances give, in x, y and heading. The function gives one
 * result at a time. */
Eigen::Array3d errorOverPrediction(const Pose& truth, std::size_t count,
  const std::function<Estimate()>& nextResult)
{
  Eigen::Array3d squared_error = Eigen::Array3d::Zero();
  Eigen::Array3d variance = Eigen::Array3d::Zero();
  for (std::size_t i = 0; i < count; ++i)
  {
    const Estimate estimate = nextResult();
    const Eigen::Array3d error(estimate.pose.x - truth.x,
      estimate.pose.y - truth.y, estimate.pose.heading - truth.heading);
    squared_error += error.square();
    variance += estimate.covariance.value().diagonal().array();
  }
  return (squared_error / variance).sqrt();
}

/** @brief Expects three ratios to lie within the two bounds. */
void expectWithin(const Eigen::Array3d& ratios, double least, double largest)
{
  EXPECT_GT(ratios.minCoeff(), least) << ratios.transpose();
  EXPECT_LT(ratios.maxCoeff(), largest) << ratios.transpose();
}

/** @brief Expects two poses to lie within a distance and an angle of each
 * other. */
void expectPose(const Pose& actual, const Pose& expected, double within_m,
  double within_rad)
{
  EXPECT_LE(positionDifference(actual, expected), within_m);
  EXPECT_LE(headingDifference(actual, expected), within_rad);
}

/** @brief Expects a pose to be another one, to within the step at which a
 * stage ends. */
void expectPoseOfStages(const Pose& actual, const Pose& expected)
{
  const Parameters parameters;
  expectPose(actual, expected, parameters.step_epsilon_xy_m,
    parameters.step_epsilon_heading_rad);
}

/** @brief Returns settings with one stage of one step and no last stage, so
 * that a pass takes one step at most. */
Parameters oneStepParameters()
{
  Parameters parameters;
  parameters.schedule = {2};
  parameters.steps_per_stage = 1;
  parameters.last_stage_steps = 0;
  return parameters;
}

/** @brief Gives the poses of a list in order and counts them. */
class ListedRestarts
{
  public:

  explicit ListedRestarts(std::vector<Pose> poses) : poses_(std::move(poses))
  {
  }

  /** @brief Returns a source that takes its poses from this list. */
  RestartSource source()
  {
    return [this] { return poses_.at(taken_++); };
  }

  /** @brief Returns the number of poses taken. */
  std::size_t taken() const
  {
    return taken_;
  }

  private:

  std::vector<Pose> poses_;
  std::size_t taken_{0};
};

/** @brief Returns a room of 4 by 3 m with a partition that hides a part of it,
 * as a list of corners. The wall on the right ends at the third corner. */
Polygon roomWithPartition()
{
  return {{0.0, 0.0}, {4.0, 0.0}, {4.0, 3.0}, {2.3, 3.0}, {2.3, 1.0},
    {2.0, 1.0}, {2.0, 3.0}, {0.0, 3.0}};
}

/** @brief A true pose and the pose at which the estimate starts. */
struct Displacement
{
  Pose truth;
  Pose start;
};

class MatchFromDisplacedPose : public ::testing::TestWithParam<Displacement>
{
};

/**
 * @brief Without noise a match returns the pose at which the scan was cast, to
 * within the step at which a stage ends, from any heading within the bounds.
 */
TEST_P(MatchFromDisplacedPose, RecoversTruePose)
{
  const auto [truth, start] = GetParam();

  const Estimate estimate = JointEstimator(Parameters{}, ray_count).match(
    cleanScan(truth), {irregularRoom()}, start, std::nullopt, {}).value();

  expectPoseOfStages(estimate.pose, truth);
}

INSTANTIATE_TEST_SUITE_P(Displacements, MatchFromDisplacedPose,
  ::testing::Values(
    Displacement{{2.6, 1.9, 0.4}, {2.6, 1.9, 0.4}},
    Displacement{{2.6, 1.9, 0.4}, {2.75, 1.75, 0.1}},
    Displacement{{2.6, 1.9, 0.4}, {2.75, 1.75, -0.38}},
    Displacement{{2.6, 1.9, 0.4}, {2.45, 2.05, 1.18}},
    Displacement{{1.4, 1.1, -1.2}, {1.25, 1.2, -0.6}},
    Displacement{{4.3, 2.4, pi - 0.1}, {4.4, 2.25, -pi + 0.2}}));

class SolveWithMissingRays : public ::testing::TestWithParam<double>
{
  protected:

  /** @brief Expects solve to return the true pose, to within the step at
   * which a stage ends, from a scan with missing rays. */
  void expectRecovery(const std::vector<double>& scan) const
  {
    const Estimate estimate = JointEstimator(Parameters{}, ray_count).solve(
      scan, {irregularRoom()}, start_, start_);

    expectPoseOfStages(estimate.pose, truth_);
  }

  const Pose truth_{2.6, 1.9, 0.4};
  const Pose start_{2.75, 1.75, 0.1};
};

/**
 * @brief A match returns the true pose in a room with a partition, from
 * headings up to the bounds away. From some of these headings the stages alone
 * end in a wrong place.
 */
TEST(Match, FindsHeadingWithinBounds)
{
  const Parameters parameters;
  const double turn_step_rad = 0.11;
  const Reference room{roomWithPartition()};
  JointEstimator estimator(parameters, ray_count);

  for (const Pose truth : {Pose{1.4, 1.1, -1.2}, Pose{1.0, 1.2, 0.3}})
  {
    const std::vector<double> scan =
      scanAt(truth, room.outline, ray_count);
    for (double turn = -parameters.bound_heading_rad;
      turn <= parameters.bound_heading_rad; turn += turn_step_rad)
    {
      const Pose initial{truth.x + 0.15, truth.y - 0.15,
        truth.heading + turn};
      SCOPED_TRACE(turn);
      const Estimate estimate =
        estimator.match(scan, room, initial, std::nullopt, {}).value();

      expectPoseOfStages(estimate.pose, truth);
    }
  }
}

/**
 * @brief In a room about 1 m wide a match returns the true pose from a start
 * 0.2 m to either side and turned by 0.55 to 0.75 rad either way. There the
 * wrong position raises the mean absolute range difference at the right
 * heading above that at a wrong one, so the search for the heading has to
 * allow for a shift.
 */
TEST(Match, FindsHeadingInSmallRoomFromShiftedStart)
{
  const Reference room{{{0.0, 0.0}, {0.9, 0.0}, {1.0, 0.5}, {0.9, 1.1},
    {0.0, 1.0}}};
  const Pose truth{0.45, 0.5, 0.3};
  const std::vector<double> scan = scanAt(truth, room.outline, ray_count);
  JointEstimator estimator(Parameters{}, ray_count);

  for (const double side : {-1.0, 1.0})
  {
    for (const double turn : {0.55, 0.65, 0.75})
    {
      SCOPED_TRACE(side * turn);
      const Pose initial{truth.x + side * 0.2, truth.y - side * 0.05,
        truth.heading + side * turn};
      const Estimate estimate =
        estimator.match(scan, room, initial, std::nullopt, {}).value();

      expectPoseOfStages(estimate.pose, truth);
    }
  }
}

/** @brief A room with walls of one length around the origin, which looks the
 * same after a turn by one wall. */
struct SymmetricRoom
{
  std::size_t wall_count;
  /** @brief The number of rays of a scan. The turns in the search for the
   * heading then include the turn by one wall. Only the room with 2000 walls
   * has none of that size, because it stands for a circle. */
  std::size_t ray_count;
};

/** @brief Returns the corners of a symmetric room. */
Polygon outlineOf(const SymmetricRoom& room)
{
  const double corner_distance_m = 3.0;
  Polygon outline;
  for (std::size_t i = 0; i < room.wall_count; ++i)
  {
    const double bearing =
      2.0 * pi * static_cast<double>(i) / static_cast<double>(room.wall_count);
    outline.push_back({corner_distance_m * std::cos(bearing),
      corner_distance_m * std::sin(bearing)});
  }
  return outline;
}

/** @brief Returns a scan with noise on every range. */
std::vector<double> noisyScanAt(const Pose& pose, const Polygon& polygon,
  std::size_t rays, std::mt19937_64& engine)
{
  const double range_noise_m = 0.03;
  std::normal_distribution<double> noise(0.0, range_noise_m);
  std::vector<double> scan = scanAt(pose, polygon, rays);
  std::ranges::for_each(scan, [&](double& range) { range += noise(engine); });
  return scan;
}

/** @brief Returns the angle between two turns that the search for the heading
 * compares. It is the largest whole number of rays that gives the highest
 * harmonic of the schedule two samples per period. */
double turnStep(const Parameters& parameters, std::size_t rays)
{
  const std::size_t samples = 2 * (parameters.schedule.back() + 1);
  return static_cast<double>(rays / samples) * raySpacing(rays);
}

class MatchInSymmetricRoom : public ::testing::TestWithParam<SymmetricRoom>
{
};

/**
 * @brief In a room that looks the same after a turn, the stages start at the
 * heading of the initial estimate, whatever the noise of the scan. With no step
 * in any stage a match returns the pose at which they start.
 */
TEST_P(MatchInSymmetricRoom, StartsAtInitialHeading)
{
  Parameters parameters;
  parameters.steps_per_stage = 0;
  parameters.last_stage_steps = 0;
  const std::size_t rays = GetParam().ray_count;
  const Reference room{outlineOf(GetParam())};
  const Pose truth{0.0, 0.0, 0.3};
  const Pose initial{0.1, -0.05, truth.heading};
  const std::size_t draws = 50;
  std::mt19937_64 engine(11);
  JointEstimator estimator(parameters, rays);

  for (std::size_t i = 0; i < draws; ++i)
  {
    SCOPED_TRACE(i);
    const Estimate estimate = estimator.match(
      noisyScanAt(truth, room.outline, rays, engine), room, initial,
      std::nullopt, {}).value();

    EXPECT_LE(headingDifference(estimate.pose, initial), rounding);
  }
}

INSTANTIATE_TEST_SUITE_P(Rooms, MatchInSymmetricRoom,
  ::testing::Values(SymmetricRoom{8, 720}, SymmetricRoom{12, 360},
    SymmetricRoom{180, 360}, SymmetricRoom{2000, 360}));

/**
 * @brief In an octagon a match keeps the initial heading, which is the true
 * one, to within one turn of the search for the heading. An eighth of a turn
 * either way lies within the bounds and fits the scan as well.
 */
TEST(Match, KeepsHeadingInOctagon)
{
  const Parameters parameters;
  const SymmetricRoom octagon{8, 720};
  const Reference room{outlineOf(octagon)};
  const Pose truth{0.0, 0.0, 0.3};
  const Pose initial{0.1, -0.05, truth.heading};
  const std::size_t draws = 50;
  std::mt19937_64 engine(12);
  JointEstimator estimator(parameters, octagon.ray_count);

  for (std::size_t i = 0; i < draws; ++i)
  {
    SCOPED_TRACE(i);
    const Estimate estimate = estimator.match(
      noisyScanAt(truth, room.outline, octagon.ray_count, engine), room,
      initial, std::nullopt, {}).value();

    EXPECT_LE(headingDifference(estimate.pose, truth),
      turnStep(parameters, octagon.ray_count));
  }
}

/**
 * @brief In an octagon with a niche in one wall a match finds the true heading
 * from an eighth of a turn to either side, because the rays into the niche tell
 * the walls apart.
 */
TEST(Match, TurnsToNicheOfOctagon)
{
  const Parameters parameters;
  const SymmetricRoom octagon{8, 720};
  const double eighth_rad = pi / 4.0;
  const double niche_depth_m = 0.5;
  const double niche_start = 0.25;
  const double niche_end = 0.75;
  Polygon outline = outlineOf(octagon);
  const auto alongFirstWall = [&, first = outline[0], second = outline[1]](
    double share, double depth_m)
  {
    const double outwards = eighth_rad / 2.0;
    return Point{std::lerp(first.x, second.x, share) +
      depth_m * std::cos(outwards),
      std::lerp(first.y, second.y, share) + depth_m * std::sin(outwards)};
  };
  outline.insert(outline.begin() + 1,
    {alongFirstWall(niche_start, 0.0),
      alongFirstWall(niche_start, niche_depth_m),
      alongFirstWall(niche_end, niche_depth_m),
      alongFirstWall(niche_end, 0.0)});
  const Reference room{outline};
  const Pose truth{0.0, 0.0, 0.3};
  const std::size_t draws = 50;
  std::mt19937_64 engine(13);
  JointEstimator estimator(parameters, octagon.ray_count);

  for (std::size_t i = 0; i < draws; ++i)
  {
    for (const double turn : {-eighth_rad, eighth_rad})
    {
      SCOPED_TRACE(i);
      SCOPED_TRACE(turn);
      const Pose initial{0.1, -0.05, truth.heading + turn};
      const Estimate estimate = estimator.match(
        noisyScanAt(truth, room.outline, octagon.ray_count, engine), room,
        initial, std::nullopt, {}).value();

      EXPECT_LE(headingDifference(estimate.pose, truth),
        turnStep(parameters, octagon.ray_count));
    }
  }
}

/** @brief Without noise solve returns the true pose when a quarter of the
 * rays, all next to each other, are missing. */
TEST_P(SolveWithMissingRays, RecoversTruePoseFromScanWithGap)
{
  const std::size_t first = 270;
  expectRecovery(scanWithRun(truth_, first, ray_count - first, GetParam()));
}

/** @brief Without noise solve returns the true pose from the measured rays of
 * less than half a turn. */
TEST_P(SolveWithMissingRays, RecoversTruePoseFromLessThanHalfATurn)
{
  const std::size_t missing = 220;
  expectRecovery(scanWithRun(truth_, 0, missing, GetParam()));
}

/** @brief Without noise solve returns the true pose when every other ray is
 * missing. */
TEST_P(SolveWithMissingRays, RecoversTruePoseFromEveryOtherRay)
{
  expectRecovery(scanWithEveryOther(truth_, GetParam()));
}

INSTANTIATE_TEST_SUITE_P(Markers, SolveWithMissingRays,
  ::testing::Values(0.0, -1.0, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()));

/**
 * @brief When single rays are missing here and there, the first stage takes
 * the bridges for walls. Its result is then nearer to that of the complete scan
 * than it is without bridges.
 */
TEST(Solve, BridgesShortRunsOfMissingRaysAtFirst)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose start{2.75, 1.75, 0.1};
  const double largest_share = 0.1;
  const double missing_share = 0.2;
  std::vector<double> scan = cleanScan(truth);
  std::mt19937_64 engine(1);
  std::bernoulli_distribution is_missing(missing_share);
  std::ranges::replace_if(scan, [&](double) { return is_missing(engine); },
    0.0);
  const Parameters bridging = oneStepParameters();
  Parameters measured_only = bridging;
  measured_only.bridges_below_harmonic = 0;

  const auto poseFrom = [&](const Parameters& parameters,
    const std::vector<double>& ranges)
  {
    return JointEstimator(parameters, ray_count).solve(ranges,
      {irregularRoom()}, start, start).pose;
  };
  const Pose from_complete = poseFrom(bridging, cleanScan(truth));

  EXPECT_LT(positionDifference(poseFrom(bridging, scan), from_complete),
    largest_share *
      positionDifference(poseFrom(measured_only, scan), from_complete));
}

/** @brief Returns the clean scan without the rays at the two right corners of
 * the room, four rays each, which a straight edge bridges wrongly. */
std::vector<double> scanWithoutCorners(const Pose& truth)
{
  const std::size_t missing_per_corner = 4;
  std::vector<double> scan = cleanScan(truth);
  for (const Point& corner : {Point{5.0, 0.0}, Point{6.0, 2.5}})
  {
    const double turn = std::remainder(std::atan2(corner.y - truth.y,
      corner.x - truth.x) - truth.heading, 2.0 * pi) + pi;
    const std::size_t first = static_cast<std::size_t>(
      turn / raySpacing(ray_count)) - missing_per_corner / 2 + 1;
    std::fill_n(scan.begin() + static_cast<std::ptrdiff_t>(first),
      missing_per_corner, 0.0);
  }
  return scan;
}

/**
 * @brief The later stages of the schedule take the measured rays alone.
 * Bridges across two corners pull the result away when they hold in every
 * stage, and do not when they hold in the first stages only. The limit is out
 * of reach, because it would cut the pull of the bridges, and there is no last
 * stage, because it takes the measured rays alone.
 */
TEST(Solve, DropsBridgesInLaterStages)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose start{2.7, 1.8, 0.3};
  Parameters parameters;
  parameters.limit_deviations = no_limit_deviations;
  parameters.last_stage_steps = 0;
  Parameters always_bridging = parameters;
  always_bridging.bridges_below_harmonic = parameters.schedule.back() + 1;

  const auto errorWith = [&](const Parameters& settings)
  {
    return positionDifference(JointEstimator(settings, ray_count).solve(
      scanWithoutCorners(truth), {irregularRoom()}, start, start).pose, truth);
  };

  EXPECT_LE(errorWith(parameters), parameters.step_epsilon_xy_m);
  EXPECT_GT(errorWith(always_bridging), parameters.step_epsilon_xy_m);
}

/**
 * @brief In the scan of the result the rays that stop at a gap are missing, and
 * its spread is the mean difference over the measured rays that meet a wall,
 * also when the schedule ends while the bridges hold.
 */
TEST(Solve, ReportsScanAndSpreadOfRaysThatCount)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose start{2.7, 1.8, 0.2};
  const std::size_t right_wall = 2;
  const Reference reference{irregularRoom(), {right_wall}};
  const Parameters parameters = oneStepParameters();
  const std::vector<double> scan = scanWithoutCorners(truth);

  const Estimate estimate = JointEstimator(parameters, ray_count).solve(scan,
    reference, start, start);

  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);
  castScan(estimate.pose, reference, ranges, known);
  double sum = 0.0;
  std::size_t count = 0;
  for (std::size_t i = 0; i < ray_count; ++i)
  {
    EXPECT_EQ(isMissing(estimate.scan[i]), known[i] == 0.0) << "ray " << i;
    if (!isMissing(scan[i]) && known[i] > 0.0)
    {
      sum += std::abs(scan[i] - ranges[i]);
      ++count;
    }
  }
  EXPECT_NEAR(estimate.spread, sum / static_cast<double>(count), rounding);
}

/**
 * @brief A quarter of the reference scan is missing, and solve returns the
 * true pose. When the same ring counts as closed, the edge across the missing
 * rays pulls the result away.
 */
TEST(Solve, LeavesGapOfReferenceOut)
{
  const Parameters parameters;
  const Pose truth{2.6, 1.9, 0.4};
  const Pose earlier{2.75, 1.75, 0.1};
  const std::size_t reference_ray_count = 3600;
  std::vector<double> reference_scan =
    scanAt(earlier, irregularRoom(), reference_ray_count);
  std::fill_n(reference_scan.begin(), reference_ray_count / 4, 0.0);
  const Reference reference =
    scanToReference(reference_scan, earlier, parameters);

  const auto errorAgainst = [&](const Reference& ring)
  {
    return positionDifference(JointEstimator(parameters, ray_count).solve(
      cleanScan(truth), ring, earlier, earlier).pose,
      truth);
  };

  EXPECT_LE(errorAgainst(reference), parameters.step_epsilon_xy_m);
  EXPECT_GT(errorAgainst({reference.outline}), parameters.step_epsilon_xy_m);
}

/** @brief The rays of an earlier scan with a blind sector. They lie so close
 * together that its ring cuts the corners of a room by little. */
constexpr std::size_t earlier_ray_count = 3600;

/** @brief Returns the ring of an earlier scan with a field of view. */
Reference narrowRing(const Pose& earlier, const Polygon& room,
  double field_of_view_rad)
{
  return scanToReference(scanWithFieldOfView(earlier, room, earlier_ray_count,
    field_of_view_rad), earlier, Parameters{});
}

class MatchOfNarrowScans : public ::testing::TestWithParam<double>
{
};

/**
 * @brief A match of two scans of one sensor with a blind sector of half a turn
 * or more returns the true pose, from a start at the pose of the earlier scan.
 */
TEST_P(MatchOfNarrowScans, RecoversTruePose)
{
  const double field_of_view_rad = GetParam();
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose truth{earlier.x + 0.10, earlier.y - 0.05,
    earlier.heading + 0.15};

  const std::optional<Estimate> estimate =
    JointEstimator(Parameters{}, ray_count).match(
      scanWithFieldOfView(truth, irregularRoom(), ray_count,
        field_of_view_rad),
      narrowRing(earlier, irregularRoom(), field_of_view_rad), earlier,
      std::nullopt, {});

  ASSERT_TRUE(estimate.has_value());
  expectPoseOfStages(estimate->pose, truth);
}

INSTANTIATE_TEST_SUITE_P(FieldsOfView, MatchOfNarrowScans,
  ::testing::Values(pi, 2.0 * pi / 3.0, pi / 2.0));

/**
 * @brief In a corridor a match returns the true pose when the sensor has backed
 * up past the straight line across the blind sector of the earlier scan.
 */
TEST(Match, RecoversPoseFromBeyondBlindSectorOfEarlierScan)
{
  const double field_of_view_rad = 200.0 * pi / 180.0;
  const double step_back_m = 0.15;
  const Polygon corridor = rectangle(6.0, 1.2);
  const Pose earlier{2.5, 0.6, 0.0};
  const Pose truth = movedBack(earlier, step_back_m);
  const double line_m = lineBehindSensor(scanWithFieldOfView(earlier, corridor,
    earlier_ray_count, field_of_view_rad), field_of_view_rad);
  ASSERT_GT(line_m, 0.0);
  ASSERT_GT(step_back_m, line_m);

  const std::optional<Estimate> estimate =
    JointEstimator(Parameters{}, ray_count).match(
      scanWithFieldOfView(truth, corridor, ray_count, field_of_view_rad),
      narrowRing(earlier, corridor, field_of_view_rad), truth, std::nullopt,
      {});

  ASSERT_TRUE(estimate.has_value());
  expectPoseOfStages(estimate->pose, truth);
}

/**
 * @brief A match against an earlier scan of 270 degrees returns the true pose
 * when the step towards it takes many rays past the end of the walls that the
 * earlier scan saw.
 */
TEST(Match, RecoversPoseWhenRaysPassEndOfEarlierScan)
{
  const double field_of_view_rad = 1.5 * pi;
  const double offset_m = 0.2;
  const Polygon room = roomWithPartition();
  const Pose earlier{3.1, 2.1, -1.0};
  const Pose truth{earlier.x - offset_m, earlier.y + offset_m,
    earlier.heading};

  const std::optional<Estimate> estimate =
    JointEstimator(Parameters{}, ray_count).match(
      scanWithFieldOfView(truth, room, ray_count, field_of_view_rad),
      narrowRing(earlier, room, field_of_view_rad), earlier, std::nullopt,
      {});

  ASSERT_TRUE(estimate.has_value());
  expectPoseOfStages(estimate->pose, truth);
}

/**
 * @brief A match against an earlier scan of half a turn returns the true pose
 * where a step that sheds rays fits the rays it keeps worse than before. Such a
 * step is refused, because both sides are judged on the rays that it keeps.
 */
TEST(Match, RefusesStepThatOnlyShedsRays)
{
  const double offset_m = 0.2;
  const double turn_rad = 0.3;
  const Polygon room = rectangle(5.0, 3.0);
  const Pose earlier{2.1, 1.8, -2.0};
  const Pose truth{earlier.x + offset_m, earlier.y - offset_m,
    earlier.heading + turn_rad};

  const std::optional<Estimate> estimate =
    JointEstimator(Parameters{}, ray_count).match(
      scanWithFieldOfView(truth, room, ray_count, pi),
      narrowRing(earlier, room, pi), earlier, std::nullopt, {});

  ASSERT_TRUE(estimate.has_value());
  expectPoseOfStages(estimate->pose, truth);
}

/**
 * @brief The result stays within the bounds around the centre when the true
 * pose lies outside them, and reaches the true pose when the bounds hold it.
 */
TEST(Solve, StaysWithinBoundsAroundCentre)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose centre{2.3, 2.1, -0.1};
  const Pose start{2.35, 2.05, 0.0};
  Parameters wide;
  wide.bound_xy_m = 0.5;
  wide.bound_heading_rad = 1.0;
  Parameters tight;
  tight.bound_xy_m = 0.1;
  tight.bound_heading_rad = 0.2;
  ASSERT_GT(truth.x - centre.x, tight.bound_xy_m);
  ASSERT_GT(centre.y - truth.y, tight.bound_xy_m);
  ASSERT_GT(truth.heading - centre.heading, tight.bound_heading_rad);

  const auto poseWithin = [&](const Parameters& parameters)
  {
    return JointEstimator(parameters, ray_count).solve(cleanScan(truth),
      {irregularRoom()}, start, centre).pose;
  };

  EXPECT_LE(positionDifference(poseWithin(wide), truth),
    wide.step_epsilon_xy_m);
  const Pose bounded = poseWithin(tight);
  EXPECT_LE(std::abs(bounded.x - centre.x), tight.bound_xy_m + rounding);
  EXPECT_LE(std::abs(bounded.y - centre.y), tight.bound_xy_m + rounding);
  EXPECT_LE(headingDifference(bounded, centre),
    tight.bound_heading_rad + rounding);
}

/**
 * @brief With a few ranges far too long, the limit on the range differences
 * leaves the stages less than a tenth of the pose error that they have without
 * it. Neither run has a last stage.
 */
TEST(Solve, LimitReducesErrorFromWrongRanges)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose start{2.7, 1.8, 0.2};
  const double largest_share = 0.1;
  Parameters limited;
  limited.last_stage_steps = 0;
  Parameters unlimited = limited;
  unlimited.limit_deviations = no_limit_deviations;

  const auto poseWith = [&](const Parameters& parameters)
  {
    return JointEstimator(parameters, ray_count).solve(disturbedScan(truth),
      {irregularRoom()}, start, start).pose;
  };
  const Pose with_limit = poseWith(limited);
  const Pose without_limit = poseWith(unlimited);

  EXPECT_LT(positionDifference(with_limit, truth),
    largest_share * positionDifference(without_limit, truth));
  EXPECT_LT(headingDifference(with_limit, truth),
    largest_share * headingDifference(without_limit, truth));
}

/**
 * @brief A pass of one stage returns its start or the end of that stage,
 * whichever fits the whole scan best, so its result never fits worse than its
 * start. Every range difference counts up to the lesser of the limits at the
 * two poses, which is the limit that the pass compares them by. Each start
 * here is the true pose of a noisy scan with a few ranges far too long, and
 * there is no last stage.
 */
TEST(Solve, FitsNoWorseThanItsStart)
{
  Parameters parameters;
  parameters.schedule = {parameters.schedule.back()};
  parameters.last_stage_steps = 0;
  const Pose truth{2.6, 1.9, 0.4};
  const double range_noise_m = 0.03;
  const std::size_t draws = 100;
  std::mt19937_64 engine(1);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  JointEstimator estimator(parameters, ray_count);

  for (std::size_t i = 0; i < draws; ++i)
  {
    std::vector<double> scan = disturbedScan(truth);
    std::ranges::for_each(scan, [&](double& range) { range += noise(engine); });
    const Estimate estimate = estimator.solve(scan, {irregularRoom()}, truth,
      truth);
    const double limit_m = std::min(
      limitOf(scan, estimate.scan, parameters),
      limitOf(scan, cleanScan(truth), parameters));

    EXPECT_LE(limitedCost(scan, estimate.scan, limit_m),
      limitedCost(scan, cleanScan(truth), limit_m)) << "draw " << i;
  }
}

/**
 * @brief A pass chooses its pose by the first limit, and the limit settles only
 * after that. The start is the true pose, but 35 % of the ranges are too short.
 * The end of the one stage then fits better than the start by the first limit,
 * and worse by the limit that settles at the start. The test computes the first
 * limit as FitsNoWorseThanItsStart does, and takes the other one from the noise
 * of the right rays.
 */
TEST(Solve, ChoosesPoseBeforeLimitSettles)
{
  Parameters parameters;
  parameters.schedule = {parameters.schedule.back()};
  parameters.last_stage_steps = 0;
  const Pose truth{2.6, 1.9, 0.4};
  const double range_noise_m = 0.03;
  const double shortening_m = 0.2;
  const std::size_t short_ray_count = 35 * ray_count / 100;
  const double limit_at_start_m = parameters.limit_deviations * range_noise_m;
  const std::size_t draws = 100;
  std::mt19937_64 engine(1);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  JointEstimator estimator(parameters, ray_count);

  for (std::size_t i = 0; i < draws; ++i)
  {
    std::vector<double> scan = cleanScan(truth);
    for (std::size_t ray = 0; ray < short_ray_count; ++ray)
    {
      scan[first_wrong_ray + ray] -= shortening_m;
    }
    addNoise(scan, noise, engine);
    const Estimate estimate = estimator.solve(scan, {irregularRoom()}, truth,
      truth);
    const double first_limit_m = std::min(
      limitOf(scan, estimate.scan, parameters),
      limitOf(scan, cleanScan(truth), parameters));

    EXPECT_LT(limitedCost(scan, estimate.scan, first_limit_m),
      limitedCost(scan, cleanScan(truth), first_limit_m)) << "draw " << i;
    EXPECT_GT(limitedCost(scan, estimate.scan, limit_at_start_m),
      limitedCost(scan, cleanScan(truth), limit_at_start_m)) << "draw " << i;
  }
}

/**
 * @brief The last stage takes a step that is too short for the stages. From
 * half the step at which a stage ends beside the true pose, solve ends at less
 * than a tenth of that distance. A few ranges far too long do not change
 * that, because a ray beyond the limit does not pull in the last stage.
 */
TEST(Solve, LastStageTakesStepTooShortForStages)
{
  const Parameters parameters;
  const Pose truth{2.6, 1.9, 0.4};
  const double largest_share = 0.1;
  const Pose start{truth.x + 0.5 * parameters.step_epsilon_xy_m, truth.y,
    truth.heading};
  JointEstimator estimator(parameters, ray_count);

  for (const std::vector<double>& scan :
    {cleanScan(truth), disturbedScan(truth)})
  {
    EXPECT_LT(positionDifference(
      estimator.solve(scan, {irregularRoom()}, start, start).pose, truth),
      largest_share * positionDifference(start, truth));
  }
}

/**
 * @brief The last stage takes no step when it may take none, may solve none,
 * or ends at a step of any length. Solve then stays at a start that is too
 * near the true pose for the stages to move.
 */
TEST(Solve, LastStageNeedsStepsTriesAndFiniteTolerance)
{
  const Pose truth{2.6, 1.9, 0.4};
  Parameters without_steps;
  without_steps.last_stage_steps = 0;
  Parameters without_tries;
  without_tries.last_stage_tries = 0;
  Parameters ending_at_any_step;
  ending_at_any_step.last_stage_tolerance =
    std::numeric_limits<double>::infinity();
  const Pose start{truth.x + 0.5 * without_steps.step_epsilon_xy_m, truth.y,
    truth.heading};

  for (const Parameters& parameters :
    {without_steps, without_tries, ending_at_any_step})
  {
    const Pose pose = JointEstimator(parameters, ray_count).solve(
      cleanScan(truth), {irregularRoom()}, start, start).pose;

    EXPECT_EQ(positionDifference(pose, start), 0.0);
  }
}

/** @brief The covariance of a result agrees with the errors that the noise of
 * the ranges causes. The errors are those of many noisy scans of one pose. */
TEST(Solve, GivesCovarianceThatAgreesWithErrors)
{
  const Pose truth{2.6, 1.9, 0.4};
  const double range_noise_m = 0.03;
  std::mt19937_64 engine(3);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  JointEstimator estimator(Parameters{}, ray_count);

  const Eigen::Array3d ratios = errorOverPrediction(truth, 500, [&]
  {
    std::vector<double> scan = cleanScan(truth);
    addNoise(scan, noise, engine);
    return estimator.solve(scan, {irregularRoom()}, truth, truth);
  });

  expectWithin(ratios, 0.85, 1.15);
}

/** @brief The covariance agrees with the errors when two rays share a
 * direction that no other ray fixes. The fit takes most of their noise into the
 * pose, so their range differences are smaller than their noise. */
TEST(Solve, GivesCovarianceThatAgreesWithErrorsOfFewRays)
{
  const Pose truth{2.6, 1.9, 0.4};
  const double range_noise_m = 0.01;
  Parameters parameters;
  parameters.limit_deviations = no_limit_deviations;
  std::mt19937_64 engine(3);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  JointEstimator estimator(parameters, ray_count);

  const Eigen::Array3d ratios = errorOverPrediction(truth, 2000, [&]
  {
    std::vector<double> scan = scanOfOneWallAnd(truth, {150, 250});
    addNoise(scan, noise, engine);
    return estimator.solve(scan, {irregularRoom()}, truth, truth);
  });

  expectWithin(ratios, 0.85, 1.15);
}

/** @brief A result has no covariance when one ray alone fixes a direction,
 * because its range difference is then 0 whatever its noise. */
TEST(Solve, HasNoCovarianceWhenOneRayFixesDirection)
{
  const Pose truth{2.6, 1.9, 0.4};
  const double range_noise_m = 0.01;
  std::mt19937_64 engine(3);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  std::vector<double> scan = scanOfOneWallAnd(truth, {150});
  addNoise(scan, noise, engine);
  JointEstimator estimator(Parameters{}, ray_count);

  EXPECT_FALSE(estimator.solve(scan, {irregularRoom()}, truth, truth)
    .covariance.has_value());
}

/** @brief Returns a room with a wall of 8 m, a wall of 6 m and a slanted wall
 * of 10 m, whose middle lies a distance further out than a straight wall. All
 * lengths are multiplied by a scale. */
Polygon roomWithBentWall(double bend_m, double scale)
{
  return {{0.0, 0.0}, {8.0 * scale, 0.0},
    {(4.0 + 0.6 * bend_m) * scale, (3.0 + 0.8 * bend_m) * scale},
    {0.0, 6.0 * scale}};
}

/** @brief Returns the pose before the middle of the slanted wall, at 0.5 m
 * times the scale of the room. A sensor with `slanted_wall_view_rad` sees no
 * other wall from it. */
Pose beforeSlantedWall(double scale)
{
  return {3.7 * scale, 2.6 * scale, 0.45};
}

constexpr double slanted_wall_view_rad = pi / 2.0;

/** @brief A result has no covariance when all rays meet one straight wall, at a
 * slant to the axes or along one, because they do not fix the position along
 * it. */
TEST(Solve, HasNoCovarianceFromOneStraightWall)
{
  const double range_noise_m = 0.01;
  const std::size_t scan_count = 100;
  const std::vector<std::pair<Polygon, Pose>> places{
    {roomWithBentWall(0.0, 1.0), beforeSlantedWall(1.0)},
    {rectangle(8.0, 3.0), {4.0, 2.5, 1.17}}};
  std::mt19937_64 engine(3);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  JointEstimator estimator(Parameters{}, ray_count);

  for (const auto& [room, truth] : places)
  {
    for (std::size_t i = 0; i < scan_count; ++i)
    {
      std::vector<double> scan =
        scanWithFieldOfView(truth, room, ray_count, slanted_wall_view_rad);
      addNoise(scan, noise, engine);

      EXPECT_FALSE(estimator.solve(scan, {room}, truth, truth)
        .covariance.has_value()) << "scan " << i;
    }
  }
}

/** @brief The covariance agrees with the errors when the rays meet two walls
 * that are nearly in line, which fix the position along them only weakly, in a
 * room of either size. */
TEST(Solve, GivesCovarianceThatAgreesWithErrorsOfWallsNearlyInLine)
{
  const double range_noise_m = 1e-5;
  const double bend_m = 0.005;
  JointEstimator estimator(Parameters{}, ray_count);

  for (const double scale : {1.0, 10.0})
  {
    const Pose truth = beforeSlantedWall(scale);
    const Polygon room = roomWithBentWall(bend_m, scale);
    std::mt19937_64 engine(3);
    std::normal_distribution<double> noise(0.0, range_noise_m);

    const Eigen::Array3d ratios = errorOverPrediction(truth, 500, [&]
    {
      std::vector<double> scan =
        scanWithFieldOfView(truth, room, ray_count, slanted_wall_view_rad);
      addNoise(scan, noise, engine);
      return estimator.solve(scan, {room}, truth, truth);
    });

    expectWithin(ratios, 0.85, 1.15);
  }
}

/** @brief The covariance of a match against another scan agrees with the
 * errors when both scans miss half of their rays. */
TEST(Solve, GivesCovarianceThatAgreesWithErrorsAgainstScanWithGaps)
{
  const Parameters parameters;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose truth{2.7, 1.8, 0.45};
  const double range_noise_m = 0.05;
  const double missing_share = 0.5;
  std::mt19937_64 engine(3);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  std::bernoulli_distribution is_missing(missing_share);
  const auto noisyScan = [&](const Pose& pose)
  {
    std::vector<double> scan = cleanScan(pose);
    std::ranges::replace_if(scan,
      [&](double) { return is_missing(engine); }, 0.0);
    addNoise(scan, noise, engine);
    return scan;
  };
  JointEstimator estimator(parameters, ray_count);

  const Eigen::Array3d ratios = errorOverPrediction(truth, 500, [&]
  {
    const Reference ring =
      scanToReference(noisyScan(earlier), earlier, parameters);
    return estimator.solve(noisyScan(truth), ring, truth, truth);
  });

  expectWithin(ratios, 0.75, 1.3);
}

/** @brief A result has a covariance from four rays that fix the pose, and none
 * from three rays, which are as many as a pose has unknowns. */
TEST(Solve, HasNoCovarianceFromThreeRays)
{
  const Pose truth{2.6, 1.9, 0.4};
  const std::size_t spacing = ray_count / 4;
  const auto scanOf = [&](std::size_t count)
  {
    std::vector<double> scan(ray_count, 0.0);
    for (std::size_t i = 0; i < count; ++i)
    {
      scan[i * spacing + 10] = cleanScan(truth)[i * spacing + 10] + 0.01 *
        (i % 2 == 0 ? 1.0 : -1.0);
    }
    return scan;
  };
  JointEstimator estimator(Parameters{}, ray_count);

  EXPECT_TRUE(estimator.solve(scanOf(4), {irregularRoom()}, truth, truth)
    .covariance.has_value());
  EXPECT_FALSE(estimator.solve(scanOf(3), {irregularRoom()}, truth, truth)
    .covariance.has_value());
}

/** @brief Returns the covariance of a pose that the rays of a scan within a
 * list fix, from their noise and from the central differences of the cast by
 * the pose. It is that of a least-squares fit of the pose to these rays. */
Eigen::Matrix3d covarianceOfFit(const Pose& pose,
  const std::vector<std::size_t>& rays, double range_noise_m)
{
  const double step = 1e-5;
  const std::vector<std::vector<double>> after{
    cleanScan({pose.x + step, pose.y, pose.heading}),
    cleanScan({pose.x, pose.y + step, pose.heading}),
    cleanScan({pose.x, pose.y, pose.heading + step})};
  const std::vector<std::vector<double>> before{
    cleanScan({pose.x - step, pose.y, pose.heading}),
    cleanScan({pose.x, pose.y - step, pose.heading}),
    cleanScan({pose.x, pose.y, pose.heading - step})};
  Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
  for (const std::size_t ray : rays)
  {
    Eigen::Vector3d change;
    for (std::size_t i = 0; i < after.size(); ++i)
    {
      change[static_cast<Eigen::Index>(i)] =
        (after[i][ray] - before[i][ray]) / (2.0 * step);
    }
    information += change * change.transpose();
  }
  return range_noise_m * range_noise_m * information.inverse();
}

/** @brief The share of the rays that end at something before the walls, and
 * the share that end at a wall which moved back. */
struct WrongShares
{
  double hidden;
  double moved;
};

class SolveWithUnexplainedRays : public ::testing::TestWithParam<WrongShares>
{
};

/**
 * @brief The pose stays within four deviations of the noise when the reference
 * does not explain a block of the rays, here up to 45 % of them. The deviation
 * is that of a least-squares fit to the other rays alone.
 *
 * @details The wrong rays widen the limit that the median of all range
 * differences gives. At 45 % the median is the quantile 0.5 / 0.55 of the sizes
 * of the right ones, which is 1.69 deviations of the noise in place of 0.67.
 * The limit is then 10 deviations in place of 4, and the wall that moved lies
 * right there. It pulls the pose unless the last stage takes its limit from the
 * rays within the limit. Half of all rays is where every such rule breaks down.
 */
TEST_P(SolveWithUnexplainedRays, StaysWithinNoiseOfOtherRays)
{
  const Pose truth{2.6, 1.9, 0.4};
  const double range_noise_m = 0.01;
  const double hidden_by_m = 1.0;
  const double median_at_most_wrong = 1.69;
  const Parameters parameters;
  const double moved_by_m = parameters.limit_deviations * median_to_deviation *
    median_at_most_wrong * range_noise_m;
  const double deviations = 4.0;
  const std::size_t draws = 100;
  const std::size_t first_wrong = 60;
  const auto raysOf = [](double share)
  {
    return static_cast<std::size_t>(share * static_cast<double>(ray_count));
  };
  const std::size_t first_moved = first_wrong + raysOf(GetParam().hidden);
  const std::size_t first_right = first_moved + raysOf(GetParam().moved);
  std::vector<double> disturbed = cleanScan(truth);
  std::vector<std::size_t> right_rays;
  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const bool is_right = ray < first_wrong || ray >= first_right;
    if (is_right)
    {
      right_rays.push_back(ray);
      continue;
    }
    disturbed[ray] += ray < first_moved ? -hidden_by_m : moved_by_m;
  }
  const Eigen::Matrix3d covariance =
    covarianceOfFit(truth, right_rays, range_noise_m);
  const double limit_m =
    deviations * std::sqrt(covariance(0, 0) + covariance(1, 1));
  const double limit_rad = deviations * std::sqrt(covariance(2, 2));
  std::mt19937_64 engine(5);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  JointEstimator estimator(parameters, ray_count);

  for (std::size_t i = 0; i < draws; ++i)
  {
    SCOPED_TRACE(i);
    std::vector<double> scan = disturbed;
    addNoise(scan, noise, engine);
    expectPose(estimator.solve(scan, {irregularRoom()}, truth, truth).pose,
      truth, limit_m, limit_rad);
  }
}

INSTANTIATE_TEST_SUITE_P(Shares, SolveWithUnexplainedRays, ::testing::Values(
  WrongShares{0.0, 0.0}, WrongShares{0.2, 0.0}, WrongShares{0.4, 0.0},
  WrongShares{0.4, 0.05}));

/** @brief A match takes no restart when its first result passes the test. */
TEST(Match, TakesNoRestartWhenFirstResultPasses)
{
  const Parameters parameters;
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.7, 1.8, 0.2};
  ListedRestarts restarts({});

  const Estimate estimate = JointEstimator(parameters, ray_count).match(
    cleanScan(truth), {irregularRoom()}, initial, no_noise_m,
    restarts.source()).value();

  EXPECT_EQ(estimate.restarts, 0u);
  EXPECT_EQ(restarts.taken(), 0u);
  EXPECT_LE(positionDifference(estimate.pose, truth),
    parameters.step_epsilon_xy_m);
}

/** @brief A missing ray takes no part in the acceptance test, by the mean or
 * by the median, when more than half of the rays are missing. */
TEST(Match, LeavesMissingRaysOutOfAcceptanceTest)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.65, 1.85, 0.3};
  const std::size_t missing = ray_count / 2 + 1;

  for (const Spread spread : {Spread::mean, Spread::median})
  {
    Parameters parameters;
    parameters.acceptance_spread = spread;
    const Estimate estimate = JointEstimator(parameters, ray_count).match(
      scanWithRun(truth, 0, missing, 0.0), {irregularRoom()}, initial,
      no_noise_m, [&] { return initial; }).value();

    EXPECT_EQ(estimate.restarts, 0u);
    EXPECT_LE(positionDifference(estimate.pose, truth),
      parameters.step_epsilon_xy_m);
  }
}

/**
 * @brief A match whose single step per start, with no last stage, leaves every
 * start that is not the true pose with an error above the limit of the
 * acceptance test.
 */
class MatchOfOneStep : public ::testing::Test
{
  protected:

  const Parameters parameters_{oneStepParameters()};
  const Pose truth_{2.6, 1.9, 0.4};
  const Pose initial_{2.75, 1.75, 1.0};
  const Pose far_{2.45, 1.75, 1.1};
  const Pose farther_{2.45, 2.05, -0.3};
  const Pose near_{2.65, 1.85, 0.6};
};

/**
 * @brief When the start fails the test, the match takes the poses of the
 * source in order until one passes, which here is the third, the true pose.
 */
TEST_F(MatchOfOneStep, TakesPosesFromSourceInOrder)
{
  const std::vector<Pose> poses{far_, farther_, truth_, near_};
  const std::size_t taken_up_to_truth = 3;
  ListedRestarts restarts(poses);

  const Estimate estimate = JointEstimator(parameters_, ray_count).match(
    cleanScan(truth_), {irregularRoom()}, initial_, no_noise_m,
    restarts.source()).value();

  EXPECT_EQ(estimate.restarts, taken_up_to_truth);
  EXPECT_EQ(restarts.taken(), taken_up_to_truth);
  expectPoseOfStages(estimate.pose, truth_);
}

/**
 * @brief Without the noise of a range difference a match has no acceptance
 * test. It returns the result of its start and takes no pose from the source,
 * where the same match with the noise takes one.
 */
TEST_F(MatchOfOneStep, TakesNoRestartWithoutNoise)
{
  const std::vector<double> scan = cleanScan(truth_);
  JointEstimator estimator(parameters_, ray_count);
  ListedRestarts with_noise({truth_});
  ListedRestarts without_noise({truth_});

  const Estimate tested = estimator.match(scan, {irregularRoom()}, initial_,
    no_noise_m, with_noise.source()).value();
  const Estimate untested = estimator.match(scan, {irregularRoom()}, initial_,
    std::nullopt, without_noise.source()).value();

  EXPECT_EQ(with_noise.taken(), 1u);
  EXPECT_EQ(tested.restarts, 1u);
  EXPECT_EQ(without_noise.taken(), 0u);
  EXPECT_EQ(untested.restarts, 0u);
  EXPECT_GT(positionDifference(untested.pose, truth_),
    parameters_.step_epsilon_xy_m);
}

/**
 * @brief When no start passes, the match stops after the most restarts and
 * returns the result with the least mean difference, which the test finds by
 * solving from each start on its own.
 */
TEST_F(MatchOfOneStep, ReturnsResultWithLeastSpread)
{
  const std::vector<Pose> poses{far_, near_, farther_};
  Parameters parameters = parameters_;
  parameters.max_restarts = poses.size();
  const std::vector<double> scan = cleanScan(truth_);
  JointEstimator estimator(parameters, ray_count);

  std::vector<Pose> starts{initial_};
  starts.insert(starts.end(), poses.begin(), poses.end());
  std::vector<Pose> results;
  std::vector<double> spreads;
  for (const Pose& start : starts)
  {
    results.push_back(
      estimator.solve(scan, {irregularRoom()}, start, initial_).pose);
    spreads.push_back(meanDifference(scan, cleanScan(results.back())));
  }
  const auto least = std::min_element(spreads.begin(), spreads.end());
  ASSERT_GT(*least, parameters.acceptance_offset_m);
  ASSERT_NE(least, spreads.begin());
  ASSERT_NE(least, std::prev(spreads.end()));
  const Pose& best = results[std::distance(spreads.begin(), least)];

  ListedRestarts restarts(poses);
  const Estimate estimate = estimator.match(scan, {irregularRoom()}, initial_,
    no_noise_m, restarts.source()).value();

  EXPECT_EQ(estimate.restarts, parameters.max_restarts);
  EXPECT_EQ(restarts.taken(), parameters.max_restarts);
  expectPose(estimate.pose, best, rounding, rounding);
}

/**
 * @brief On a scan with a few very wrong ranges the median passes the
 * acceptance test and the mean does not, because the wrong ranges alone raise
 * the mean above the limit.
 */
TEST(Match, MeanAndMedianDifferOnWrongRanges)
{
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.7, 1.8, 0.2};
  const double range_difference_m = 0.001;
  Parameters with_mean;
  with_mean.acceptance_spread = Spread::mean;
  Parameters with_median;
  with_median.acceptance_spread = Spread::median;
  const double mean_of_wrong_ranges_m = excess_m *
    static_cast<double>(wrong_ray_count) / static_cast<double>(ray_count);
  ASSERT_GT(mean_of_wrong_ranges_m, with_mean.acceptance_deviations *
    range_difference_m + with_mean.acceptance_offset_m);

  const auto restartsWith = [&](const Parameters& parameters)
  {
    return JointEstimator(parameters, ray_count).match(disturbedScan(truth),
      {irregularRoom()}, initial, range_difference_m,
      [&] { return initial; }).value().restarts;
  };

  EXPECT_EQ(restartsWith(with_mean), with_mean.max_restarts);
  EXPECT_EQ(restartsWith(with_median), 0u);
}

/** @brief A match has no result when no ray of the scan has a range, whatever
 * says that they are missing, whichever spread the test takes, and with the
 * noise or without it. */
TEST(Match, HasNoResultWhenScanHasNoRange)
{
  const Pose initial{2.7, 1.8, 0.2};
  for (const double missing : {0.0, -1.0,
    std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    for (const Spread spread : {Spread::mean, Spread::median})
    {
      for (const std::optional<double> noise_m :
        {std::optional<double>(), std::optional<double>(0.03)})
      {
        Parameters parameters;
        parameters.acceptance_spread = spread;
        EXPECT_FALSE(JointEstimator(parameters, ray_count).match(
          std::vector<double>(ray_count, missing), {irregularRoom()}, initial,
          noise_m, [&] { return initial; }).has_value());
      }
    }
  }
}

/**
 * @brief The bounds of a restart lie around the initial estimate. Here the true
 * pose lies outside them, but within the same bounds around the pose of the
 * restart.
 */
TEST(Match, KeepsRestartWithinBoundsAroundInitialEstimate)
{
  const Parameters parameters;
  const Pose initial{2.6, 1.9, 0.4};
  const Pose truth{initial.x + 1.5 * parameters.bound_xy_m, initial.y,
    initial.heading};
  const Pose restart{initial.x + 0.9 * parameters.bound_xy_m, initial.y,
    initial.heading};

  const Estimate estimate = JointEstimator(parameters, ray_count).match(
    cleanScan(truth), {irregularRoom()}, initial, no_noise_m,
    [&] { return restart; }).value();

  EXPECT_GT(estimate.restarts, 0u);
  EXPECT_LE(std::abs(estimate.pose.x - initial.x),
    parameters.bound_xy_m + rounding);
}

/**
 * @brief A match against three noisy scans of a place has a smaller error than
 * one against the first of them. In theory the error falls to the share
 * sqrt((1 + 1/3) / 2) = 0.82. The test allows 0.9 for the RMS of 200 draws.
 */
TEST(Match, SeveralEarlierScansLowerErrorFromNoise)
{
  const Parameters parameters;
  const double range_noise_m = 0.03;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose truth{2.7, 1.8, 0.45};
  const std::size_t draws = 200;
  const double largest_share = 0.9;
  std::mt19937_64 engine(7);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  const auto noisyScan = [&](const Pose& pose)
  {
    std::vector<double> scan = cleanScan(pose);
    std::ranges::for_each(scan, [&](double& range) { range += noise(engine); });
    return scan;
  };
  JointEstimator estimator(parameters, ray_count);

  double sum_one = 0.0;
  double sum_three = 0.0;
  for (std::size_t i = 0; i < draws; ++i)
  {
    std::vector<Reference> rings;
    for (std::size_t j = 0; j < 3; ++j)
    {
      rings.push_back(
        scanToReference(noisyScan(earlier), earlier, parameters));
    }
    const std::vector<double> scan = noisyScan(truth);
    const auto squaredError = [&](const std::optional<Estimate>& estimate)
    {
      return std::pow(positionDifference(estimate.value().pose, truth), 2);
    };
    sum_one += squaredError(estimator.match(scan, rings.front(), earlier,
      std::nullopt, {}));
    sum_three += squaredError(
      estimator.match(scan, rings, earlier, std::nullopt, {}));
  }

  EXPECT_LT(std::sqrt(sum_three), largest_share * std::sqrt(sum_one));
}

/** @brief The mean of a number of errors and the standard error of that mean,
 * which comes from the scatter of the errors. */
struct MeanError
{
  double mean;
  double standard_error;
};

/** @brief Returns the mean of errors and its standard error. */
MeanError meanErrorOf(const std::vector<double>& errors)
{
  const double count = static_cast<double>(errors.size());
  const double mean = std::reduce(errors.begin(), errors.end()) / count;
  const double squares = std::transform_reduce(errors.begin(), errors.end(),
    0.0, std::plus<>(),
    [mean](double error) { return (error - mean) * (error - mean); });
  return {mean, std::sqrt(squares / (count - 1.0) / count)};
}

/**
 * @brief An edge between two walls of an earlier scan does not pull the
 * estimate. The truth lies where it sees past the end of the partition, which
 * the earlier scan did not. The noise scatters the results but has the mean 0.
 * So the mean error at a right angle to the partition is 0 to within three
 * standard errors, and it is not when the jumps of the ring are taken away.
 */
TEST(Match, IsNotPulledByEdgeBetweenTwoWalls)
{
  const Parameters parameters;
  const double range_noise_m = 0.03;
  const Pose earlier{1.0, 1.2, 0.3};
  const Pose truth{1.0, 1.01, 0.3};
  const std::size_t draws = 1000;
  const double deviations = 3.0;
  std::mt19937_64 engine(7);
  std::normal_distribution<double> noise(0.0, range_noise_m);
  const auto noisyScan = [&](const Pose& pose)
  {
    std::vector<double> scan = scanAt(pose, roomWithPartition(), ray_count);
    addNoise(scan, noise, engine);
    return scan;
  };
  JointEstimator estimator(parameters, ray_count);

  std::vector<double> errors_with_jumps;
  std::vector<double> errors_without;
  for (std::size_t i = 0; i < draws; ++i)
  {
    const Reference ring =
      scanToReference(noisyScan(earlier), earlier, parameters);
    const Reference without_jumps{ring.outline, ring.gaps, ring.ring_starts};
    const std::vector<double> scan = noisyScan(truth);
    const auto errorAgainst = [&](const Reference& reference)
    {
      return estimator.match(scan, reference, earlier, std::nullopt, {})
        .value().pose.x - truth.x;
    };
    errors_with_jumps.push_back(errorAgainst(ring));
    errors_without.push_back(errorAgainst(without_jumps));
  }

  const MeanError with_jumps = meanErrorOf(errors_with_jumps);
  const MeanError without = meanErrorOf(errors_without);
  EXPECT_LE(std::abs(with_jumps.mean), deviations * with_jumps.standard_error);
  EXPECT_GT(std::abs(without.mean), deviations * without.standard_error);
}

/**
 * @brief The setting says what a match makes of the jumps of a ring. With the
 * jumps as walls the pose is that of a match against the ring whose jumps are
 * taken away, and with the jumps unseen it is another one. The poses are those
 * of the test before.
 */
TEST(Match, TakesJumpsOfRingAsSettingSays)
{
  const Pose earlier{1.0, 1.2, 0.3};
  const Pose truth{1.0, 1.01, 0.3};
  Parameters as_walls;
  as_walls.jump_edges = JumpEdges::walls;
  Parameters as_unseen;
  as_unseen.jump_edges = JumpEdges::unseen;
  const Reference ring = scanToReference(
    scanAt(earlier, roomWithPartition(), ray_count), earlier, as_walls);
  const Reference without_jumps{ring.outline, ring.gaps, ring.ring_starts};
  const std::vector<double> scan =
    scanAt(truth, roomWithPartition(), ray_count);
  const auto poseOf = [&](const Parameters& parameters,
    const Reference& reference)
  {
    return JointEstimator(parameters, ray_count).match(scan, reference,
      earlier, std::nullopt, {}).value().pose;
  };

  const Pose expected = poseOf(as_walls, without_jumps);
  const Pose with_walls = poseOf(as_walls, ring);

  ASSERT_FALSE(ring.jumps.empty());
  EXPECT_EQ(with_walls.x, expected.x);
  EXPECT_EQ(with_walls.y, expected.y);
  EXPECT_EQ(with_walls.heading, expected.heading);
  EXPECT_GT(positionDifference(poseOf(as_unseen, ring), expected), 0.0);
}

/**
 * @brief A partition that only the first of two references shows does not move
 * the estimate, because the second one saw the space behind it to be free. The
 * room without a partition gives the scan.
 */
TEST(Match, IgnoresWallThatAnotherReferenceSeesPast)
{
  const Parameters parameters;
  const Pose truth{1.0, 1.2, 0.3};
  const Pose initial{1.1, 1.1, 0.2};
  const std::vector<Reference> references{
    {roomWithPartition()}, {rectangle(4.0, 3.0)}};
  const std::vector<double> scan =
    scanAt(truth, rectangle(4.0, 3.0), ray_count);

  const Estimate estimate = JointEstimator(parameters, ray_count).match(scan,
    references, initial, std::nullopt, {}).value();

  EXPECT_LE(positionDifference(estimate.pose, truth),
    parameters.step_epsilon_xy_m);
}

/** @brief An estimator refuses a ray count below two samples per period of
 * the highest harmonic of its schedule, and takes that count itself. */
TEST(JointEstimator, RefusesTooFewRaysForSchedule)
{
  const Parameters parameters;
  const std::size_t samples_per_period = 2;
  const std::size_t least_ray_count =
    samples_per_period * (std::ranges::max(parameters.schedule) + 1);

  EXPECT_THROW(JointEstimator(parameters, least_ray_count - 1),
    std::invalid_argument);
  EXPECT_NO_THROW(JointEstimator(parameters, least_ray_count));
}

/** @brief A match and a pass over the schedule refuse a scan with one ray
 * more than the estimator was made for. */
TEST(Match, RefusesScanOfAnotherLength)
{
  const Pose pose{2.6, 1.9, 0.4};
  const std::vector<double> scan = scanAt(pose, irregularRoom(), ray_count + 1);
  JointEstimator estimator(Parameters{}, ray_count);

  EXPECT_THROW(
    estimator.match(scan, {irregularRoom()}, pose, std::nullopt, {}),
    std::invalid_argument);
  EXPECT_THROW(estimator.solve(scan, {irregularRoom()}, pose, pose),
    std::invalid_argument);
}

/** @brief A match has no result when the initial estimate lies outside the
 * outline, with the noise or without it, and takes no pose from the source. */
TEST(Match, HasNoResultFromOutsideOutline)
{
  const Pose initial{-1.0, -1.0, 0.2};
  JointEstimator estimator(Parameters{}, ray_count);

  for (const std::optional<double> noise_m :
    {std::optional<double>(), std::optional<double>(no_noise_m)})
  {
    EXPECT_FALSE(estimator.match(cleanScan({2.6, 1.9, 0.4}),
      {irregularRoom()}, initial, noise_m, {}).has_value());
  }
}

/** @brief A match against an earlier scan has no result when that scan has no
 * range. */
TEST(Match, HasNoResultAgainstScanWithoutRange)
{
  const Parameters parameters;
  const Pose earlier{2.6, 1.9, 0.4};

  EXPECT_FALSE(JointEstimator(parameters, ray_count).match(
    cleanScan(earlier), scanToReference(std::vector<double>(ray_count, 0.0),
      earlier, parameters), earlier, std::nullopt, {}).has_value());
}

/** @brief A match has no result when every ray stops at a gap from every
 * start. */
TEST(Match, HasNoResultWhenNoRayMeetsWall)
{
  const Pose initial{2.7, 1.8, 0.2};
  const double range_difference_m = 0.03;
  for (const Spread spread : {Spread::mean, Spread::median})
  {
    Parameters parameters;
    parameters.acceptance_spread = spread;
    EXPECT_FALSE(JointEstimator(parameters, ray_count).match(
      cleanScan({2.6, 1.9, 0.4}), {irregularRoom(), {0, 1, 2, 3, 4}}, initial,
      range_difference_m, [&] { return initial; }).has_value());
  }
}

/**
 * @brief When no ray counts from the first start at any heading, a match
 * returns the result of a restart. A partition hides the only known wall from
 * the first start, and the restart is the true pose, which sees that wall past
 * the partition.
 */
TEST(Match, TakesRestartWhenNoRayCountsFromFirstStart)
{
  const Pose truth{1.0, 0.8, 0.4};
  const Pose behind_partition{1.0, 2.5, 0.4};
  const Reference reference{roomWithPartition(), {0, 1, 3, 4, 5, 6, 7}};
  std::vector<double> scan(ray_count);
  std::vector<double> known(ray_count);
  castScan(truth, reference, scan, known);
  std::ranges::transform(scan, known, scan.begin(), std::multiplies<>());
  std::vector<double> hidden_ranges(ray_count);
  std::vector<double> hidden_known(ray_count);
  castScan(behind_partition, reference, hidden_ranges, hidden_known);
  ASSERT_EQ(std::ranges::count(hidden_known, 0.0), ray_count);

  Parameters parameters;
  parameters.bound_xy_m = 2.0;
  parameters.acceptance_spread = Spread::median;
  const Estimate estimate = JointEstimator(parameters, ray_count).match(
    scan, reference, behind_partition, no_noise_m,
    [&] { return truth; }).value();

  EXPECT_EQ(estimate.restarts, 1u);
  EXPECT_LE(positionDifference(estimate.pose, truth), rounding);
}

/** @brief A match against the rings of two earlier scans of half a turn has no
 * result from a start that lies outside the first ring. */
TEST(Match, HasNoResultOutsideFirstOfSeveralRings)
{
  const double step_back_m = 0.1;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose start = movedBack(earlier, step_back_m);
  const Pose turned{earlier.x, earlier.y, earlier.heading + pi};
  const std::vector<Reference> rings{
    narrowRing(earlier, irregularRoom(), pi),
    narrowRing(turned, irregularRoom(), pi)};
  ASSERT_FALSE(isInside(start, rings.front()));

  EXPECT_FALSE(JointEstimator(Parameters{}, ray_count).match(
    scanWithFieldOfView(start, irregularRoom(), ray_count, pi), rings, start,
    std::nullopt, {}).has_value());
}

/** @brief A match against the rings of two earlier scans with a blind sector
 * has a result when it starts at the place of the first one, at every
 * heading. */
TEST(Match, HasResultFromPlaceOfFirstOfSeveralRings)
{
  const std::size_t heading_count = 72;
  for (const double field_of_view_rad : {11.0 * pi / 6.0, 1.5 * pi})
  {
    for (std::size_t i = 0; i < heading_count; ++i)
    {
      const Pose earlier{2.6, 1.9, rayBearing(i, heading_count, 0.0)};
      SCOPED_TRACE(field_of_view_rad);
      SCOPED_TRACE(earlier.heading);
      const Reference ring =
        narrowRing(earlier, irregularRoom(), field_of_view_rad);
      const std::vector<Reference> rings{ring, ring};

      EXPECT_TRUE(JointEstimator(Parameters{}, ray_count).match(
        scanWithFieldOfView(earlier, irregularRoom(), ray_count,
          field_of_view_rad), rings, earlier, std::nullopt, {}).has_value());
    }
  }
}

/** @brief Returns the distance from a sensor to the line through two points,
 * along a bearing. */
double distanceToLine(const Pose& sensor, double bearing, const Point& a,
  const Point& b)
{
  const double edge_x = b.x - a.x;
  const double edge_y = b.y - a.y;
  return ((a.x - sensor.x) * edge_y - (a.y - sensor.y) * edge_x) /
    (std::cos(bearing) * edge_y - std::sin(bearing) * edge_x);
}

/** @brief A match against two rings has a result from every place between the
 * sensor of the first ring and the straight line across its blind sector, which
 * is narrower than half a turn. */
TEST(Match, HasResultFromBlindSectorOfFirstOfSeveralRings)
{
  const std::size_t heading_count = 72;
  JointEstimator estimator(Parameters{}, ray_count);
  for (const double field_of_view_rad :
    {11.0 * pi / 6.0, 1.5 * pi, 10.0 * pi / 9.0})
  {
    for (std::size_t i = 0; i < heading_count; ++i)
    {
      const Pose sensor{2.6, 1.9, rayBearing(i, heading_count, 0.0)};
      const std::vector<double> earlier = scanWithFieldOfView(sensor,
        irregularRoom(), ray_count, field_of_view_rad);
      const Reference ring = scanToReference(earlier, sensor, Parameters{});
      const std::vector<Reference> rings{ring, ring};
      const Polygon ends = scanToPolygon(earlier, sensor);
      for (const double side : {-1.0 / 3.0, 0.0, 1.0 / 3.0})
      {
        const double bearing =
          sensor.heading + pi + side * (pi - field_of_view_rad / 2.0);
        const double way_m =
          distanceToLine(sensor, bearing, ends.front(), ends.back());
        for (const double share : {0.25, 0.5, 0.75})
        {
          const Pose start{sensor.x + share * way_m * std::cos(bearing),
            sensor.y + share * way_m * std::sin(bearing), sensor.heading};

          const std::optional<Estimate> estimate = estimator.match(
            scanWithFieldOfView(start, irregularRoom(), ray_count,
              field_of_view_rad), rings, start, std::nullopt, {});

          ASSERT_TRUE(estimate) << field_of_view_rad << " " << sensor.heading;
          EXPECT_LE(positionDifference(estimate->pose, start), 0.01);
        }
      }
    }
  }
}

/** @brief A match against two rings that starts at the place of the first
 * sensor follows a step back into its blind sector. */
TEST(Match, StepsBackIntoBlindSectorOfFirstOfSeveralRings)
{
  const double step_back_m = 0.15;
  const double field_of_view_rad = 1.5 * pi;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose truth = movedBack(earlier, step_back_m);
  const Reference ring =
    narrowRing(earlier, irregularRoom(), field_of_view_rad);
  const std::vector<Reference> rings{ring, ring};
  ASSERT_FALSE(isInside(truth, ring));

  const std::optional<Estimate> estimate =
    JointEstimator(Parameters{}, ray_count).match(
      scanWithFieldOfView(truth, irregularRoom(), ray_count,
        field_of_view_rad), rings, earlier, std::nullopt, {});

  ASSERT_TRUE(estimate);
  expectPoseOfStages(estimate->pose, truth);
}

/** @brief The triangle between a sensor of 120 degrees and the line through its
 * two end-points lies inside its ring. Against two rings a start there has no
 * result, and against that ring alone it has one. */
TEST(Match, HasNoResultBeforeStraightLineOfFirstOfSeveralNarrowRings)
{
  const double step_m = 0.1;
  const double field_of_view_rad = 2.0 * pi / 3.0;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose start = movedBack(earlier, -step_m);
  const Reference ring =
    narrowRing(earlier, irregularRoom(), field_of_view_rad);
  const std::vector<Reference> rings{ring, ring};
  const std::vector<double> scan = scanWithFieldOfView(start,
    irregularRoom(), ray_count, field_of_view_rad);
  ASSERT_TRUE(isInside(start, ring));
  JointEstimator estimator(Parameters{}, ray_count);

  EXPECT_TRUE(estimator.match(scan, ring, start, std::nullopt, {}));
  EXPECT_FALSE(estimator.match(scan, rings, start, std::nullopt, {}));
}

/** @brief A match against several rings takes no restart that lies outside the
 * first ring, and takes the next pose of the source in its place. */
TEST(Match, SkipsRestartOutsideFirstOfSeveralRings)
{
  const double step_m = 0.1;
  Parameters parameters;
  parameters.max_restarts = 1;
  const Pose earlier{2.6, 1.9, 0.4};
  const Pose inside = movedBack(earlier, -step_m);
  const Pose outside = movedBack(earlier, step_m);
  const Reference ring = narrowRing(earlier, irregularRoom(), pi);
  const std::vector<Reference> rings{ring, ring};
  ASSERT_TRUE(isInside(inside, ring));
  ASSERT_FALSE(isInside(outside, ring));
  ListedRestarts restarts({outside, inside});

  const std::optional<Estimate> estimate =
    JointEstimator(parameters, ray_count).match(disturbedScan(inside), rings,
      inside, no_noise_m, restarts.source());

  ASSERT_TRUE(estimate.has_value());
  EXPECT_EQ(estimate->restarts, 1u);
  EXPECT_EQ(restarts.taken(), 2u);
}

/** @brief Returns the poses that a source draws from one engine seed. */
std::vector<Pose> drawnPoses(const Pose& initial, const Reference& room,
  const Parameters& parameters, std::mt19937_64::result_type seed)
{
  const std::size_t pose_count = 1000;
  std::mt19937_64 engine(seed);
  const RestartSource source =
    uniformRestarts(initial, room, parameters, engine);
  std::vector<Pose> poses(pose_count);
  std::generate(poses.begin(), poses.end(), source);
  return poses;
}

/** @brief An initial estimate so near a corner that the bounds pass it. */
constexpr Pose beside_corner{0.1, 0.15, pi - 0.1};

/**
 * @brief Every pose lies within the bounds around the initial estimate and
 * inside the reference, which here cuts off a part of the bounds.
 */
TEST(UniformRestarts, StayWithinBoundsAndReference)
{
  const Parameters parameters;
  const Reference room{irregularRoom()};
  ASSERT_LT(beside_corner.x, parameters.bound_xy_m);
  ASSERT_LT(beside_corner.y, parameters.bound_xy_m);

  for (const Pose& pose : drawnPoses(beside_corner, room, parameters, 1))
  {
    EXPECT_LE(std::abs(pose.x - beside_corner.x),
      parameters.bound_xy_m + rounding);
    EXPECT_LE(std::abs(pose.y - beside_corner.y),
      parameters.bound_xy_m + rounding);
    EXPECT_LE(headingDifference(pose, beside_corner),
      parameters.bound_heading_rad + rounding);
    EXPECT_TRUE(isInside(pose, room));
  }
}

/** @brief Every pose around the sensor of an earlier scan of a whole turn lies
 * inside the ring of that scan, also beside a wall. */
TEST(UniformRestarts, StayInsideRingOfWholeScan)
{
  const Parameters parameters;
  const Reference ring = scanToReference(
    scanAt(beside_corner, irregularRoom(), ray_count), beside_corner,
    parameters);
  ASSERT_TRUE(ring.gaps.empty());

  const std::vector<Pose> poses =
    drawnPoses(beside_corner, ring, parameters, 1);

  EXPECT_TRUE(std::ranges::all_of(poses, [&ring](const Pose& pose)
  {
    return isInside(pose, ring);
  }));
}

/** @brief Returns whether a pose lies within the bounds around another one. */
bool isWithinBounds(const Pose& pose, const Pose& centre,
  const Parameters& parameters)
{
  return std::abs(pose.x - centre.x) <= parameters.bound_xy_m + rounding &&
    std::abs(pose.y - centre.y) <= parameters.bound_xy_m + rounding &&
    headingDifference(pose, centre) <=
      parameters.bound_heading_rad + rounding;
}

/**
 * @brief Around the sensor of an earlier scan of half a turn the poses lie
 * within the bounds, and some lie behind the sensor and some ahead of it.
 */
TEST(UniformRestarts, LieOnBothSidesOfHalfTurnScan)
{
  const Parameters parameters;
  const Pose earlier{2.6, 1.9, 0.4};
  const Reference ring = narrowRing(earlier, irregularRoom(), pi);

  const std::vector<Pose> poses = drawnPoses(earlier, ring, parameters, 1);

  const auto isBehind = [&earlier](const Pose& pose)
  {
    return (pose.x - earlier.x) * std::cos(earlier.heading) +
      (pose.y - earlier.y) * std::sin(earlier.heading) < 0.0;
  };
  EXPECT_TRUE(std::ranges::all_of(poses, [&](const Pose& pose)
  {
    return isWithinBounds(pose, earlier, parameters);
  }));
  EXPECT_TRUE(std::ranges::any_of(poses, isBehind));
  EXPECT_FALSE(std::ranges::all_of(poses, isBehind));
}

/**
 * @brief Around the sensor of an earlier scan of a quarter of a turn a source
 * gives a pose within the bounds. The call runs in a process of its own, which
 * an alarm ends, so that a call that never returns fails the test.
 */
TEST(UniformRestarts, ReturnPoseAtSensorOfQuarterTurnScan)
{
  const unsigned int deadline_s = 5;
  const Parameters parameters;
  const Pose earlier{2.6, 1.9, 0.4};
  const Reference ring = narrowRing(earlier, irregularRoom(), pi / 2.0);
  std::mt19937_64 engine(1);
  const RestartSource source =
    uniformRestarts(earlier, ring, parameters, engine);

  EXPECT_EXIT(
    {
      alarm(deadline_s);
      std::exit(isWithinBounds(source(), earlier, parameters) ?
        EXIT_SUCCESS : EXIT_FAILURE);
    }, ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

/** @brief Two engines with the same seed give the same poses. */
TEST(UniformRestarts, RepeatForSameSeed)
{
  const Parameters parameters;
  const Reference room{irregularRoom()};

  const std::vector<Pose> first =
    drawnPoses(beside_corner, room, parameters, 1);
  const std::vector<Pose> second =
    drawnPoses(beside_corner, room, parameters, 1);

  for (std::size_t i = 0; i < first.size(); ++i)
  {
    EXPECT_EQ(first[i].x, second[i].x);
    EXPECT_EQ(first[i].y, second[i].y);
    EXPECT_EQ(first[i].heading, second[i].heading);
  }
}

}  // namespace
}  // namespace chord_localisation::test
