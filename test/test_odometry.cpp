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
#include <optional>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"
#include "chord_localisation/odometry.hpp"
#include "chord_localisation/scan_layout.hpp"

namespace chord_localisation::test
{
namespace
{

/** @brief What rounding may add to a length of a few metres. */
constexpr double rounding_m = 1e-9;
/** @brief What rounding may add to an angle of a few turns. */
constexpr double rounding_rad = 1e-12;

/** @brief The time from one scan to the next, in seconds. */
constexpr double scan_period_s = 0.1;

/** @brief One keyframe at a time, a start from the wheels and no limit on the
 * motion. */
constexpr OdometrySettings wheel_settings{
  .keyframe_distance_m = 0.5,
  .keyframe_angle_rad = 0.1,
  .keyframe_count = 1,
  .start_from_wheel_odometry = true,
  .max_speed_m_s = 0.0,
  .max_turn_rate_rad_s = 0.0};

/** @brief Settings that are filled by position keep their meaning, so the five
 * settings of the keyframes and of the start and the two limits come first. */
TEST(OdometrySettings, KeepTheOrderOfTheFirstRelease)
{
  const OdometrySettings settings{0.5, 0.1, 3, false, true, 1.5, 2.5};

  EXPECT_EQ(settings.keyframe_distance_m, 0.5);
  EXPECT_EQ(settings.keyframe_angle_rad, 0.1);
  EXPECT_EQ(settings.keyframe_count, 3U);
  EXPECT_FALSE(settings.start_from_previous_motion);
  EXPECT_TRUE(settings.start_from_wheel_odometry);
  EXPECT_EQ(settings.max_speed_m_s, 1.5);
  EXPECT_EQ(settings.max_turn_rate_rad_s, 2.5);
}

/** @brief Returns a scan whose only range is one more than its number, by which
 * a matcher can tell the scans apart. */
std::vector<double> numberedScan(std::size_t number)
{
  return {1.0 + static_cast<double>(number)};
}

/** @brief Lets every scan become a keyframe. */
bool anyScan(const std::vector<double>&)
{
  return true;
}

/** @brief Runs the odometry over one numbered scan for each pose of the wheel
 * odometry and returns what it gives for the last one. */
std::optional<Pose> lastPose(Odometry& odometry,
  const std::vector<Pose>& wheel_poses)
{
  std::optional<Pose> pose;
  for (std::size_t i = 0; i < wheel_poses.size(); ++i)
  {
    pose = odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(i),
      .ranges = numberedScan(i),
      .wheel_pose = wheel_poses[i]});
  }
  return pose;
}

/**
 * @brief After a scan with no match, the next match starts from the motion of
 * the wheels since the last scan that had one. The matcher returns its start,
 * so the expected pose is that of the wheel odometry.
 */
TEST(Odometry, StartsFromWheelMotionSinceLastAnsweredScan)
{
  const std::vector<Pose> wheel_poses{{0.0, 0.0, 0.0}, {0.1, 0.0, 0.02},
    {0.2, 0.01, 0.04}, {0.3, 0.02, 0.05}};
  const std::vector<double> refused_scan = numberedScan(2);
  Odometry odometry(wheel_settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose& start)
    {
      return scan == refused_scan ? std::nullopt : std::optional<Pose>(start);
    },
    anyScan);

  const std::optional<Pose> pose = lastPose(odometry, wheel_poses);

  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->x, wheel_poses.back().x, rounding_m);
  EXPECT_NEAR(pose->y, wheel_poses.back().y, rounding_m);
  EXPECT_NEAR(pose->heading, wheel_poses.back().heading, rounding_rad);
}

/** @brief Returns the motion settings of `wheel_settings` without the wheels,
 * with a start from the previous motion or without one. */
OdometrySettings settingsWithStart(bool from_previous_motion)
{
  OdometrySettings settings = wheel_settings;
  settings.start_from_wheel_odometry = false;
  settings.start_from_previous_motion = from_previous_motion;
  return settings;
}

/** @brief Runs the odometry over three numbered scans, of which the second one
 * moved, and returns the pose at which the match of the third one starts. */
Pose startAfterMotion(const OdometrySettings& settings, const Pose& motion)
{
  Pose last_start{};
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>&,
      const Pose& start)
    {
      last_start = start;
      return std::optional<Pose>(motion);
    },
    anyScan);
  for (const std::size_t number : {0, 1, 2})
  {
    odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(number),
      .ranges = numberedScan(number),
      .wheel_pose = std::nullopt});
  }
  return last_start;
}

/** @brief Without a start from the previous motion, a match starts at the pose
 * of the keyframe, also when the last pose lies elsewhere. */
TEST(Odometry, StartsAtTheKeyframeWhenNoMotionIsAskedFor)
{
  const Pose start =
    startAfterMotion(settingsWithStart(false), {0.2, 0.1, 0.05});

  EXPECT_NEAR(start.x, 0.0, rounding_m);
  EXPECT_NEAR(start.y, 0.0, rounding_m);
  EXPECT_NEAR(start.heading, 0.0, rounding_rad);
}

/** @brief With a start from the previous motion, a match starts one such motion
 * after the last pose. */
TEST(Odometry, StartsOnePreviousMotionAfterTheLastPoseWhenAsked)
{
  const Pose motion{0.2, 0.0, 0.0};

  const Pose start = startAfterMotion(settingsWithStart(true), motion);

  EXPECT_NEAR(start.x, 2.0 * motion.x, rounding_m);
  EXPECT_NEAR(start.y, 0.0, rounding_m);
  EXPECT_NEAR(start.heading, 0.0, rounding_rad);
}

/** @brief A scan without a wheel pose starts as the setting for the previous
 * motion says, also when the start from the wheels is on. */
TEST(Odometry, StartsAtTheKeyframeWhenTheWheelPoseIsMissing)
{
  const Pose start = startAfterMotion(wheel_settings, {0.2, 0.1, 0.05});

  EXPECT_NEAR(start.x, 0.0, rounding_m);
  EXPECT_NEAR(start.y, 0.0, rounding_m);
  EXPECT_NEAR(start.heading, 0.0, rounding_rad);
}

/** @brief A match that starts outside the keyframe has no result. After such a
 * match the previous motion is forgotten, so the next one starts at the last
 * pose. Without that, no scan after a pause would ever get a pose. */
TEST(Odometry, StartsAtTheLastPoseAfterAMatchWithoutAResult)
{
  const double reach_m = 2.0;
  const Pose motion{0.1, 0.0, 0.0};
  Pose last_start{};
  Odometry odometry(settingsWithStart(true),
    [&](const std::vector<double>&, const std::vector<Keyframe>&,
      const Pose& start)
    {
      last_start = start;
      return start.x > reach_m ? std::nullopt : std::optional<Pose>(motion);
    },
    anyScan);
  const auto processAt = [&odometry](double stamp_s)
  {
    return odometry.process({
      .stamp_s = stamp_s, .ranges = numberedScan(0),
      .wheel_pose = std::nullopt});
  };
  processAt(0.0);
  processAt(scan_period_s);
  const double after_pause_s = 10.0;
  ASSERT_FALSE(processAt(after_pause_s));

  EXPECT_TRUE(processAt(after_pause_s + scan_period_s));
  EXPECT_NEAR(last_start.x, motion.x, rounding_m);
}

/** @brief A stamp that is not later than the last one says nothing about the
 * time between two scans, so there is no prediction and no limit on the motion
 * for that scan. The scans after it are timed from it again. */
TEST(Odometry, AStampThatJumpsBackRestartsTheTime)
{
  const double step_m = 0.1;
  const std::vector<double> stamps_s{500.0, 500.1, 0.0, 0.1, 0.2};
  OdometrySettings settings = settingsWithStart(true);
  settings.max_speed_m_s = 2.0;
  settings.keyframe_distance_m = 0.0;
  std::vector<Pose> starts;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>&,
      const Pose& start)
    {
      starts.push_back(start);
      return std::optional<Pose>({step_m, 0.0, 0.0});
    },
    anyScan);

  std::vector<bool> has_pose;
  for (const double stamp_s : stamps_s)
  {
    has_pose.push_back(odometry.process({
      .stamp_s = stamp_s, .ranges = numberedScan(0),
      .wheel_pose = std::nullopt}).has_value());
  }

  EXPECT_EQ(has_pose, (std::vector<bool>{false, true, true, true, true}));
  ASSERT_EQ(starts.size(), stamps_s.size() - 1);
  EXPECT_NEAR(starts[1].x, 0.0, rounding_m) << "at the stamp that jumps back";
  EXPECT_NEAR(starts[2].x, 0.0, rounding_m) << "one scan later";
  EXPECT_NEAR(starts[3].x, step_m, rounding_m) << "two scans later";
}

/** @brief The wheel odometry jumps back together with the stamps when a drive
 * is played again, so its motion is not used at such a stamp either. */
TEST(Odometry, AStampThatJumpsBackLeavesTheWheelsOut)
{
  Pose last_start{};
  Odometry odometry(wheel_settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>&,
      const Pose& start)
    {
      last_start = start;
      return std::optional<Pose>(start);
    },
    anyScan);
  const std::vector<StampedScan> scans{
    {500.0, numberedScan(0), Pose{40.0, 0.0, 0.0}},
    {500.1, numberedScan(1), Pose{40.1, 0.0, 0.0}},
    {0.0, numberedScan(2), Pose{0.0, 0.0, 0.0}}};
  for (const StampedScan& scan : scans)
  {
    odometry.process(scan);
  }

  EXPECT_NEAR(last_start.x, 0.1, rounding_m);
}

/** @brief What the odometry made of a drive whose wheel odometry jumps. */
struct JumpedDrive
{
  /** @brief How far along x the pose of every scan but the first lies. */
  std::vector<std::optional<double>> positions_m;
  /** @brief Whether the wheels were left out, for the same scans. */
  std::vector<bool> without_wheels;
};

/**
 * @brief Drives along x in steps of 0.1 m, with a wheel odometry that is
 * `jump_m` further on from the fourth scan on.
 *
 * The matcher answers its start. It has no result when the start lies further
 * from the keyframe than the 5 m that the keyframe sees.
 */
JumpedDrive driveWithJump(double jump_m, bool forgets_motion)
{
  const double step_m = 0.1;
  const double sight_m = 5.0;
  const std::size_t scan_count = 7;
  const std::size_t first_after_jump = 3;
  Odometry odometry(wheel_settings,
    [sight_m](const std::vector<double>&, const std::vector<Keyframe>&,
      const Pose& start)
    {
      return std::abs(start.x) > sight_m ? std::nullopt :
        std::optional<Pose>(start);
    },
    anyScan);

  JumpedDrive drive;
  for (std::size_t i = 0; i < scan_count; ++i)
  {
    const bool has_jumped = i >= first_after_jump;
    if (forgets_motion && i == first_after_jump)
    {
      odometry.forgetMotion();
    }
    const std::optional<Pose> pose = odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(i),
      .ranges = numberedScan(i),
      .wheel_pose = Pose{step_m * static_cast<double>(i) +
        (has_jumped ? jump_m : 0.0), 0.0, 0.0}});
    if (i > 0)
    {
      drive.positions_m.push_back(
        pose ? std::optional<double>(pose->x) : std::nullopt);
      drive.without_wheels.push_back(odometry.leftWheelsOut());
    }
  }
  return drive;
}

/** @brief Requires every scan to get a pose, the scan at the jump the last pose
 * itself, and only that scan to be matched without the wheels. */
void expectOneLostStep(const JumpedDrive& drive)
{
  const std::vector<double> expected_m{0.1, 0.2, 0.2, 0.3, 0.4, 0.5};
  ASSERT_EQ(drive.positions_m.size(), expected_m.size());
  for (std::size_t i = 0; i < expected_m.size(); ++i)
  {
    ASSERT_TRUE(drive.positions_m[i]) << "scan " << i + 1;
    EXPECT_NEAR(*drive.positions_m[i], expected_m[i], rounding_m)
      << "scan " << i + 1;
  }
  EXPECT_EQ(drive.without_wheels,
    (std::vector<bool>{false, false, true, false, false, false}));
}

/** @brief When the wheel odometry begins anew 20 m away, the scan at the jump
 * is matched from the last pose, and the scans after it from the wheels. */
TEST(Odometry, GoesOnWhenTheWheelOdometryBeginsAnewElsewhere)
{
  expectOneLostStep(driveWithJump(20.0, false));
}

/** @brief When the sensor was driven 11 m on without a scan, out of sight of
 * the keyframe, the odometry goes on from the last pose. */
TEST(Odometry, GoesOnAfterAWayOutOfSightWithoutAScan)
{
  expectOneLostStep(driveWithJump(11.0, true));
}

/** @brief A scan that has no result from the wheels nor from the last pose gets
 * no pose, and was not matched without the wheels either. */
TEST(Odometry, AScanWithNoResultFromEitherStartGetsNoPose)
{
  Odometry odometry(wheel_settings,
    [](const std::vector<double>&, const std::vector<Keyframe>&, const Pose&)
    {
      return std::optional<Pose>();
    },
    anyScan);
  odometry.process({0.0, numberedScan(0), Pose{0.0, 0.0, 0.0}});

  EXPECT_FALSE(odometry.process(
    {scan_period_s, numberedScan(1), Pose{0.1, 0.0, 0.0}}));
  EXPECT_EQ(odometry.reasonForNoPose(), NoPose::no_match);
  EXPECT_FALSE(odometry.leftWheelsOut());
}

/** @brief A scan that cannot be a keyframe never becomes one. As the first scan
 * it gets no pose and is forgotten, and later on it gets a pose while the
 * keyframe before it stays. */
TEST(Odometry, AnUnfitScanNeverBecomesAKeyframe)
{
  const std::vector<double> unfit = numberedScan(7);
  std::vector<std::vector<double>> keyframes;
  OdometrySettings settings = settingsWithStart(false);
  settings.keyframe_distance_m = 0.0;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>& references,
      const Pose&)
    {
      keyframes.push_back(references.front().scan);
      return std::optional<Pose>({0.1, 0.0, 0.0});
    },
    [&unfit](const std::vector<double>& scan) { return scan != unfit; });
  double stamp_s = 0.0;
  const auto process = [&](const std::vector<double>& scan)
  {
    stamp_s += scan_period_s;
    return odometry.process({
      .stamp_s = stamp_s, .ranges = scan, .wheel_pose = std::nullopt});
  };

  EXPECT_FALSE(process(unfit));
  EXPECT_EQ(odometry.reasonForNoPose(), NoPose::unfit_first_scan);
  EXPECT_FALSE(process(numberedScan(1)));
  EXPECT_EQ(odometry.reasonForNoPose(), NoPose::first_scan);
  EXPECT_TRUE(process(unfit));
  EXPECT_TRUE(process(numberedScan(2)));

  EXPECT_EQ(keyframes,
    (std::vector<std::vector<double>>{numberedScan(1), numberedScan(1)}));
}

/** @brief The next match starts at the last pose after the previous motion was
 * forgotten by a call. */
TEST(Odometry, StartsAtTheLastPoseAfterTheMotionIsForgotten)
{
  const Pose motion{0.1, 0.0, 0.0};
  Pose last_start{};
  Odometry odometry(settingsWithStart(true),
    [&](const std::vector<double>&, const std::vector<Keyframe>&,
      const Pose& start)
    {
      last_start = start;
      return std::optional<Pose>(motion);
    },
    anyScan);
  odometry.process({0.0, numberedScan(0), std::nullopt});
  odometry.process({scan_period_s, numberedScan(1), std::nullopt});

  odometry.forgetMotion();
  odometry.process({2.0 * scan_period_s, numberedScan(2), std::nullopt});

  EXPECT_NEAR(last_start.x, motion.x, rounding_m);
}

/** @brief A scan without a pose has the reason for that, and a scan with a pose
 * has none. */
TEST(Odometry, SaysWhyAScanGetsNoPose)
{
  const Pose slow{0.05, 0.0, 0.0};
  const Pose fast{0.50, 0.0, 0.0};
  const std::vector<std::optional<Pose>> matches{
    slow, std::nullopt, fast, slow};
  const std::vector<std::optional<NoPose>> expected{
    NoPose::first_scan, NoPose::no_match, NoPose::too_fast, std::nullopt};
  OdometrySettings settings = settingsWithStart(false);
  settings.max_speed_m_s = 1.0;
  Odometry odometry(settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose&)
    {
      return matches[static_cast<std::size_t>(scan.front()) - 1];
    },
    anyScan);

  for (std::size_t number = 0; number < matches.size(); ++number)
  {
    const std::optional<Pose> pose = odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(number),
      .ranges = numberedScan(number),
      .wheel_pose = std::nullopt});

    EXPECT_EQ(pose.has_value(), !expected[number]) << "scan " << number;
    EXPECT_EQ(odometry.reasonForNoPose(), expected[number])
      << "scan " << number;
  }
}

/** @brief A drive on a circle in the irregular room, by a sensor that stands
 * at its first scan and whose scanner turns once in each scan period. */
constexpr Pose drive_start{2.6, 1.2, 0.4};
constexpr double drive_speed_m_s = 0.4;
constexpr double drive_turn_rate_rad_s = 0.8;
constexpr std::size_t drive_scan_count = 40;
constexpr std::size_t drive_ray_count = 360;
constexpr RayTimes one_turn{
  -0.5 * scan_period_s, scan_period_s / drive_ray_count};

/** @brief Returns the pose on the circle at a time from the first scan, in the
 * frame of the first scan. */
Pose onCircle(double time_s)
{
  const double turn = drive_turn_rate_rad_s * time_s;
  const double radius_m = drive_speed_m_s / drive_turn_rate_rad_s;
  return {radius_m * std::sin(turn), radius_m * (1.0 - std::cos(turn)), turn};
}

/** @brief Returns the poses that the odometry gives for the drive with the
 * joint estimator as its matcher. The scans always have the sweep, and the
 * odometry is told the given times of the rays. */
std::vector<Pose> driveOnCircle(bool corrects_sweep, const RayTimes& told_times)
{
  OdometrySettings settings = settingsWithStart(true);
  settings.corrects_sweep = corrects_sweep;
  const Parameters parameters;
  JointEstimator estimator(parameters, drive_ray_count);
  Odometry odometry(settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>& keyframes,
      const Pose& start) -> std::optional<Pose>
    {
      const Reference ring = scanToReference(
        keyframes.front().scan, keyframes.front().pose, parameters);
      const std::optional<Estimate> estimate =
        estimator.match(scan, ring, start, std::nullopt, {});
      return estimate ? std::optional<Pose>(estimate->pose) : std::nullopt;
    },
    goesAroundSensor);

  std::vector<Pose> poses;
  for (std::size_t i = 0; i < drive_scan_count; ++i)
  {
    const double stamp_s = scan_period_s * static_cast<double>(i);
    const std::optional<Pose> pose = odometry.process({
      .stamp_s = stamp_s,
      .ranges = sweptScan([stamp_s, i](double time_s)
        {
          return compose(drive_start,
            i == 0 ? Pose{} : onCircle(stamp_s + time_s));
        }, one_turn, irregularRoom(), drive_ray_count),
      .wheel_pose = std::nullopt,
      .ray_times = told_times});
    EXPECT_EQ(pose.has_value(), i > 0) << "scan " << i;
    poses.push_back(pose.value_or(Pose{}));
  }
  return poses;
}

/** @brief Expects two drives to have the same poses, to the last bit. */
void expectSamePoses(const std::vector<Pose>& actual,
  const std::vector<Pose>& expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < actual.size(); ++i)
  {
    EXPECT_EQ(actual[i].x, expected[i].x) << "scan " << i;
    EXPECT_EQ(actual[i].y, expected[i].y) << "scan " << i;
    EXPECT_EQ(actual[i].heading, expected[i].heading) << "scan " << i;
  }
}

/** @brief Without the correction of the sweep the poses do not depend on the
 * times of the rays. */
TEST(OdometryOfSweptScans, LeavesRayTimesOutWithoutCorrection)
{
  expectSamePoses(driveOnCircle(false, one_turn), driveOnCircle(false, {}));
}

/** @brief When all rays were taken at once there is nothing to correct, so the
 * poses are those without the correction. */
TEST(OdometryOfSweptScans, ChangesNothingWhenRaysWereTakenAtOnce)
{
  expectSamePoses(driveOnCircle(true, {}), driveOnCircle(false, {}));
}

/**
 * @brief The correction takes away most of the drift of the heading that the
 * sweep causes, and lowers the error of the last position.
 *
 * @details After a turn by a since the keyframe, all rays but a few see their
 * wall earlier in the turn of the scanner by the share a / (2 * pi) than they
 * did at the keyframe. The heading then drifts by that share of the turn in one
 * scan period, which adds up to `period * rate / (2 * pi)` of the whole turn of
 * the drive. The correction leaves the error of the first match, for which no
 * motion is known yet. The test allows it half of the drift.
 */
TEST(OdometryOfSweptScans, CorrectionLowersDrift)
{
  const double last_s =
    scan_period_s * static_cast<double>(drive_scan_count - 1);
  const Pose truth = onCircle(last_s);
  const double drift_rad = scan_period_s * drive_turn_rate_rad_s /
    (2.0 * std::numbers::pi) * truth.heading;

  const Pose corrected = driveOnCircle(true, one_turn).back();
  const Pose uncorrected = driveOnCircle(false, one_turn).back();

  EXPECT_GT(headingDifference(uncorrected, truth), 0.5 * drift_rad);
  EXPECT_LT(headingDifference(corrected, truth), 0.5 * drift_rad);
  EXPECT_LT(positionDifference(corrected, truth),
    0.5 * positionDifference(uncorrected, truth));
}

/** @brief A scan is matched as it came while no motion is known, which is so at
 * the first match. */
TEST(OdometryOfSweptScans, MatchesScanAsItCameWithoutKnownMotion)
{
  OdometrySettings settings = settingsWithStart(false);
  settings.corrects_sweep = true;
  std::vector<double> matched;
  Odometry odometry(settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose& start)
    {
      matched = scan;
      return std::optional<Pose>(start);
    },
    anyScan);
  const std::vector<double> scan =
    scanAt(drive_start, irregularRoom(), drive_ray_count);

  odometry.process({0.0, scan, std::nullopt, one_turn});
  odometry.process({scan_period_s, scan, std::nullopt, one_turn});

  EXPECT_EQ(matched, scan);
}

/** @brief A scan is matched as it came when its stamp repeats that of the last
 * one or jumps back, although the sensor moved before. The scan before it,
 * whose stamp is later, is corrected. */
TEST(OdometryOfSweptScans, MatchesScanAsItCameWithoutLaterStamp)
{
  const Pose motion{0.05, 0.0, 0.02};
  const double last_stamp_s = 2.0 * scan_period_s;
  OdometrySettings settings = settingsWithStart(true);
  settings.corrects_sweep = true;
  const std::vector<double> scan =
    scanAt(drive_start, irregularRoom(), drive_ray_count);

  for (const double stamp_s : {last_stamp_s, scan_period_s})
  {
    std::vector<double> matched;
    Odometry odometry(settings,
      [&](const std::vector<double>& given, const std::vector<Keyframe>&,
        const Pose& start)
      {
        matched = given;
        return std::optional<Pose>(compose(start, motion));
      },
      anyScan);

    odometry.process({0.0, scan, std::nullopt, one_turn});
    odometry.process({scan_period_s, scan, std::nullopt, one_turn});
    odometry.process({last_stamp_s, scan, std::nullopt, one_turn});
    EXPECT_NE(matched, scan);
    odometry.process({stamp_s, scan, std::nullopt, one_turn});
    EXPECT_EQ(matched, scan) << "stamp " << stamp_s;
  }
}

/** @brief What the odometry hands on of the third scan of a sensor that goes
 * straight on while its scanner turns. */
struct SweptThirdScan
{
  /** @brief The scan as a sensor that stands still would take it. */
  std::vector<double> still;
  /** @brief The scans of its matches. */
  std::vector<std::vector<double>> matched;
  /** @brief The scan that was asked whether it can be the keyframe. */
  std::vector<double> checked;
};

/** @brief Returns the third scan of a drive in which its first match starts
 * outside the keyframe and its last pose lies far from it. The matcher gives
 * the second scan a step that sets the previous motion. */
SweptThirdScan sweptThirdScan()
{
  const Pose step{0.1, 0.0, 0.0};
  const Pose far_from_keyframe{0.6, 0.0, 0.0};
  const std::vector<double> ranges =
    scanAt(drive_start, irregularRoom(), drive_ray_count);
  OdometrySettings settings = settingsWithStart(true);
  settings.corrects_sweep = true;

  std::size_t scan_number = 0;
  SweptThirdScan third;
  Odometry odometry(settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose&)
    {
      MatchedPose matched = scan_number == 1 ? step : far_from_keyframe;
      if (scan_number == 2)
      {
        matched.starts_outside = third.matched.empty();
        third.matched.push_back(scan);
      }
      return std::optional<MatchedPose>(matched);
    },
    [&](const std::vector<double>& scan)
    {
      third.checked = scan;
      return true;
    });
  for (; scan_number < 3; ++scan_number)
  {
    odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(scan_number),
      .ranges = ranges,
      .wheel_pose = std::nullopt,
      .ray_times = one_turn});
  }
  third.still =
    scanFromOnePose(ranges, {step.x / scan_period_s, 0.0, 0.0}, one_turn);
  EXPECT_NE(third.still, ranges);
  return third;
}

/** @brief Both matches of a scan take it without the motion during it, and
 * `scanFromOnePose` gives the expected scan. */
TEST(OdometryOfSweptScans, CorrectsScanForBothOfItsMatches)
{
  const SweptThirdScan third = sweptThirdScan();

  ASSERT_EQ(third.matched.size(), 2U);
  EXPECT_EQ(third.matched.front(), third.still);
  EXPECT_EQ(third.matched.back(), third.still);
}

/** @brief The scan that may become the keyframe is the one without the motion
 * during it, and `scanFromOnePose` gives the expected scan. */
TEST(OdometryOfSweptScans, AsksForKeyframeWithCorrectedScan)
{
  const SweptThirdScan third = sweptThirdScan();

  EXPECT_EQ(third.checked, third.still);
}

/** @brief Whether a scan can be a keyframe, the setting for the overlap, the
 * overlap that the match of that scan gives, and whether it becomes the
 * keyframe. */
struct OverlapCase
{
  bool can_be_keyframe;
  double keyframe_overlap;
  double overlap;
  bool becomes_keyframe;
};

class KeyframeByOverlap : public ::testing::TestWithParam<OverlapCase>
{
};

/** @brief A scan near the keyframe becomes the new one when the overlap of its
 * match is below the setting and the scan can be a keyframe. */
TEST_P(KeyframeByOverlap, FollowsTheSetting)
{
  const OverlapCase& given = GetParam();
  const std::vector<double> first = numberedScan(0);
  const std::vector<double> second = numberedScan(1);
  OdometrySettings settings = settingsWithStart(false);
  settings.keyframe_overlap = given.keyframe_overlap;
  std::vector<double> keyframe;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>& keyframes,
      const Pose& start)
    {
      keyframe = keyframes.front().scan;
      MatchedPose matched = start;
      matched.overlap = given.overlap;
      return std::optional<MatchedPose>(matched);
    },
    [&](const std::vector<double>& scan)
    {
      return scan != second || given.can_be_keyframe;
    });

  for (const std::size_t number : {0, 1, 2})
  {
    odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(number),
      .ranges = numberedScan(number),
      .wheel_pose = std::nullopt});
  }

  EXPECT_EQ(keyframe, given.becomes_keyframe ? second : first);
}

INSTANTIATE_TEST_SUITE_P(Overlaps, KeyframeByOverlap, ::testing::Values(
  OverlapCase{true, 0.5, 0.4, true},
  OverlapCase{true, 0.5, 0.5, false},
  OverlapCase{true, 0.5, 0.6, false},
  OverlapCase{true, 0.0, 0.0, false},
  OverlapCase{false, 0.5, 0.4, false}));

/** @brief How far the sensor moves from one scan to the next, by the wheels and
 * by the match of the second scan, in metres. */
constexpr double steady_step_m = 0.1;

/** @brief Returns the result of a match at a distance along x. */
MatchedPose matchedAt(double x_m, double spread_m, bool starts_outside)
{
  MatchedPose matched = Pose{x_m, 0.0, 0.0};
  matched.spread_m = spread_m;
  matched.starts_outside = starts_outside;
  return matched;
}

/** @brief What the odometry made of the third scan of a drive. */
struct ThirdScan
{
  /** @brief Where the matches of that scan started along x, in order. */
  std::vector<double> starts_m;
  std::optional<Pose> pose;
  std::optional<NoPose> reason_for_no_pose;
  bool kept_second_match;
  bool left_previous_motion_out;
  bool left_wheels_out;
};

/** @brief The stamps of three scans, one period apart. */
const std::vector<double> steady_stamps_s{0.0, scan_period_s,
  2.0 * scan_period_s};

/**
 * @brief Runs the odometry over three scans, one steady step apart by the
 * wheels, and returns what it made of the third one. The match of the second
 * scan moves by that step too. Those of the third scan have the results that
 * are given, in order.
 */
ThirdScan thirdScanWith(const OdometrySettings& settings,
  const std::vector<std::optional<MatchedPose>>& results,
  const std::vector<double>& stamps_s = steady_stamps_s)
{
  std::vector<double> starts_m;
  Odometry odometry(settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose& start)
    {
      if (scan == numberedScan(1))
      {
        return std::optional<MatchedPose>(
          matchedAt(steady_step_m, 0.0, false));
      }
      starts_m.push_back(start.x);
      return results.at(starts_m.size() - 1);
    },
    anyScan);

  std::optional<Pose> pose;
  for (std::size_t i = 0; i < stamps_s.size(); ++i)
  {
    pose = odometry.process({
      .stamp_s = stamps_s[i],
      .ranges = numberedScan(i),
      .wheel_pose = Pose{steady_step_m * static_cast<double>(i), 0.0, 0.0}});
  }
  return {starts_m, pose, odometry.reasonForNoPose(),
    odometry.keptSecondMatch(), odometry.leftPreviousMotionOut(),
    odometry.leftWheelsOut()};
}

/** @brief The settings of a start from the wheels and of one from the previous
 * motion, both of which put the third scan two steady steps on. */
const std::vector<OdometrySettings> motion_settings{
  wheel_settings, settingsWithStart(true)};

/** @brief Requires the third scan to be matched from the motion and then from
 * the last pose. */
void expectBothStarts(const ThirdScan& third)
{
  ASSERT_EQ(third.starts_m.size(), 2U);
  EXPECT_NEAR(third.starts_m.front(), 2.0 * steady_step_m, rounding_m);
  EXPECT_NEAR(third.starts_m.back(), steady_step_m, rounding_m);
}

/** @brief When a motion leads outside what the keyframe saw, the match from the
 * last pose replaces the first when it fits better. The motion that the first
 * started from then counts as left out. */
TEST(Odometry, KeepsTheMatchFromTheLastPoseWhenItFitsBetter)
{
  const double better_m = 0.12;
  for (const OdometrySettings& settings : motion_settings)
  {
    SCOPED_TRACE(settings.start_from_wheel_odometry);

    const ThirdScan third = thirdScanWith(settings,
      {matchedAt(0.2, 0.02, true), matchedAt(better_m, 0.01, false)});

    expectBothStarts(third);
    ASSERT_TRUE(third.pose);
    EXPECT_NEAR(third.pose->x, better_m, rounding_m);
    EXPECT_TRUE(third.kept_second_match);
    EXPECT_EQ(third.left_wheels_out, settings.start_from_wheel_odometry);
    EXPECT_EQ(third.left_previous_motion_out,
      settings.start_from_previous_motion);
  }
}

/** @brief The match from a motion that leads outside what the keyframe saw
 * stays when the one from the last pose fits equally well, fits worse or has no
 * result. */
TEST(Odometry, KeepsTheMatchFromTheMotionUnlessAnotherFitsBetter)
{
  const double from_motion_m = 0.2;
  const std::vector<std::optional<MatchedPose>> others{
    matchedAt(0.12, 0.02, false), matchedAt(0.12, 0.03, false), std::nullopt};
  for (const OdometrySettings& settings : motion_settings)
  {
    for (const std::optional<MatchedPose>& other : others)
    {
      const ThirdScan third = thirdScanWith(settings,
        {matchedAt(from_motion_m, 0.02, true), other});

      expectBothStarts(third);
      ASSERT_TRUE(third.pose);
      EXPECT_NEAR(third.pose->x, from_motion_m, rounding_m);
      EXPECT_FALSE(third.kept_second_match);
      EXPECT_FALSE(third.left_previous_motion_out);
      EXPECT_FALSE(third.left_wheels_out);
    }
  }
}

/** @brief How far the better match from the last pose lies from the start from
 * the motion, and whether that is within reach of a match. */
struct ReachCase
{
  Pose from_start;
  bool within_reach;
};

class SecondMatchByReach : public ::testing::TestWithParam<ReachCase>
{
};

/** @brief A match from the last pose that fits better replaces the one from the
 * motion wherever it lies. The motion is reported as left out only when the
 * better match lies out of reach of the start from the motion, along x, along y
 * or in heading. The result of the first match lies elsewhere and decides
 * nothing. */
TEST_P(SecondMatchByReach, DecidesOnlyWhetherTheMotionWasLeftOut)
{
  const Pose start{2.0 * steady_step_m, 0.0, 0.0};
  const Pose& from_start = GetParam().from_start;
  MatchedPose second{
    Pose{start.x + from_start.x, from_start.y, from_start.heading}};
  second.spread_m = 0.01;
  MatchedPose first{Pose{start.x + 0.15, 0.15, -0.2}};
  first.spread_m = 0.02;
  first.starts_outside = true;
  for (OdometrySettings settings : motion_settings)
  {
    SCOPED_TRACE(settings.start_from_wheel_odometry);
    settings.match_reach_m = 0.2;
    settings.match_reach_rad = 0.3;

    const ThirdScan third = thirdScanWith(settings, {first, second});

    const bool leaves_motion_out = !GetParam().within_reach;
    expectBothStarts(third);
    ASSERT_TRUE(third.pose);
    EXPECT_NEAR(third.pose->x, second.pose.x, rounding_m);
    EXPECT_NEAR(third.pose->y, second.pose.y, rounding_m);
    EXPECT_NEAR(third.pose->heading, second.pose.heading, rounding_rad);
    EXPECT_TRUE(third.kept_second_match);
    EXPECT_EQ(third.left_wheels_out,
      leaves_motion_out && settings.start_from_wheel_odometry);
    EXPECT_EQ(third.left_previous_motion_out,
      leaves_motion_out && settings.start_from_previous_motion);
  }
}

INSTANTIATE_TEST_SUITE_P(Poses, SecondMatchByReach, ::testing::Values(
  ReachCase{{-0.19, 0.0, 0.0}, true},
  ReachCase{{0.19, -0.19, 0.29}, true},
  ReachCase{{-0.21, 0.0, 0.0}, false},
  ReachCase{{0.21, 0.0, 0.0}, false},
  ReachCase{{0.0, 0.21, 0.0}, false},
  ReachCase{{0.0, 0.0, -0.31}, false}));

/** @brief The reach of a heading goes across half a turn. The start lies a
 * little before it and the better match from the last pose a little beyond. */
TEST(Odometry, MeasuresTheReachOfAHeadingAcrossHalfATurn)
{
  const double half_turn_rad = std::numbers::pi;
  const double beside_rad = 0.1;
  const Pose before{0.0, 0.0, half_turn_rad - beside_rad};
  const Pose beyond{0.0, 0.0, beside_rad - half_turn_rad};
  OdometrySettings settings = wheel_settings;
  settings.keyframe_angle_rad = 2.0 * half_turn_rad;
  settings.match_reach_rad = 3.0 * beside_rad;
  bool is_second_match = false;
  Odometry odometry(settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose&)
    {
      if (scan == numberedScan(1))
      {
        return std::optional<MatchedPose>(before);
      }
      MatchedPose matched = is_second_match ? beyond : before;
      matched.spread_m = is_second_match ? 0.01 : 0.02;
      matched.starts_outside = true;
      is_second_match = true;
      return std::optional<MatchedPose>(matched);
    },
    anyScan);

  const std::optional<Pose> pose =
    lastPose(odometry, {{0.0, 0.0, 0.0}, before, before});

  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->heading, beyond.heading, rounding_rad);
  EXPECT_TRUE(odometry.keptSecondMatch());
  EXPECT_FALSE(odometry.leftWheelsOut());
}

/** @brief When the match from the wheels has no result, the one from the last
 * pose is kept also when it lies within reach of the start from the wheels, and
 * the wheels are reported as left out. */
TEST(Odometry, KeepsTheOnlyResultWithinReach)
{
  OdometrySettings settings = wheel_settings;
  settings.match_reach_m = 0.2;
  settings.match_reach_rad = 0.3;

  const ThirdScan third =
    thirdScanWith(settings, {std::nullopt, matchedAt(0.12, 0.01, false)});

  expectBothStarts(third);
  EXPECT_TRUE(third.pose);
  EXPECT_TRUE(third.kept_second_match);
  EXPECT_TRUE(third.left_wheels_out);
}

/** @brief The speed limit of the tests with two matches, in metres per second.
 * The third scan then lies at most 0.25 m along x. */
constexpr double two_match_max_speed_m_s = 1.5;

/** @brief Returns motion settings with the speed limit of those tests. */
OdometrySettings withSpeedLimit(OdometrySettings settings)
{
  settings.max_speed_m_s = two_match_max_speed_m_s;
  return settings;
}

/** @brief A match that moves faster than the limit is left out of the choice
 * between two matches, so the other one is kept also when it fits worse. */
TEST(Odometry, KeepsTheMatchWithinTheLimitsWhenTheOtherIsTooFast)
{
  const double slow_m = 0.2;
  const double fast_m = 0.4;
  for (const OdometrySettings& settings : motion_settings)
  {
    for (const bool first_is_fast : {true, false})
    {
      SCOPED_TRACE(first_is_fast);

      const ThirdScan third = thirdScanWith(withSpeedLimit(settings),
        {matchedAt(first_is_fast ? fast_m : slow_m,
          first_is_fast ? 0.01 : 0.02, true),
          matchedAt(first_is_fast ? slow_m : fast_m,
            first_is_fast ? 0.02 : 0.01, false)});

      expectBothStarts(third);
      ASSERT_TRUE(third.pose);
      EXPECT_NEAR(third.pose->x, slow_m, rounding_m);
      EXPECT_EQ(third.kept_second_match, first_is_fast);
    }
  }
}

/** @brief A scan of which every match with a result is too fast gets no pose
 * for that reason. */
TEST(Odometry, RefusesAScanWhoseMatchesAreAllTooFast)
{
  const std::vector<std::vector<std::optional<MatchedPose>>> all_results{
    {matchedAt(0.4, 0.02, true), matchedAt(0.5, 0.01, false)},
    {matchedAt(0.4, 0.02, true), std::nullopt},
    {std::nullopt, matchedAt(0.4, 0.02, false)}};
  for (const std::vector<std::optional<MatchedPose>>& results : all_results)
  {
    const ThirdScan third =
      thirdScanWith(withSpeedLimit(wheel_settings), results);

    expectBothStarts(third);
    EXPECT_FALSE(third.pose);
    EXPECT_EQ(third.reason_for_no_pose, NoPose::too_fast);
    EXPECT_FALSE(third.kept_second_match);
    EXPECT_FALSE(third.left_wheels_out);
  }
}

/** @brief A scan without a pose kept no second match and left no motion out,
 * also when the scan before it did both. */
TEST(Odometry, ForgetsTheSecondMatchOfTheScanBefore)
{
  const double last_pose_m = steady_step_m;
  for (const OdometrySettings& settings : motion_settings)
  {
    SCOPED_TRACE(settings.start_from_wheel_odometry);
    Odometry odometry(settings,
      [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
        const Pose& start)
      {
        const bool leads_outside = start.x > last_pose_m + rounding_m;
        return scan == numberedScan(3) ? std::nullopt :
          std::optional<MatchedPose>(matchedAt(last_pose_m,
            leads_outside ? 0.02 : 0.01, leads_outside));
      },
      anyScan);
    ASSERT_TRUE(lastPose(odometry,
      {{0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.2, 0.0, 0.0}}));
    ASSERT_TRUE(odometry.keptSecondMatch());
    ASSERT_TRUE(odometry.leftWheelsOut() || odometry.leftPreviousMotionOut());

    ASSERT_FALSE(odometry.process(
      {3.0 * scan_period_s, numberedScan(3), Pose{0.3, 0.0, 0.0}}));

    EXPECT_FALSE(odometry.keptSecondMatch());
    EXPECT_FALSE(odometry.leftPreviousMotionOut());
    EXPECT_FALSE(odometry.leftWheelsOut());
  }
}

/** @brief The overlap that makes a scan the keyframe is that of the match that
 * was kept, and not that of the other one. */
TEST(Odometry, TakesTheOverlapOfTheMatchThatWasKept)
{
  const double low = 0.4;
  const double high = 0.6;
  for (const bool keeps_second : {true, false})
  {
    for (const bool kept_overlap_is_low : {true, false})
    {
      SCOPED_TRACE(keeps_second);
      SCOPED_TRACE(kept_overlap_is_low);
      OdometrySettings settings = wheel_settings;
      settings.keyframe_overlap = 0.5;
      std::vector<double> keyframe;
      std::size_t matches_of_second_scan = 0;
      Odometry odometry(settings,
        [&](const std::vector<double>& scan,
          const std::vector<Keyframe>& keyframes, const Pose& start)
        {
          keyframe = keyframes.front().scan;
          MatchedPose matched = start;
          if (scan == numberedScan(1))
          {
            const bool is_second = matches_of_second_scan == 1;
            const bool is_kept = is_second == keeps_second;
            matched.starts_outside = true;
            matched.spread_m = is_kept ? 0.01 : 0.02;
            matched.overlap = is_kept == kept_overlap_is_low ? low : high;
            ++matches_of_second_scan;
          }
          return std::optional<MatchedPose>(matched);
        },
        anyScan);

      lastPose(odometry, {{0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.2, 0.0, 0.0}});

      EXPECT_EQ(matches_of_second_scan, 2U);
      EXPECT_EQ(keyframe, numberedScan(kept_overlap_is_low ? 1 : 0));
    }
  }
}

/** @brief The previous motion counts as a start from a motion also when the
 * wheels are asked for and give none. The scan is then matched twice when that
 * start lies outside, and once when no previous motion is known. */
TEST(Odometry, TakesThePreviousMotionForAMotionWhenItIsKnown)
{
  OdometrySettings settings = wheel_settings;
  settings.start_from_previous_motion = true;
  for (const bool is_known : {true, false})
  {
    SCOPED_TRACE(is_known);
    std::vector<double> starts_m;
    Odometry odometry(settings,
      [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
        const Pose& start)
      {
        if (scan == numberedScan(2))
        {
          starts_m.push_back(start.x);
        }
        return std::optional<MatchedPose>(
          matchedAt(steady_step_m, 0.0, true));
      },
      anyScan);
    odometry.process({0.0, numberedScan(0), std::nullopt});
    odometry.process({scan_period_s, numberedScan(1), std::nullopt});
    if (!is_known)
    {
      odometry.forgetMotion();
    }

    odometry.process({2.0 * scan_period_s, numberedScan(2), std::nullopt});

    ASSERT_EQ(starts_m.size(), is_known ? 2U : 1U);
    EXPECT_NEAR(starts_m.front(), (is_known ? 2.0 : 1.0) * steady_step_m,
      rounding_m);
    EXPECT_NEAR(starts_m.back(), steady_step_m, rounding_m);
  }
}

/** @brief A scan is matched once when its match has a result and started inside
 * what the keyframe saw, or did not start from a motion. */
TEST(Odometry, MatchesOnceWithoutAMotionThatLeadsOutside)
{
  const std::vector<double> stamps_that_jump_back_s{
    500.0, 500.0 + scan_period_s, 0.0};
  for (const OdometrySettings& settings : motion_settings)
  {
    EXPECT_EQ(thirdScanWith(settings,
      {matchedAt(0.2, 0.02, false)}).starts_m.size(), 1U);
    EXPECT_EQ(thirdScanWith(settings, {matchedAt(0.2, 0.02, true)},
      stamps_that_jump_back_s).starts_m.size(), 1U);
  }
  EXPECT_EQ(thirdScanWith(settingsWithStart(false),
    {matchedAt(0.2, 0.02, true)}).starts_m.size(), 1U);
}

/** @brief A scan with a gap whose wheels stand still starts exactly at the
 * keyframe. That place lies inside the ring of the keyframe, so the scan is
 * matched once, wherever around the sensor the blind sector lies. */
TEST(Odometry, MatchesOnceFromThePlaceOfAKeyframeWithAGap)
{
  const std::size_t ray_count = 360;
  const std::size_t rays_per_turn_of_sector = 5;
  const Pose sensor{2.6, 1.9, 0.4};
  const double field_of_view_rad = 1.5 * std::numbers::pi;
  std::vector<double> ranges = scanWithFieldOfView(sensor, irregularRoom(),
    ray_count, field_of_view_rad);
  for (std::size_t turned = 0; turned < ray_count;
    turned += rays_per_turn_of_sector)
  {
    SCOPED_TRACE(turned);
    std::ranges::rotate(ranges, ranges.begin() + rays_per_turn_of_sector);
    std::size_t match_count = 0;
    Odometry odometry(wheel_settings,
      [&](const std::vector<double>&, const std::vector<Keyframe>& keyframes,
        const Pose& start)
      {
        ++match_count;
        const Keyframe& keyframe = keyframes.front();
        MatchedPose matched = start;
        matched.starts_outside = !isInside(start,
          scanToReference(keyframe.scan, keyframe.pose, Parameters{}));
        return std::optional<MatchedPose>(matched);
      },
      anyScan);

    odometry.process({0.0, ranges, sensor});
    odometry.process({scan_period_s, ranges, sensor});

    EXPECT_EQ(match_count, 1U);
  }
}

/** @brief A scan that is refused as too fast leaves the previous motion known.
 * The next match continues that motion from the last pose, over the time since
 * the scan before the refused one. */
TEST(Odometry, KeepsThePreviousMotionAfterAScanThatIsTooFast)
{
  const double fast_m = 1.0;
  double last_start_m = 0.0;
  Odometry odometry(withSpeedLimit(settingsWithStart(true)),
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose& start)
    {
      last_start_m = start.x;
      return std::optional<MatchedPose>(matchedAt(
        scan == numberedScan(2) ? fast_m : steady_step_m, 0.0, false));
    },
    anyScan);
  const auto process = [&](std::size_t number)
  {
    return odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(number),
      .ranges = numberedScan(number),
      .wheel_pose = std::nullopt});
  };
  process(0);
  ASSERT_TRUE(process(1));
  ASSERT_FALSE(process(2));
  ASSERT_EQ(odometry.reasonForNoPose(), NoPose::too_fast);

  process(3);

  EXPECT_NEAR(last_start_m, 3.0 * steady_step_m, rounding_m);
}

/** @brief After a scan whose match from the last pose was kept, the previous
 * motion is the one that leads to the pose of that match. */
TEST(Odometry, TakesThePreviousMotionFromTheMatchThatWasKept)
{
  const double kept_m = 0.12;
  double last_start_m = 0.0;
  Odometry odometry(settingsWithStart(true),
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose& start)
    {
      last_start_m = start.x;
      const bool leads_outside =
        scan == numberedScan(2) && start.x > kept_m;
      return scan == numberedScan(1) ? matchedAt(steady_step_m, 0.0, false) :
        matchedAt(leads_outside ? start.x : kept_m, leads_outside ? 0.02 : 0.01,
          leads_outside);
    },
    anyScan);

  for (std::size_t i = 0; i < 4; ++i)
  {
    odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(i),
      .ranges = numberedScan(i),
      .wheel_pose = std::nullopt});
  }

  EXPECT_NEAR(last_start_m, kept_m + (kept_m - steady_step_m), rounding_m);
}

/** @brief A match function that returns a pose alone has a full overlap and
 * starts inside. So no overlap setting makes its scan the keyframe, and no
 * scan is matched twice. */
TEST(Odometry, TakesAMatchFunctionThatReturnsAPoseAlone)
{
  OdometrySettings settings = wheel_settings;
  settings.keyframe_overlap = 1.0;
  std::vector<std::vector<double>> keyframes;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>& references,
      const Pose& start) -> std::optional<Pose>
    {
      keyframes.push_back(references.front().scan);
      return start;
    },
    anyScan);
  const std::vector<Pose> wheel_poses{
    {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.2, 0.0, 0.0}};

  const std::optional<Pose> pose = lastPose(odometry, wheel_poses);

  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->x, wheel_poses.back().x, rounding_m);
  EXPECT_EQ(keyframes,
    (std::vector<std::vector<double>>{numberedScan(0), numberedScan(0)}));
}

/** @brief The rays of a scan that the real matcher takes. */
constexpr std::size_t matched_ray_count = 360;

/** @brief The greatest range in a corridor and the standard deviation of the
 * noise, in metres. */
constexpr double corridor_max_range_m = 20.0;
constexpr double corridor_noise_m = 0.01;

/** @brief The keyframes of the shipped file and the bounds of the estimate. */
OdometrySettings shippedSettings(bool from_wheels)
{
  const Parameters parameters;
  OdometrySettings settings;
  settings.keyframe_distance_m = 0.5;
  settings.keyframe_angle_rad = 0.0873;
  settings.start_from_previous_motion = true;
  settings.start_from_wheel_odometry = from_wheels;
  settings.match_reach_m = parameters.bound_xy_m;
  settings.match_reach_rad = parameters.bound_heading_rad;
  return settings;
}

/** @brief Returns the odometry of the node, with the real matcher. */
Odometry odometryWith(const OdometrySettings& settings,
  JointEstimator& estimator, const Parameters& parameters)
{
  return Odometry(settings,
    [&estimator, &parameters](const std::vector<double>& scan,
      const std::vector<Keyframe>& keyframes, const Pose& start)
    {
      const Reference ring = scanToReference(keyframes.front().scan,
        keyframes.front().pose, parameters);
      const std::optional<Estimate> estimate =
        estimator.match(scan, ring, start, std::nullopt, {});
      return estimate ? std::optional<MatchedPose>(matchedPoseOf(
        scan, *estimate, !isInside(start, ring), parameters)) : std::nullopt;
    },
    [&parameters](const std::vector<double>& scan)
    {
      return hasWall(scanToReference(scan, {}, parameters));
    });
}

/** @brief Returns the scan of a sensor with a field of view in a room, with
 * noise. A range beyond the greatest one is infinite. */
std::vector<double> noisyScan(const Pose& pose, const Polygon& room,
  double field_of_view_rad, double max_range_m,
  std::normal_distribution<double>& noise_m, std::mt19937_64& engine)
{
  std::vector<double> scan =
    scanWithFieldOfView(pose, room, matched_ray_count, field_of_view_rad);
  for (double& range : scan)
  {
    range += noise_m(engine);
    range = range > max_range_m ?
      std::numeric_limits<double>::infinity() : range;
  }
  return scan;
}

/**
 * @brief Drives along x through a corridor, in equal steps and with the sensor
 * looking along x, and returns the share of the scans that got their pose from
 * their second match. The matcher is the real one, and the wheel odometry is
 * the true pose.
 */
double shareOfSecondMatchesKeptIn(const Polygon& corridor,
  const OdometrySettings& settings, const Pose& first, double step_m,
  std::size_t step_count, double field_of_view_rad)
{
  const Parameters parameters;
  JointEstimator estimator(parameters, matched_ray_count);
  Odometry odometry = odometryWith(settings, estimator, parameters);

  std::mt19937_64 engine(1);
  std::normal_distribution<double> noise_m(0.0, corridor_noise_m);
  std::size_t kept = 0;
  for (std::size_t i = 0; i <= step_count; ++i)
  {
    const Pose truth{
      first.x + step_m * static_cast<double>(i), first.y, first.heading};
    odometry.process({scan_period_s * static_cast<double>(i),
      noisyScan(truth, corridor, field_of_view_rad, corridor_max_range_m,
        noise_m, engine), truth});
    kept += odometry.keptSecondMatch() ? 1 : 0;
  }
  return static_cast<double>(kept) / static_cast<double>(step_count + 1);
}

/** @brief The greatest share of the scans in a bare corridor that may keep the
 * match from the last pose. Over 100 seeds of the noise the share is at most
 * 0.01 with the margins of the choice between two matches, and at least 0.25
 * without them (measured). */
constexpr double most_second_matches_kept = 0.05;

/** @brief A sensor of 270 degrees that backs up through a bare corridor hardly
 * ever keeps the match from the last pose in place of the one from the wheels.
 * Both ends are out of range, so no ray fixes the position along the corridor
 * and the scan cannot tell the two matches apart. The bound lies between the
 * shares with the margins of the choice, 1 of 101 at most, and without them, 47
 * of 101 at least. */
TEST(Odometry, KeepsTheWheelsBackwardsThroughABareCorridor)
{
  EXPECT_LE(shareOfSecondMatchesKeptIn(rectangle(60.0, 2.4),
    shippedSettings(true), {36.0, 1.2, 0.0}, -0.1, 100,
    1.5 * std::numbers::pi), most_second_matches_kept);
}

/** @brief A sensor of 360 degrees that drives away from the end of a corridor
 * hardly ever keeps the match from the last pose in place of the one from the
 * previous motion. While the end is in range both matches lead to the same
 * pose, and after that no ray fixes the position along the corridor, so the
 * scan cannot tell the two apart. The bound lies between the shares with the
 * margins of the choice, 1 of 251 at most, and without them, 66 of 251 at
 * least. */
TEST(Odometry, KeepsThePreviousMotionThroughABareCorridor)
{
  EXPECT_LE(shareOfSecondMatchesKeptIn(rectangle(80.0, 3.0),
    shippedSettings(false), {10.0, 1.5, 0.0}, 0.1, 250,
    2.0 * std::numbers::pi), most_second_matches_kept);
}

class KeyframeOfACoveredSensor : public ::testing::TestWithParam<double>
{
};

/** @brief A sensor of any field of view that is covered for one scan keeps the
 * keyframe from before it, and the poses after it are the true ones of the
 * drive. The parameter is the field of view in degrees. */
TEST_P(KeyframeOfACoveredSensor, StaysForOneCoveredScan)
{
  const double field_of_view_rad = GetParam() / 180.0 * std::numbers::pi;
  const double max_range_m = 20.0;
  const double step_m = 0.12;
  const double noise_deviation_m = 0.01;
  const double tolerance_m = 0.02;
  const std::size_t scan_count = 12;
  const std::size_t covered_scan = 5;
  const std::size_t first_seen_ray = 200;
  const std::size_t seen_ray_count = 2;
  const Pose first{1.6, 1.8, 0.0};
  const Parameters parameters;
  JointEstimator estimator(parameters, matched_ray_count);
  Odometry odometry =
    odometryWith(shippedSettings(true), estimator, parameters);
  std::mt19937_64 engine(1);
  std::normal_distribution<double> noise_m(0.0, noise_deviation_m);

  for (std::size_t i = 0; i < scan_count; ++i)
  {
    SCOPED_TRACE(i);
    const Pose motion{step_m * static_cast<double>(i), 0.0, 0.0};
    std::vector<double> scan = noisyScan(compose(first, motion),
      irregularRoom(), field_of_view_rad, max_range_m, noise_m, engine);
    for (std::size_t ray = 0; ray < scan.size(); ++ray)
    {
      const bool is_seen = ray >= first_seen_ray &&
        ray < first_seen_ray + seen_ray_count;
      scan[ray] = i == covered_scan && !is_seen ?
        std::numeric_limits<double>::infinity() : scan[ray];
    }

    const std::optional<Pose> pose = odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(i),
      .ranges = scan,
      .wheel_pose = motion});

    if (i > covered_scan)
    {
      ASSERT_TRUE(pose);
      EXPECT_LE(positionDifference(*pose, motion), tolerance_m);
    }
  }
}

INSTANTIATE_TEST_SUITE_P(FieldsOfView, KeyframeOfACoveredSensor,
  ::testing::Values(360.0, 270.0, 200.0));

/** @brief A sensor of 200 degrees that leaves a hall and drives along the front
 * of a building keeps its path. Outside it sees less than half of its field of
 * view, and its scans do not go around it. The expected pose is the true one of
 * the drive. */
TEST(Odometry, FollowsANarrowSensorOutOfAHall)
{
  const Polygon hall_and_front{{0.0, 0.0}, {8.0, 0.0}, {8.0, 2.0}, {9.0, 2.0},
    {9.0, 1.2}, {11.0, 1.2}, {11.0, 2.2}, {14.0, 2.2}, {14.0, 1.0},
    {17.0, 1.0}, {17.0, 2.4}, {21.0, 2.4}, {21.0, 1.4}, {24.0, 1.4},
    {24.0, 2.2}, {40.0, 2.2}, {40.0, 60.0}, {8.0, 60.0}, {8.0, 5.5},
    {8.0, 8.0}, {0.0, 8.0}};
  const double field_of_view_rad = 200.0 / 180.0 * std::numbers::pi;
  const double max_range_m = 10.0;
  const double noise_deviation_m = 0.03;
  const double step_m = 0.1;
  const std::size_t step_count = 180;
  const double tolerance_m = 0.5;
  const std::size_t rays_in_view = 201;
  const Pose first{3.0, 3.8, 0.0};
  const Parameters parameters;
  JointEstimator estimator(parameters, matched_ray_count);
  Odometry odometry =
    odometryWith(shippedSettings(false), estimator, parameters);
  std::mt19937_64 engine(1);
  std::normal_distribution<double> noise_m(0.0, noise_deviation_m);

  Pose motion{};
  std::optional<Pose> pose;
  for (std::size_t i = 0; i <= step_count; ++i)
  {
    motion.x = step_m * static_cast<double>(i);
    pose = odometry.process({scan_period_s * static_cast<double>(i),
      noisyScan(compose(first, motion), hall_and_front, field_of_view_rad,
        max_range_m, noise_m, engine),
      std::nullopt, RayTimes{}, rays_in_view});
  }

  ASSERT_TRUE(pose);
  EXPECT_LE(positionDifference(*pose, motion), tolerance_m);
}

/** @brief Which rays of a scan of ten have a range, how many of the ten the
 * sensor has, and whether the scan may be the first keyframe and one after a
 * keyframe with ten ranges. */
struct SeenCase
{
  std::vector<std::size_t> seen;
  std::size_t rays_in_view;
  bool can_be_first;
  bool can_be_later;
};

class KeyframeBySeenShare : public ::testing::TestWithParam<SeenCase>
{
};

/** @brief Returns a scan of ten rays with a range on those that are given. */
std::vector<double> scanSeenBy(const std::vector<std::size_t>& rays)
{
  const std::size_t ray_count = 10;
  std::vector<double> scan(ray_count, std::numeric_limits<double>::infinity());
  for (const std::size_t ray : rays)
  {
    scan[ray] = 1.0;
  }
  return scan;
}

/** @brief A scan can be the first keyframe when half of the rays of its sensor
 * have a range or when it goes around the sensor. A later one needs half as
 * many ranges as the keyframe before it. */
TEST_P(KeyframeBySeenShare, FollowsWhatTheScanSees)
{
  const SeenCase& given = GetParam();
  const std::vector<double> scan = scanSeenBy(given.seen);
  const std::vector<double> whole(scan.size(), 2.0);
  OdometrySettings settings;
  settings.keyframe_seen_share = 0.5;
  settings.keyframe_replacement_share = 0.5;
  std::vector<double> keyframe;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>& keyframes,
      const Pose& start)
    {
      keyframe = keyframes.front().scan;
      return std::optional<MatchedPose>(start);
    },
    anyScan);
  const auto process = [&](std::size_t number,
    const std::vector<double>& ranges, std::size_t rays_in_view)
  {
    odometry.process({scan_period_s * static_cast<double>(number), ranges,
      std::nullopt, RayTimes{}, rays_in_view});
  };

  process(0, scan, given.rays_in_view);
  EXPECT_EQ(odometry.reasonForNoPose(), given.can_be_first ?
    NoPose::first_scan : NoPose::unfit_first_scan);

  process(1, whole, whole.size());
  process(2, scan, given.rays_in_view);
  process(3, whole, whole.size());
  EXPECT_EQ(keyframe, given.can_be_later ? scan : whole);
}

INSTANTIATE_TEST_SUITE_P(Scans, KeyframeBySeenShare, ::testing::Values(
  SeenCase{{0, 1, 2, 3}, 10, false, false},
  SeenCase{{0, 1, 2, 3}, 0, false, false},
  SeenCase{{0, 1, 2, 3, 4}, 10, true, true},
  SeenCase{{0, 3, 6}, 10, true, false},
  SeenCase{{0, 1, 2, 3}, 9, false, false},
  SeenCase{{0, 1, 2, 3}, 8, true, false}));

/** @brief How many rays of a scan have a range, the share that it needs, and
 * whether it replaces a keyframe that saw four rays on one side. */
struct ReplacementCase
{
  std::vector<std::size_t> seen;
  double least_share;
  bool replaces;
};

class ReplacementOfAOneSidedKeyframe :
  public ::testing::TestWithParam<ReplacementCase>
{
};

/** @brief The ranges of the newest keyframe count, and not the rays of the
 * sensor. So a sensor of the whole turn that starts in an open place follows
 * its path there. A share of 0 lets every scan replace the keyframe. */
TEST_P(ReplacementOfAOneSidedKeyframe, NeedsAShareOfItsRanges)
{
  const ReplacementCase& given = GetParam();
  const std::vector<double> first = scanSeenBy({0, 1, 2, 3});
  const std::vector<double> later = scanSeenBy(given.seen);
  OdometrySettings settings;
  settings.keyframe_seen_share = 0.0;
  settings.keyframe_replacement_share = given.least_share;
  std::vector<double> keyframe;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>& keyframes,
      const Pose& start)
    {
      keyframe = keyframes.front().scan;
      return std::optional<MatchedPose>(start);
    },
    anyScan);

  odometry.process({0.0, first, std::nullopt});
  odometry.process({scan_period_s, later, std::nullopt});
  odometry.process({2.0 * scan_period_s, first, std::nullopt});

  EXPECT_EQ(keyframe, given.replaces ? later : first);
}

INSTANTIATE_TEST_SUITE_P(Scans, ReplacementOfAOneSidedKeyframe,
  ::testing::Values(
  ReplacementCase{{0, 1}, 0.5, true},
  ReplacementCase{{0}, 0.5, false},
  ReplacementCase{{0}, 0.0, true}));

/** @brief When the odometry keeps two keyframes, a scan needs half as many
 * ranges as the newest one has, also when the older one has more. */
TEST(Odometry, NewestOfTwoKeyframesSaysHowManyRangesAScanNeeds)
{
  const std::vector<std::vector<double>> scans{scanSeenBy({0, 1, 2, 3}),
    scanSeenBy({0, 1}), scanSeenBy({0}), scanSeenBy({0})};
  OdometrySettings settings;
  settings.keyframe_count = 2;
  settings.keyframe_seen_share = 0.0;
  settings.keyframe_replacement_share = 0.5;
  std::vector<double> newest;
  Odometry odometry(settings,
    [&](const std::vector<double>&, const std::vector<Keyframe>& keyframes,
      const Pose& start)
    {
      newest = keyframes.front().scan;
      return std::optional<MatchedPose>(start);
    },
    anyScan);

  for (std::size_t i = 0; i < scans.size(); ++i)
  {
    odometry.process(
      {scan_period_s * static_cast<double>(i), scans[i], std::nullopt});
  }

  EXPECT_EQ(newest, scans[2]);
}

/** @brief A sensor of a whole turn that is covered at its first scans waits for
 * one that sees enough, and the path begins there. The expected pose is the
 * true motion since that scan. */
TEST(Odometry, WaitsForAFirstScanThatNothingCovers)
{
  const std::size_t covered_count = 2;
  const std::size_t seen_ray_count = 20;
  const double step_m = 0.08;
  const double tolerance_m = 0.02;
  const Pose first{1.6, 1.8, 0.0};
  const Parameters parameters;
  JointEstimator estimator(parameters, matched_ray_count);
  Odometry odometry =
    odometryWith(shippedSettings(false), estimator, parameters);

  for (std::size_t i = 0; i < covered_count; ++i)
  {
    std::vector<double> scan =
      scanAt(first, irregularRoom(), matched_ray_count);
    std::fill(scan.begin() + seen_ray_count, scan.end(),
      std::numeric_limits<double>::infinity());
    EXPECT_FALSE(odometry.process(
      {scan_period_s * static_cast<double>(i), scan, std::nullopt}));
    EXPECT_EQ(odometry.reasonForNoPose(), NoPose::unfit_first_scan);
  }
  const auto process = [&](std::size_t number, const Pose& motion)
  {
    return odometry.process({scan_period_s * static_cast<double>(number),
      scanAt(compose(first, motion), irregularRoom(), matched_ray_count),
      std::nullopt});
  };

  EXPECT_FALSE(process(covered_count, {}));
  EXPECT_EQ(odometry.reasonForNoPose(), NoPose::first_scan);
  const Pose motion{step_m, 0.0, 0.0};
  const std::optional<Pose> pose = process(covered_count + 1, motion);
  ASSERT_TRUE(pose);
  EXPECT_LE(positionDifference(*pose, motion), tolerance_m);
}

/** @brief The figures of a match follow from its range differences, which are
 * 1, 2, 3 and 4 m and that of a ray without a wall. The median is 3 m and the
 * median distance from it 1 m. The missing ray does not count at all. */
TEST(MatchedPoseOf, TakesFiguresAndMarginsFromTheScan)
{
  const double infinity = std::numeric_limits<double>::infinity();
  const std::vector<double> scan{5.0, 5.0, 5.0, 5.0, 5.0, infinity};
  Estimate estimate{};
  estimate.pose = {0.1, 0.2, 0.3};
  estimate.scan = {6.0, 3.0, 8.0, 1.0, infinity, 5.0};
  Parameters parameters;
  parameters.limit_deviations = 2.0;

  const MatchedPose matched = matchedPoseOf(scan, estimate, true, parameters);

  EXPECT_EQ(matched.pose.x, estimate.pose.x);
  EXPECT_TRUE(matched.starts_outside);
  EXPECT_NEAR(matched.overlap, 0.8, rounding_m);
  EXPECT_NEAR(matched.overlap_margin, 2.0 * std::sqrt(0.8 * 0.2 / 5.0),
    rounding_m);
  EXPECT_NEAR(matched.spread_m, 3.0, rounding_m);
  EXPECT_NEAR(matched.spread_margin_m,
    2.0 * median_to_deviation / std::sqrt(5.0), rounding_m);
}

/** @brief The match from the last pose replaces the one from the motion only
 * when its spread is lower by more than the two margins allow together. Margins
 * of 3 and 4 mm make 5 mm. */
TEST(Odometry, KeepsTheMotionWithinTheMarginsOfTheSpreads)
{
  for (const OdometrySettings& settings : motion_settings)
  {
    for (const bool is_beyond : {true, false})
    {
      SCOPED_TRACE(is_beyond);
      MatchedPose first = matchedAt(0.2, 0.020, true);
      first.spread_margin_m = 0.003;
      MatchedPose second =
        matchedAt(0.12, is_beyond ? 0.0149 : 0.0151, false);
      second.spread_margin_m = 0.004;

      const ThirdScan third = thirdScanWith(settings, {first, second});

      expectBothStarts(third);
      EXPECT_EQ(third.kept_second_match, is_beyond);
    }
  }
}

/** @brief The rays that count in the match from the motion and in the one from
 * the last pose, of 360 rays, and whether the second match is kept. The limit
 * on the difference is 4 deviations of the two shares, which is 0.14 or about
 * 50 rays near a third of them. */
struct CountCase
{
  std::size_t first;
  std::size_t second;
  bool keeps_second;
};

class ChoiceByCount : public ::testing::TestWithParam<CountCase>
{
};

/** @brief When fewer than half of the rays count in both matches, the second is
 * kept only when its overlap is higher by more than chance gives. A match in
 * which half of the rays count beats one in which fewer do. */
TEST_P(ChoiceByCount, FollowsTheOverlapBelowHalfOfTheRays)
{
  const std::size_t ray_count = 360;
  const std::vector<double> scan(ray_count, 1.0);
  const auto matchWith = [&](std::size_t counted, double x_m, bool outside)
  {
    Estimate estimate{};
    estimate.pose = {x_m, 0.0, 0.0};
    estimate.scan.assign(ray_count, std::numeric_limits<double>::infinity());
    std::fill_n(estimate.scan.begin(), counted, 1.0);
    return matchedPoseOf(scan, estimate, outside, Parameters{});
  };
  for (const OdometrySettings& settings : motion_settings)
  {
    const ThirdScan third = thirdScanWith(settings,
      {matchWith(GetParam().first, 0.2, true),
        matchWith(GetParam().second, 0.12, false)});

    expectBothStarts(third);
    EXPECT_EQ(third.kept_second_match, GetParam().keeps_second);
  }
}

INSTANTIATE_TEST_SUITE_P(Counts, ChoiceByCount, ::testing::Values(
  CountCase{1, 120, true},
  CountCase{120, 1, false},
  CountCase{119, 120, false},
  CountCase{110, 130, false},
  CountCase{170, 190, true},
  CountCase{190, 170, false}));

}  // namespace
}  // namespace chord_localisation::test
