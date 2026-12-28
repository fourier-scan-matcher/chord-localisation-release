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

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "chord_localisation/odometry.hpp"
#include "chord_localisation/geometry.hpp"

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

/** @brief Returns a scan whose only range is its number, by which a matcher
 * can tell the scans apart. */
std::vector<double> numberedScan(std::size_t number)
{
  return {static_cast<double>(number)};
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
      return matches[static_cast<std::size_t>(scan.front())];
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

}  // namespace
}  // namespace chord_localisation::test
