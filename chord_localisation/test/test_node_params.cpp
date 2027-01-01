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

/**
 * @brief What the node refuses to start with, and what it starts with anyway.
 * @details
 * The refusals that can be decided before any message arrives are decided in
 * the constructor, so the node either comes up usable or does not come up. This
 * file constructs the node directly with parameter overrides rather than
 * launching it, which is what makes each case one line of setup and its
 * outcome a thrown exception rather than a log line somebody has to read.
 * **The load bearing property here is that only the running mode's settings are
 * read.** One configuration file is meant to serve both modes, so it will
 * always carry settings for the mode that is not running, and those must not be
 * able to stop the node.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "chord_localisation/chord_localisation_interface.hpp"

namespace
{
using chord_localisation::Interface;

/** @brief The least number of rays that the default schedule allows. */
constexpr int least_rays = 130;
/** @brief The most rays to a turn that the library matches. */
constexpr int most_rays = 300000;

rclcpp::NodeOptions optionsWith(
  const std::vector<rclcpp::Parameter>& overrides)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  return options;
}

rclcpp::NodeOptions inOdometryModeWith(
  const std::vector<rclcpp::Parameter>& overrides)
{
  std::vector<rclcpp::Parameter> all{rclcpp::Parameter("mode", "odometry")};
  all.insert(all.end(), overrides.begin(), overrides.end());
  return optionsWith(all);
}

rclcpp::NodeOptions inAmeliorationModeWith(
  const std::vector<rclcpp::Parameter>& overrides)
{
  std::vector<rclcpp::Parameter> all{rclcpp::Parameter("mode", "amelioration")};
  all.insert(all.end(), overrides.begin(), overrides.end());
  return optionsWith(all);
}

/**
 * @brief Makes a node and destroys it a moment later.
 *
 * A node that reads the transform tree starts a thread for it. With `tf2_ros`
 * 0.45.10 the node hangs when it is destroyed before that thread runs, which
 * only a test does.
 */
void startAndStop(const rclcpp::NodeOptions& options)
{
  const Interface node{options};
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

}

/** @brief A node with no mode is refused. */
TEST(NodeParameters, AnAbsentModeIsRefused)
{
  EXPECT_THROW(Interface{optionsWith({})}, std::invalid_argument);
}

/** @brief A mode with another name is refused. */
TEST(NodeParameters, AnUnrecognisedModeIsRefused)
{
  EXPECT_THROW(
    Interface{optionsWith({rclcpp::Parameter("mode", "localisation")})},
    std::invalid_argument);
}

/** @brief A node starts in either mode with nothing else set. */
TEST(NodeParameters, EitherModeStartsFromItsDefaults)
{
  EXPECT_NO_THROW(startAndStop(inOdometryModeWith({})));
  EXPECT_NO_THROW(startAndStop(inAmeliorationModeWith({})));
}

/** @brief Values that the other mode would refuse do not stop the node. */
TEST(NodeParameters, TheIdleModesSettingsCannotStopTheNode)
{
  EXPECT_NO_THROW(startAndStop(inOdometryModeWith({
        rclcpp::Parameter("covariance_source", "nonsense"),
        rclcpp::Parameter("occupancy_threshold", 900),
        rclcpp::Parameter("tf_lookup_timeout", -1.0),
        rclcpp::Parameter("map_topic", ""),
        rclcpp::Parameter("robot_frame_id", "/leading_slash")})));

  EXPECT_NO_THROW(startAndStop(inAmeliorationModeWith({
        rclcpp::Parameter("jump_edges", "nonsense"),
        rclcpp::Parameter("keyframe_distance", -1.0),
        rclcpp::Parameter("lo_topic", ""),
        rclcpp::Parameter("path_estimate_topic", ""),
        rclcpp::Parameter("initial_pose_topic", "")})));
}

/** @brief A threshold below 0 or above 100 is refused. */
TEST(NodeParameters, AnOccupancyThresholdOutsideAPercentageIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("occupancy_threshold", 101)})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("occupancy_threshold", -1)})},
    std::invalid_argument);
}

/** @brief The source is `estimate` or `match`, and any other is refused. */
TEST(NodeParameters, AnUnrecognisedCovarianceSourceIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("covariance_source", "guess")})},
    std::invalid_argument);

  for (const std::string source : {"estimate", "match"})
  {
    EXPECT_NO_THROW(
      startAndStop(inAmeliorationModeWith({
          rclcpp::Parameter("covariance_source", source)}))) << source;
  }
}

/** @brief The treatment is `unseen` or `walls`, and any other is refused. */
TEST(NodeParameters, AnUnrecognisedTreatmentOfJumpsIsRefused)
{
  EXPECT_THROW(
    Interface{inOdometryModeWith({
        rclcpp::Parameter("jump_edges", "seen")})},
    std::invalid_argument);

  for (const std::string treatment : {"unseen", "walls"})
  {
    EXPECT_NO_THROW(
      startAndStop(inOdometryModeWith({
          rclcpp::Parameter("jump_edges", treatment)}))) << treatment;
  }
}

/** @brief A timeout below zero is refused, and zero is not. */
TEST(NodeParameters, ANegativeTransformTimeoutIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("tf_lookup_timeout", -0.1)})},
    std::invalid_argument);

  EXPECT_NO_THROW(
    startAndStop(inAmeliorationModeWith({
        rclcpp::Parameter("tf_lookup_timeout", 0.0)})));
}

/** @brief A topic that a mode needs is refused when it is empty. */
TEST(NodeParameters, AnEmptyRequiredTopicIsRefused)
{
  EXPECT_THROW(
    Interface{inOdometryModeWith({rclcpp::Parameter("lo_topic", "")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({rclcpp::Parameter("map_topic", "")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("pose_estimate_input_topic", "")})},
    std::invalid_argument);
}

/** @brief A name that no topic can have is refused at start for every topic of
 * a mode, also for one that the node only reads later. The refusal names the
 * parameter, whether the name holds a wrong character or a substitution that
 * does not exist. */
TEST(NodeParameters, AnUnusableTopicNameIsRefused)
{
  const auto expectRefusal = [](const auto& inMode, const std::string& name)
  {
    for (const std::string unusable : {"bad-topic", "{nope}/x"})
    {
      try
      {
        const Interface node{inMode({rclcpp::Parameter(name, unusable)})};
        ADD_FAILURE() << name << " was accepted as " << unusable;
      }
      catch (const std::exception& refusal)
      {
        EXPECT_NE(std::string(refusal.what()).find(name), std::string::npos)
          << refusal.what();
      }
    }
  };
  for (const std::string name :
    {"scan_topic", "initial_pose_topic", "pose_estimate_topic",
      "path_estimate_topic", "lo_topic"})
  {
    expectRefusal(inOdometryModeWith, name);
  }
  for (const std::string name :
    {"scan_topic", "map_topic", "pose_estimate_input_topic",
      "pose_estimate_topic", "map_scan_topic"})
  {
    expectRefusal(inAmeliorationModeWith, name);
  }
}

/** @brief A queue of a negative depth, and a reliability with another name, are
 * refused in both modes. */
TEST(NodeParameters, AnUnusableQualityOfServiceIsRefusedInBothModes)
{
  for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
  {
    EXPECT_THROW(
      Interface{inMode({rclcpp::Parameter("scan_qos_depth", -1)})},
      std::invalid_argument);
    EXPECT_THROW(
      Interface{inMode({
          rclcpp::Parameter("scan_qos_reliability", "sometimes")})},
      std::invalid_argument);
    EXPECT_NO_THROW(
      startAndStop(inMode({
          rclcpp::Parameter("scan_qos_reliability", "best_effort")})));
  }
}

/** @brief A node starts with no topic for the cast from the map. */
TEST(NodeParameters, AnEmptyMapScanTopicMeansNoMapScan)
{
  EXPECT_NO_THROW(
    startAndStop(inAmeliorationModeWith({
        rclcpp::Parameter("map_scan_topic", "")})));
}

/** @brief A frame that begins with a slash, or is empty, is refused. */
TEST(NodeParameters, AFrameNameBeginningWithASlashIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("robot_frame_id", "/base_footprint")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("odom_frame_id", "/odom")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("estimate_frame_id", "")})},
    std::invalid_argument);
}

/** @brief A size below the least that the schedule allows is refused in both
 * modes. 0 asks for the size of the scan. */
TEST(NodeParameters, ASizeBelowTheLeastOfTheScheduleIsRefusedInBothModes)
{
  for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
  {
    EXPECT_THROW(
      Interface{inMode({rclcpp::Parameter("size_scan", least_rays - 1)})},
      std::invalid_argument);
    EXPECT_NO_THROW(
      startAndStop(inMode({rclcpp::Parameter("size_scan", least_rays)})));
    EXPECT_NO_THROW(
      startAndStop(inMode({rclcpp::Parameter("size_scan", 0)})));
  }
}

/** @brief A size above the most that the library matches is refused in both
 * modes. */
TEST(NodeParameters, ASizeAboveTheMostOfTheLibraryIsRefusedInBothModes)
{
  for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
  {
    EXPECT_THROW(
      Interface{inMode({rclcpp::Parameter("size_scan", most_rays + 1)})},
      std::invalid_argument);
    EXPECT_NO_THROW(
      startAndStop(inMode({rclcpp::Parameter("size_scan", most_rays)})));
  }
}

/** @brief The least size follows the schedule. A schedule that ends at
 * harmonic 32 allows 66 rays. */
TEST(NodeParameters, AShorterScheduleAllowsASmallerSize)
{
  const std::vector<std::int64_t> schedule{8, 16, 32};

  EXPECT_NO_THROW(
    startAndStop(inOdometryModeWith({
        rclcpp::Parameter("schedule", schedule),
        rclcpp::Parameter("size_scan", 66)})));
  EXPECT_THROW(
    Interface{inOdometryModeWith({
        rclcpp::Parameter("schedule", schedule),
        rclcpp::Parameter("size_scan", 65)})},
    std::invalid_argument);
}

/** @brief A bound on the estimate below zero is refused in both modes. */
TEST(NodeParameters, ANegativeBoundIsRefusedInBothModes)
{
  for (const std::string name : {"xy_bound", "t_bound"})
  {
    for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
    {
      EXPECT_THROW(
        Interface{inMode({rclcpp::Parameter(name, -0.1)})},
        std::invalid_argument) << name;
    }
  }
}

/** @brief A keyframe threshold or a motion limit below zero is refused in
 * odometry mode. */
TEST(NodeParameters, ANegativeThresholdOrLimitIsRefused)
{
  for (const std::string name :
    {"keyframe_distance", "keyframe_angle", "keyframe_overlap",
      "keyframe_seen_share", "keyframe_replacement_share", "max_speed",
      "max_turn_rate"})
  {
    EXPECT_THROW(
      Interface{inOdometryModeWith({rclcpp::Parameter(name, -0.1)})},
      std::invalid_argument) << name;
  }
}

/** @brief A share of the rays above 1 is refused in odometry mode, and 1 is
 * not. */
TEST(NodeParameters, AShareAboveOneIsRefused)
{
  for (const std::string name : {"keyframe_overlap", "keyframe_seen_share",
      "keyframe_replacement_share"})
  {
    EXPECT_THROW(
      Interface{inOdometryModeWith({rclcpp::Parameter(name, 1.1)})},
      std::invalid_argument) << name;
    EXPECT_NO_THROW(
      startAndStop(inOdometryModeWith({rclcpp::Parameter(name, 1.0)})))
      << name;
  }
}

/** @brief A noise below zero is refused in the modes that read it. Only
 * amelioration mode reads that of the map. */
TEST(NodeParameters, ANegativeNoiseIsRefused)
{
  for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
  {
    EXPECT_THROW(
      Interface{inMode({rclcpp::Parameter("range_noise", -0.01)})},
      std::invalid_argument);
  }

  const rclcpp::Parameter map_noise("map_noise", -0.01);
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({map_noise})}, std::invalid_argument);
  EXPECT_NO_THROW(startAndStop(inOdometryModeWith({map_noise})));
}

/** @brief A setting of the estimate below its least value is refused in both
 * modes. The damping is multiplied and divided by two of them, so those two are
 * above zero. */
TEST(NodeParameters, ASettingOfTheEstimateBelowItsLeastValueIsRefused)
{
  std::vector<rclcpp::Parameter> refused{
    rclcpp::Parameter("damping_up", 0.0),
    rclcpp::Parameter("damping_down", 0.0)};
  for (const std::string name :
    {"damping_start", "ridge", "step_epsilon_xy", "step_epsilon_heading",
      "limit_deviations", "widest_bridge", "last_stage_tolerance",
      "acceptance_deviations", "acceptance_offset"})
  {
    refused.emplace_back(name, -0.1);
  }
  for (const std::string name :
    {"steps_per_stage", "damping_tries", "far_rays_below_harmonic",
      "bridges_below_harmonic", "last_stage_steps", "last_stage_tries",
      "max_recoveries"})
  {
    refused.emplace_back(name, -1);
  }

  for (const rclcpp::Parameter& parameter : refused)
  {
    for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
    {
      EXPECT_THROW(Interface{inMode({parameter})}, std::invalid_argument)
        << parameter.get_name();
    }
  }
}

/** @brief A harmonic that needs more rays than the most that the library
 * matches is refused, up to the largest number that a parameter holds. */
TEST(NodeParameters, AHarmonicThatNeedsTooManyRaysIsRefused)
{
  const std::int64_t highest = most_rays / 2 - 1;
  for (const std::int64_t harmonic :
    {highest + 1, std::numeric_limits<std::int64_t>::max()})
  {
    for (const auto& inMode : {inOdometryModeWith, inAmeliorationModeWith})
    {
      EXPECT_THROW(
        Interface{inMode({rclcpp::Parameter("schedule",
            std::vector<std::int64_t>{8, harmonic})})},
        std::invalid_argument) << harmonic;
    }
  }
  EXPECT_NO_THROW(
    startAndStop(inOdometryModeWith({rclcpp::Parameter("schedule",
        std::vector<std::int64_t>{8, highest})})));
}

/** @brief A schedule with no stage, or with a stage that has no harmonic above
 * 0, is refused. */
TEST(NodeParameters, AScheduleWithoutAHarmonicIsRefused)
{
  for (const std::vector<std::int64_t>& schedule :
    std::vector<std::vector<std::int64_t>>{{}, {0}, {8, -16}})
  {
    EXPECT_THROW(
      Interface{inOdometryModeWith({
          rclcpp::Parameter("schedule", schedule)})},
      std::invalid_argument) << schedule.size() << " stages";
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
