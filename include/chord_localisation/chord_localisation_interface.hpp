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

#ifndef CHORD_LOCALISATION_CHORD_LOCALISATION_INTERFACE_HPP
#define CHORD_LOCALISATION_CHORD_LOCALISATION_INTERFACE_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"
#include "chord_localisation/odometry.hpp"
#include "chord_localisation/scan_layout.hpp"

namespace chord_localisation
{

/**
 * @brief Which of the two things this node does.
 *
 * One node, two modes, chosen once at start-up and never afterwards. Only the
 * topics, services and state that the chosen mode uses are created. So what the
 * node offers is exactly what the mode means, and nothing of the other mode is
 * there to be called by mistake.
 */
enum class Mode
{
  amelioration,
  odometry
};

/** @brief Returns the mode with a name, or nothing when the name is neither
 * `"odometry"` nor `"amelioration"`. */
std::optional<Mode> modeFromName(const std::string& name);

/** @brief Returns the name of a mode, for a log line or a message. */
std::string_view nameOfMode(Mode mode);

/**
 * @brief Everything about this node that is a ROS concern.
 *
 * It owns the parameters, the topics, the services and the transforms, and
 * leaves every computation to the matching library.
 *
 * The node is made for a multi-threaded executor. The callbacks of the topics
 * share one group, so they run one after the other. The services have a group
 * of their own that allows several calls at once, so a call does not wait for a
 * scan to be matched before it starts. A mutex guards the matcher and what a
 * match updates. A second one guards the messages that amelioration mode holds,
 * and neither is taken while the other is held. A third one lets one call at a
 * time wait for an initial pose, and nothing else waits for it.
 */
class Interface : public rclcpp::Node
{
  public:

  /**
   * @param[in] options The options of the node, whose parameter overrides are
   * its settings.
   * @throws std::invalid_argument when a setting of the chosen mode has a value
   * that it cannot have, or when there is no mode.
   */
  explicit Interface(
    const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  private:

  /** @brief What became of one estimate. */
  struct Correction;

  /** @brief What one matched scan of odometry mode yields. */
  struct MatchResult;

  /** @brief A match against the keyframe, with the pose at which it started and
   * its result as the odometry takes it. The poses are in the frame of the
   * keyframe. */
  struct StartedMatch
  {
    Pose start;
    std::optional<Estimate> estimate;
    std::optional<MatchedPose> matched;
  };

  void clearTrajectory(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void correctOnce(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  /**
   * @brief Makes one correction, from the estimate given and whatever else is
   * held, and publishes it.
   *
   * The subscription to the estimates and the service that corrects once both
   * go through it, so the two cannot disagree about what a correction is.
   */
  Correction correctFrom(
    const geometry_msgs::msg::PoseWithCovarianceStamped& estimate);

  void declareParameters();

  void estimateCallback(
    geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr estimate);

  /** @brief Returns the estimator for a number of rays, and makes it when the
   * one at hand is for another number. The caller holds `matcher_mutex_`. */
  JointEstimator& estimatorFor(std::size_t ray_count);

  /** @brief Returns whether the result of a match fails the acceptance test. A
   * match without the noise of the ranges has no test, so it cannot fail. */
  bool failsAcceptance(const Estimate& estimate) const;

  void mapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);

  /** @brief Matches a whole-turn scan against a reference, from an initial
   * pose. The caller holds `matcher_mutex_`. */
  std::optional<Estimate> match(const std::vector<double>& scan,
    const Reference& reference, const Pose& initial);

  /**
   * @brief Returns the motion of the sensor between two times by the wheel
   * odometry, in the frame of the sensor at the first one and in the plane that
   * it sees.
   *
   * It returns nothing, after a warning with the consequence, when the
   * transform tree cannot place the sensor at both times.
   */
  std::optional<Pose> motionOfSensor(const std::string& sensor_frame_id,
    const tf2::TimePoint& from, const tf2::TimePoint& to,
    const std::string& consequence);

  /** @brief Returns the motion of the sensor from the stamp of a scan to that
   * of an estimate, as `motionOfSensor` does. Without wheel odometry it warns
   * and returns no motion. When the stamps are equal it looks nothing up. */
  Pose motionToEstimate(const sensor_msgs::msg::LaserScan& scan,
    const rclcpp::Time& stamp);

  void publishCorrectedPose(
    const geometry_msgs::msg::PoseWithCovarianceStamped& estimate,
    const Pose& corrected_base,
    const std::optional<Eigen::Matrix3d>& covariance);

  void publishCorrectionTransforms(const Pose& estimated_base,
    const Pose& corrected_base, const rclcpp::Time& stamp);

  /**
   * @brief Publishes a cast into the map from the corrected sensor, in the
   * frame of the scan and along its rays, for laying over the scan.
   *
   * The cast lies over the scan ray for ray when a whole turn is a whole number
   * of the spacings between the rays of the scan. Otherwise a ray of the cast
   * points up to half a spacing beside that of the scan. The cast is taken
   * from one pose. For a sensor that moves, the two therefore differ by the
   * motion during the scan.
   *
   * @param[in] real_scan   The scan as it came.
   * @param[in] sensor_scan The same scan with its angles as seen from above.
   * @param[in] corrected_sensor The pose of the sensor in the map.
   * @param[in] map         The map to cast into.
   * @param[in] stamp       The stamp of the message.
   */
  void publishMapScan(const sensor_msgs::msg::LaserScan& real_scan,
    const SensorScan& sensor_scan, const Pose& corrected_sensor,
    const Reference& map, const rclcpp::Time& stamp);

  /**
   * @brief Publishes the motion since the last scan that was not refused.
   *
   * The covariance of the message is that of the latest match, which is a match
   * against the keyframe. It is not the covariance of the difference between
   * two matches, although the motion is such a difference.
   *
   * @param[in] result          The motion, with its covariance.
   * @param[in] sensor_frame_id The frame that the scan names. It is the child
   * frame of the message, so whoever reads the message can carry the velocity
   * to the robot through the tree of the robot.
   * @param[in] stamp           The stamp of the scan.
   * @param[in] interval        The time since `previous_sensor_time_`, in
   * seconds. The velocity is the motion over this time.
   */
  void publishOdometry(const MatchResult& result,
    const std::string& sensor_frame_id, const rclcpp::Time& stamp,
    double interval);
  void publishPath(const MatchResult& result, const rclcpp::Time& stamp);
  void publishPose(const MatchResult& result, const rclcpp::Time& stamp);
  void publishTransform(const MatchResult& result, const rclcpp::Time& stamp);

  /** @brief Returns the value of an integer parameter that counts something,
   * and refuses to start on a negative one. */
  std::size_t readCount(const std::string& name) const;

  /** @brief Returns the settings of the estimate for a mode. The parameters of
   * the other mode are not read. */
  Parameters readEstimateSettings(Mode mode) const;

  /** @brief Returns the frame that a parameter names, and refuses to start on
   * an empty name and on one that begins with a slash. */
  std::string readFrame(const std::string& name) const;

  Mode readMode() const;

  /** @brief Returns the value of a parameter, and refuses to start when it is
   * negative or not finite. */
  double readNotNegative(const std::string& name) const;

  OdometrySettings readOdometrySettings() const;

  /** @brief Returns the value of a parameter, and refuses to start when it is
   * not above zero or not finite. */
  double readPositive(const std::string& name) const;

  std::vector<std::size_t> readSchedule() const;

  /** @brief Returns the quality of service of the subscription to the scans,
   * and refuses to start on a reliability with another name. */
  rclcpp::QoS readScanQos() const;

  /** @brief Returns the value of a parameter, and refuses to start when it is
   * below 0, above 1 or not finite. */
  double readShare(const std::string& name) const;

  /** @brief Returns the number of rays that a scan is matched at, or 0 for that
   * of the scan itself. It refuses to start on another value below the least
   * number that the schedule allows or above the most that the library
   * matches. */
  std::size_t readSizeOfScan() const;

  /** @brief Returns the topic that a parameter names, and refuses to start on
   * an empty name and on one that no topic can have. */
  std::string readTopic(const std::string& name) const;

  /** @brief Says which setting stops the node, and throws
   * `std::invalid_argument`. */
  [[noreturn]] void refuse(const std::string& problem) const;

  void scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);

  /**
   * @brief Returns the pose of the sensor in the frame of the wheel odometry at
   * a time, in the plane that the sensor sees.
   *
   * It returns nothing, after a warning at most every ten seconds, when the
   * transform tree cannot give the pose within the lookup timeout. While the
   * tree holds no route between the two frames at its newest time, the lookup
   * does not wait.
   *
   * @param[in] sensor_frame_id The frame that the scan names.
   * @param[in] time            The time to look up. For the time zero it
   * returns nothing, because `tf2` takes that for the newest time.
   * @param[in] consequence     What the node does without that pose, for the
   * warning.
   */
  std::optional<Pose> sensorInWheelOdometry(
    const std::string& sensor_frame_id, const tf2::TimePoint& time,
    const std::string& consequence);

  /** @brief Waits for one message on the topic of the initial pose, and takes
   * its pose as the accumulated one. Only one call waits at a time. */
  void setInitialPose(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void setUpAmelioration();
  void setUpOdometry();

  /** @brief Makes the node process what comes in. The odometry then no longer
   * counts on the motion from before the node was stopped. */
  void start(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  /** @brief Makes the node ignore what comes in. Nothing is published any more
   * when the call answers. */
  void stop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  /**
   * @brief Returns the velocity of the sensor from the first ray of a scan to
   * the last, by the wheel odometry, in the frame of the sensor and in the
   * plane that it sees.
   *
   * It returns nothing when the time between two rays is 0, and then looks
   * nothing up. It also returns nothing, after a warning, when the transform
   * tree cannot place the sensor at both rays.
   */
  std::optional<Pose> velocityDuring(const sensor_msgs::msg::LaserScan& scan,
    double time_increment_s);

  /** @brief Warns that a published pose lies on the bounds of its match, when
   * there is a remark that says so. */
  void warnOfBound(const std::string& remark);

  /** @brief Warns that a scan of odometry mode got no pose, and why. */
  void warnOfNoPose(NoPose reason);

  /** @brief Warns that a match had to start again, or that its published result
   * fails the acceptance test. */
  void warnOfRestarts(const Estimate& estimate);

  Mode mode_{Mode::odometry};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
    scan_subscription_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;

  rclcpp::CallbackGroup::SharedPtr service_group_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;

  std::string global_frame_id_;

  /** @brief Start and stop write it and callbacks read it on other threads. */
  std::atomic<bool> locked_{true};

  Parameters estimate_settings_;

  /** @brief The deviation of the noise on a range difference, in metres. A
   * match without it has no acceptance test. */
  std::optional<double> range_difference_m_;

  /**
   * @brief Held while a scan is matched and its result is published, and while
   * a service clears the trajectory or sets the initial pose.
   *
   * It guards the estimator, the engine and everything that a match updates.
   * Whoever takes it for a match reads `locked_` again, and a stop takes it
   * once before it answers.
   */
  std::mutex matcher_mutex_;

  /** @brief The estimator for the last number of rays that was matched. */
  std::unique_ptr<JointEstimator> estimator_;
  std::size_t estimator_ray_count_{};

  /** @brief It draws the poses of the restarts. */
  std::mt19937_64 restart_engine_;

  /** @brief The number of rays that a scan is matched at. With 0, the first
   * keyframe settles it in odometry mode, and every correction settles its own
   * in amelioration mode. */
  std::size_t size_scan_{};

  /** @brief Whether a scan is corrected for the motion of the sensor during its
   * turn, and a corrected pose is carried from the stamp of the scan to that of
   * the estimate. */
  bool corrects_sweep_{};

  std::unique_ptr<Odometry> odometry_;
  bool start_from_wheel_odometry_{};

  /** @brief The matches of the latest scan, in the order in which they were
   * made. */
  std::vector<StartedMatch> scan_matches_;

  /** @brief The pose of the sensor at the last scan that was not refused, in
   * the frame in which `odometry_` gives its poses. */
  Pose previous_sensor_{};
  Pose accumulated_{};

  /** @brief The stamp of the last scan that was matched, refused or not. */
  std::optional<rclcpp::Time> previous_stamp_;
  /** @brief The time of `previous_sensor_`. It is the stamp of that scan. When
   * no motion leads back to that stamp, it is the middle of the scan. That is
   * so for the first scan, and for one whose stamp is not later than the last
   * one. It goes back from the middle to the stamp when the next scan is
   * matched without its ray times. */
  rclcpp::Time previous_sensor_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
    pose_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_trajectory_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr set_initial_pose_service_;

  nav_msgs::msg::Path path_;

  /** @brief Held by the call that waits for an initial pose. */
  std::mutex initial_pose_mutex_;
  /** @brief The group of the subscription of that call. No executor serves it,
   * because the call itself takes the message. */
  rclcpp::CallbackGroup::SharedPtr initial_pose_group_;
  std::string initial_pose_topic_;
  /** @brief The child of the transform that the node publishes in
   * `lo_frame_id_`. The frame of the sensor itself is that of each scan. */
  std::string base_frame_id_;
  std::string lo_frame_id_;
  std::string odom_frame_id_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
    map_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    estimate_subscription_;

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    corrected_pose_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr
    map_scan_publisher_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr correct_once_service_;

  /** @brief Whether a corrected pose carries the covariance of its match, and
   * not that of the incoming estimate. */
  bool publishes_match_covariance_{};
  std::int8_t occupancy_threshold_{};

  std::string correction_frame_id_;
  std::string estimate_frame_id_;
  std::string robot_frame_id_;

  rclcpp::Time previous_estimate_stamp_{0, 0, RCL_ROS_TIME};

  /** @brief It guards the three messages that amelioration mode holds. */
  std::mutex held_mutex_;
  std::shared_ptr<const Reference> map_;
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr
    latest_estimate_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;

  rclcpp::Duration transform_timeout_{0, 0};
  std::unique_ptr<tf2_ros::Buffer> transform_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
};

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_CHORD_LOCALISATION_INTERFACE_HPP
