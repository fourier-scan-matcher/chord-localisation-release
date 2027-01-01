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

#include "chord_localisation/chord_localisation_interface.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <functional>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/exceptions.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "chord_localisation/occupancy_grid.hpp"

namespace chord_localisation
{

namespace
{

/** @brief The time between two warnings about the same thing, in
 * milliseconds. */
constexpr int slow_interval_ms = 10000;

constexpr double milliseconds_per_second = 1000.0;

/** @brief The least squared length of a quaternion that gives a rotation. */
constexpr double least_squared_norm = 1e-9;

/** @brief How far rounding may move a result off the bound that it was put on,
 * in metres or in radians. The matcher puts a coordinate on the bound itself,
 * so nothing but rounding lies between the two. For coordinates of up to
 * 1000 km that is less than this. */
constexpr double rounding_at_bound = 1e-9;

/** @brief The size of the covariance of a pose in a message, and the rows of it
 * that hold x, y and yaw. */
constexpr std::size_t covariance_size = 6;
constexpr std::array<std::size_t, 3> planar_rows{0, 1, 5};

/** @brief The greatest occupancy of a cell, in percent. */
constexpr std::int64_t greatest_occupancy = 100;

/** @brief The rays that one period of a harmonic needs. */
constexpr std::size_t rays_per_period = 2;

/** @brief The greatest size of the first angle of a scan, in radians, which is
 * two whole turns. A single precision angle far beyond that no longer tells one
 * ray from the next. */
constexpr double greatest_first_angle_rad = 4.0 * std::numbers::pi;

using Clock = std::chrono::steady_clock;

double secondsSince(const Clock::time_point& start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}

/** @brief Returns the pose of the origin of a frame in the frame of a pose. */
Pose inverseOf(const Pose& pose)
{
  return between(pose, Pose{});
}

/** @brief Returns the pose, on the sensor, of the laid-out scan of the matcher,
 * which is turned against the sensor. */
Pose poseOnSensor(const WholeTurnScan& laid_out)
{
  return {0.0, 0.0, laid_out.turn_rad};
}

/** @brief Returns the least number of rays at which a schedule can be
 * matched. */
std::size_t leastRayCount(const std::vector<std::size_t>& schedule)
{
  return rays_per_period * (std::ranges::max(schedule) + 1);
}

/** @brief Returns the covariance that stands in for that of a match without
 * one, which has the squares of the bounds on its diagonal. */
Eigen::Matrix3d covarianceOfBounds(const Parameters& settings)
{
  const Eigen::Vector3d bounds(settings.bound_xy_m, settings.bound_xy_m,
    settings.bound_heading_rad);
  return bounds.cwiseAbs2().asDiagonal();
}

/** @brief Returns whether a result lies on a bound, from its distance to the
 * start of its match. A bound of 0 is there to hold the result at the start, so
 * no result counts as lying on it. */
bool isOnBound(double distance, double bound)
{
  return bound > 0.0 && distance >= bound - rounding_at_bound;
}

/**
 * @brief Returns what there is to say about a result that lies on the bounds
 * around the start of its match, or an empty string when it lies within them.
 *
 * @details The matcher cuts every step at the bounds, so a result lies on one
 * when a step led beyond it. That happens when the true pose is out of reach.
 * It also happens when the true pose is within reach, and noise or an error of
 * the map moves the pose that fits best beyond the bound. A match whose true
 * pose is out of reach can also stop at a wrong pose within the bounds. So a
 * remark says that the pose may be wrong, and no remark does not say that it is
 * right.
 */
std::string boundRemarkOf(const Pose& start, const Pose& result,
  const Parameters& settings)
{
  const double shift_m = std::max(std::abs(result.x - start.x),
    std::abs(result.y - start.y));
  const double turn_rad = std::abs(wrapAngle(result.heading - start.heading));
  const bool is_shifted_most = isOnBound(shift_m, settings.bound_xy_m);
  const bool is_turned_most = isOnBound(turn_rad, settings.bound_heading_rad);
  if (!is_shifted_most && !is_turned_most)
  {
    return {};
  }
  return std::format("lies on the bound around the start of its match ({}{}{}),"
    " so the match was cut there and the pose may be wrong",
    is_shifted_most ? "xy_bound" : "",
    is_shifted_most && is_turned_most ? ", " : "",
    is_turned_most ? "t_bound" : "");
}

/** @brief Returns the covariance of a pose along axes that are turned by an
 * angle, from the covariance along the axes before the turn. A positive angle
 * says that the old axes lie counter-clockwise from the new ones. */
Eigen::Matrix3d turnedCovariance(const Eigen::Matrix3d& covariance,
  double angle)
{
  Eigen::Matrix3d turn = Eigen::Matrix3d::Identity();
  turn.topLeftCorner<2, 2>() = Eigen::Rotation2Dd(angle).toRotationMatrix();
  return turn * covariance * turn.transpose();
}

/**
 * @brief Returns the covariance of the pose of one frame of a rigid body, from
 * the covariance of the pose of another frame of the same body.
 *
 * @details A turn of the body by a small angle moves the wanted frame sideways
 * by that angle times its distance from the known one. The Jacobian therefore
 * holds that lever arm in the column of the heading.
 */
Eigen::Matrix3d carriedCovariance(const Eigen::Matrix3d& covariance,
  const Pose& known, const Pose& wanted)
{
  Eigen::Matrix3d jacobian = Eigen::Matrix3d::Identity();
  jacobian(0, 2) = -(wanted.y - known.y);
  jacobian(1, 2) = wanted.x - known.x;
  return jacobian * covariance * jacobian.transpose();
}

/** @brief Returns the covariance of a pose of a message, from one in x, y and
 * heading. */
std::array<double, covariance_size * covariance_size> retypeCovariance(
  const Eigen::Matrix3d& covariance)
{
  std::array<double, covariance_size * covariance_size> message{};
  for (std::size_t row = 0; row < planar_rows.size(); ++row)
  {
    for (std::size_t column = 0; column < planar_rows.size(); ++column)
    {
      message[planar_rows[row] * covariance_size + planar_rows[column]] =
        covariance(static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(column));
    }
  }
  return message;
}

geometry_msgs::msg::Quaternion orientationOf(double heading)
{
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, heading);
  return tf2::toMsg(quaternion);
}

geometry_msgs::msg::Pose retypePose(const Pose& pose)
{
  geometry_msgs::msg::Pose message;
  message.position.x = pose.x;
  message.position.y = pose.y;
  message.orientation = orientationOf(pose.heading);
  return message;
}

geometry_msgs::msg::TransformStamped retypeTransform(const std::string& parent,
  const std::string& child, const Pose& pose, const rclcpp::Time& stamp)
{
  geometry_msgs::msg::TransformStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  message.transform.translation.x = pose.x;
  message.transform.translation.y = pose.y;
  message.transform.rotation = orientationOf(pose.heading);
  return message;
}

/**
 * @brief Returns whether a rotation turns the z axis of its frame to point
 * down.
 *
 * @details A sensor mounted upside down, rolled half a turn about its forward
 * axis, has its z axis down. Seen from above, its rays run clockwise where
 * those of an upright sensor run counter-clockwise. Its x axis points the same
 * way as that of an upright sensor, so the heading that `yawOf` reads from it
 * is right, and the heading alone cannot tell the two mountings apart.
 */
bool isUpsideDown(const geometry_msgs::msg::Quaternion& orientation)
{
  const tf2::Matrix3x3 rotation(tf2::Quaternion(
    orientation.x, orientation.y, orientation.z, orientation.w));
  return rotation.getColumn(2).z() < 0.0;
}

/** @brief Returns the heading that an orientation gives, or nothing when it is
 * not finite or has no length to be normalised by. */
std::optional<double> yawOf(const geometry_msgs::msg::Quaternion& orientation)
{
  const tf2::Quaternion quaternion(
    orientation.x, orientation.y, orientation.z, orientation.w);
  const double squared_norm = quaternion.length2();
  if (!std::isfinite(squared_norm) || squared_norm < least_squared_norm)
  {
    return std::nullopt;
  }

  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
  return wrapAngle(yaw);
}

SensorScan sensorScanOf(const sensor_msgs::msg::LaserScan& scan)
{
  return {
    .first_angle_rad = scan.angle_min,
    .spacing_rad = scan.angle_increment,
    .min_range_m = scan.range_min,
    .max_range_m = scan.range_max,
    .ranges = std::vector<double>(scan.ranges.begin(), scan.ranges.end())};
}

/** @brief Returns the scan of a sensor mounted upside down with its angles as
 * seen from above. A ray at an angle lies at minus that angle there. */
SensorScan seenFromAbove(SensorScan scan)
{
  scan.first_angle_rad = -scan.first_angle_rad;
  scan.spacing_rad = -scan.spacing_rad;
  return scan;
}

/** @brief Returns why the rays of a scan cannot be laid out by their angles and
 * matched with a schedule, or an empty string when they can. */
std::string anglesProblemOf(const SensorScan& scan,
  const std::vector<std::size_t>& schedule)
{
  if (!(std::abs(scan.first_angle_rad) <= greatest_first_angle_rad))
  {
    return std::format("the scan carries angle_min {}, which is not an angle "
      "within two whole turns", scan.first_angle_rad);
  }
  const std::size_t ray_count = raysPerTurn(scan.spacing_rad);
  if (ray_count > most_rays_per_turn)
  {
    return std::format("the scan carries angle_increment {}, which gives no "
      "number of rays to a whole turn up to the {} that can be matched",
      scan.spacing_rad, most_rays_per_turn);
  }
  const std::size_t least = leastRayCount(schedule);
  if (ray_count < least)
  {
    return std::format("the scan carries angle_increment {}, which gives {} "
      "rays to a whole turn, fewer than the {} that harmonic {} of the "
      "schedule needs", scan.spacing_rad, ray_count, least,
      std::ranges::max(schedule));
  }
  return {};
}

/** @brief Returns why a correction cannot be made from what a scan covers, or
 * an empty string when it can. */
std::string coverageProblemOf(const SensorScan& scan)
{
  const double covered_rad =
    static_cast<double>(scan.ranges.size()) * std::abs(scan.spacing_rad);
  if (spansMoreThanATurn(scan))
  {
    return std::format("the scan carries {} ranges at angle_increment {}, "
      "which spans {} radians, more than a full turn. A ray of such a scan "
      "would be read twice", scan.ranges.size(), scan.spacing_rad,
      covered_rad);
  }
  if (!isCentred(scan))
  {
    return std::format("the scan carries angle_min {}, where a scan spanning "
      "{} radians has to be centred on the sensor's heading",
      scan.first_angle_rad, covered_rad);
  }
  return {};
}

/** @brief Returns why a map cannot be taken, or an empty string when it
 * can. */
std::string mapProblemOf(const nav_msgs::msg::OccupancyGrid& map)
{
  const std::size_t width = map.info.width;
  const std::size_t height = map.info.height;
  if (width == 0 || height == 0)
  {
    return std::format("its width and its height must be greater than zero, "
      "got {} and {}", width, height);
  }
  if (map.data.size() != width * height)
  {
    return std::format("it holds {} cells, where width {} and height {} "
      "require {}", map.data.size(), width, height, width * height);
  }
  if (!std::isfinite(map.info.resolution) || map.info.resolution <= 0.0F)
  {
    return std::format("its resolution must be finite and positive, got {}",
      map.info.resolution);
  }
  const auto& position = map.info.origin.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y))
  {
    return std::format("the position of its origin must be finite, got "
      "({}, {})", position.x, position.y);
  }
  if (!yawOf(map.info.origin.orientation))
  {
    return "the orientation of its origin carries no heading";
  }
  return {};
}

OccupancyGrid gridOf(const nav_msgs::msg::OccupancyGrid& map)
{
  return {
    .width = map.info.width,
    .height = map.info.height,
    .resolution_m = map.info.resolution,
    .origin = {map.info.origin.position.x, map.info.origin.position.y,
      yawOf(map.info.origin.orientation).value()},
    .cells = map.data};
}

}  // namespace

struct Interface::Correction
{
  /** @brief Whether a corrected pose was published. */
  bool is_published;
  /** @brief Why none was published, or what there is to say about the one that
   * was. */
  std::string message;
};

struct Interface::MatchResult
{
  /** @brief The motion of the sensor since the last scan that was not refused,
   * in the frame of the sensor at that scan. */
  Pose increment;
  /** @brief The pose accumulated from every match so far. */
  Pose accumulated;
  /** @brief The covariance of the latest match in x, y and heading, along the
   * axes of `increment`. */
  Eigen::Matrix3d covariance;
};

std::optional<Mode> modeFromName(const std::string& name)
{
  if (name == "amelioration")
  {
    return Mode::amelioration;
  }
  if (name == "odometry")
  {
    return Mode::odometry;
  }
  return std::nullopt;
}

std::string_view nameOfMode(const Mode mode)
{
  switch (mode)
  {
    case Mode::amelioration:
      return "amelioration";
    case Mode::odometry:
      return "odometry";
  }
  assert(false && "nameOfMode: unrecognised Mode");
  return "";
}

Interface::Interface(const rclcpp::NodeOptions& options)
: rclcpp::Node("chord_localisation", options)
{
  declareParameters();

  mode_ = readMode();
  estimate_settings_ = readEstimateSettings(mode_);
  size_scan_ = readSizeOfScan();

  const std::int64_t seed = get_parameter("rng_seed").as_int();
  restart_engine_.seed(seed == 0 ? std::random_device{}() :
    static_cast<std::mt19937_64::result_type>(seed));

  global_frame_id_ = get_parameter("global_frame_id").as_string();

  scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
    readTopic("scan_topic"), readScanQos(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
    {
      scanCallback(std::move(scan));
    });

  service_group_ =
    create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  start_service_ = create_service<std_srvs::srv::Trigger>(
    "~/start",
    std::bind(&Interface::start, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), service_group_);

  stop_service_ = create_service<std_srvs::srv::Trigger>(
    "~/stop",
    std::bind(&Interface::stop, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), service_group_);

  transform_broadcaster_ =
    std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  if (mode_ == Mode::amelioration)
  {
    setUpAmelioration();
  }
  else
  {
    setUpOdometry();
  }

  RCLCPP_INFO(get_logger(), "Initialised in %s mode.",
    std::string(nameOfMode(mode_)).c_str());
  RCLCPP_INFO(get_logger(),
    "To start issue ros2 service call %s/start std_srvs/srv/Trigger",
    get_name());
}

void Interface::clearTrajectory(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  RCLCPP_INFO(get_logger(), "Clearing trajectory ...");

  {
    const std::lock_guard<std::mutex> lock(matcher_mutex_);
    accumulated_ = {};
    path_.poses.clear();
  }

  response->success = true;
  response->message = "estimated trajectory cleared";
}

void Interface::correctOnce(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (locked_)
  {
    response->success = false;
    response->message = "the node is stopped; call start first";
    return;
  }

  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr estimate;
  {
    const std::lock_guard<std::mutex> lock(held_mutex_);
    estimate = latest_estimate_;
  }

  if (!estimate)
  {
    response->success = false;
    response->message = "no pose estimate has arrived on " +
      get_parameter("pose_estimate_input_topic").as_string();
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    return;
  }

  const Correction correction = correctFrom(*estimate);

  response->success = correction.is_published;
  response->message = correction.message;
}

/**
 * @details The match gives the pose of the laid-out scan, which is turned
 * against the sensor. The way from the estimate of the robot to the start of
 * the match, and from its result back to the robot, leads over the pose of the
 * sensor.
 *
 * For a sensor mounted upside down, the angles of its rays are taken as seen
 * from above. The layout reads each ray by its angle, so the scan of such a
 * sensor needs nothing else.
 */
Interface::Correction Interface::correctFrom(
  const geometry_msgs::msg::PoseWithCovarianceStamped& estimate)
{
  const auto refused = [](const std::string& problem)
  {
    return Correction{false, problem};
  };

  std::shared_ptr<const Reference> map;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    const std::lock_guard<std::mutex> lock(held_mutex_);
    map = map_;
    scan = latest_scan_;
  }

  if (!map)
  {
    return refused("no map has arrived on " +
      get_parameter("map_topic").as_string());
  }
  if (!scan)
  {
    return refused("no scan has arrived on " +
      get_parameter("scan_topic").as_string());
  }

  const SensorScan as_sent = sensorScanOf(*scan);
  if (const std::string problem =
      anglesProblemOf(as_sent, estimate_settings_.schedule);
    !problem.empty())
  {
    return refused(problem);
  }
  if (const std::string problem = coverageProblemOf(as_sent);
    !problem.empty())
  {
    return refused(problem);
  }

  if (estimate.header.frame_id != global_frame_id_)
  {
    return refused("the estimate names frame \"" + estimate.header.frame_id +
      "\" but the map is in \"" + global_frame_id_ + "\"");
  }
  const auto& position = estimate.pose.pose.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y))
  {
    return refused("the estimate's position is not a finite point");
  }
  const std::optional<double> estimate_yaw =
    yawOf(estimate.pose.pose.orientation);
  if (!estimate_yaw)
  {
    return refused("the estimate's orientation carries no heading: a "
      "quaternion must be finite and must have a length to be normalised by");
  }
  if (estimate.header.stamp.sec < 0)
  {
    return refused("the estimate is stamped before zero, which a ROS time "
      "cannot hold");
  }

  const rclcpp::Time stamp(estimate.header.stamp);
  geometry_msgs::msg::TransformStamped placement;
  try
  {
    placement = transform_buffer_->lookupTransform(
      robot_frame_id_, scan->header.frame_id, stamp, transform_timeout_);
  }
  catch (const tf2::TransformException& exception)
  {
    return refused("the sensor's placement on the robot could not be read "
      "from the transform tree within " +
      std::to_string(transform_timeout_.seconds()) +
      " s: " + exception.what());
  }
  const std::optional<double> placement_yaw =
    yawOf(placement.transform.rotation);
  if (!placement_yaw)
  {
    return refused("the sensor's placement on the robot carries no heading");
  }

  const Pose sensor_on_robot{placement.transform.translation.x,
    placement.transform.translation.y, *placement_yaw};
  const SensorScan sensor_scan = isUpsideDown(placement.transform.rotation) ?
    seenFromAbove(as_sent) : as_sent;
  const Pose estimated_base{position.x, position.y, *estimate_yaw};

  const std::lock_guard<std::mutex> lock(matcher_mutex_);
  if (locked_)
  {
    return refused("the node was stopped before the correction was made");
  }

  const std::size_t ray_count =
    size_scan_ > 0 ? size_scan_ : raysPerTurn(sensor_scan.spacing_rad);
  const WholeTurnScan laid_out = layOutScan(sensor_scan, ray_count);
  const Pose scan_on_robot = compose(sensor_on_robot, poseOnSensor(laid_out));
  const Pose initial = compose(estimated_base, scan_on_robot);
  if (!isInside(initial, *map))
  {
    return refused("the estimate places the sensor outside the free space of "
      "the map");
  }

  const Clock::time_point match_start = Clock::now();
  const std::optional<Estimate> matched =
    match(laid_out.ranges, *map, initial);
  const double execution_time = secondsSince(match_start);
  if (!matched)
  {
    return refused("no ray has both a range in the scan and a known wall in "
      "the map");
  }

  const double interval = (stamp - previous_estimate_stamp_).seconds();
  previous_estimate_stamp_ = stamp;
  if (interval > 0.0 && execution_time > interval)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "A correction takes %.0f ms but estimates arrive every %.0f ms, so "
      "estimates are going uncorrected. Matching is at %zu rays; setting "
      "size_scan below that matches fewer and takes less time over it.",
      milliseconds_per_second * execution_time,
      milliseconds_per_second * interval, ray_count);
  }
  warnOfRestarts(*matched);
  const std::string bound_remark =
    boundRemarkOf(initial, matched->pose, estimate_settings_);
  warnOfBound(bound_remark);

  const Pose corrected_base =
    compose(matched->pose, inverseOf(scan_on_robot));
  const Pose corrected_sensor = compose(corrected_base, sensor_on_robot);

  std::optional<Eigen::Matrix3d> covariance;
  if (publishes_match_covariance_)
  {
    covariance = matched->covariance ?
      carriedCovariance(*matched->covariance, corrected_sensor,
        corrected_base) :
      covarianceOfBounds(estimate_settings_);
  }

  publishCorrectedPose(estimate, corrected_base, covariance);
  publishCorrectionTransforms(estimated_base, corrected_base, stamp);
  if (map_scan_publisher_)
  {
    publishMapScan(*scan, sensor_scan, corrected_sensor, *map, stamp);
  }

  const std::string test_remark = failsAcceptance(*matched) ? std::format(
    "fails the acceptance test after {} restarts", matched->restarts) : "";
  if (test_remark.empty() && bound_remark.empty())
  {
    return {true, "corrected"};
  }
  return {true, "corrected, but the published pose " + test_remark +
    (test_remark.empty() || bound_remark.empty() ? "" : " and ") +
    bound_remark};
}

/** @details The defaults of the settings of the estimate and of the odometry
 * are those of the library. The descriptions give no range of values, because
 * `rclcpp` checks a range for every parameter, also for those of the mode that
 * is not running. Every parameter is read once, at start, so none can be set
 * later. */
void Interface::declareParameters()
{
  const std::string name = get_name();
  const Parameters estimate;
  const OdometrySettings odometry;

  const auto declare = [this](const std::string& parameter,
    const auto& value, const std::string& description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    declare_parameter(parameter, rclcpp::ParameterValue(value), descriptor);
  };
  const auto declareCount = [&declare](const std::string& parameter,
    std::size_t value, const std::string& description)
  {
    declare(parameter, static_cast<std::int64_t>(value), description);
  };

  declare("mode", "", "odometry or amelioration. There is no default.");

  declare("scan_topic", "/base_scan", "Where the scans are read.");
  declare("pose_estimate_topic", name + "/pose_estimate",
    "Where the accumulated or the corrected pose is published.");
  declare("global_frame_id", "map", "The global frame.");
  declare("base_frame_id", name + "/sensor",
    "Odometry mode. The frame that the node places in lo_frame_id. It names "
    "only the child of that transform. The messages on lo_topic name the frame "
    "of the scan.");
  declare("scan_qos_reliability", "reliable",
    "reliable or best_effort, for the subscription to the scans.");
  declare("scan_qos_depth", 1,
    "The depth of the queue of the subscription to the scans.");

  declare("size_scan", 0,
    "The number of rays that a scan is matched at. 0 takes that of a whole "
    "turn at the angle between the rays of the scan.");
  declare("xy_bound", estimate.bound_xy_m,
    "The bound of the estimate around its start along x and y, in metres.");
  declare("t_bound", estimate.bound_heading_rad,
    "The bound of the estimate around its start in heading, in radians.");
  declareCount("max_recoveries", estimate.max_restarts,
    "The most restarts of a match after a failed acceptance test.");
  declare("rng_seed", 0,
    "The seed of the poses of the restarts. 0 draws it from hardware "
    "entropy.");
  declare("range_noise", 0.0,
    "The standard deviation of the noise of a range, in metres. With 0 a "
    "match has no acceptance test and no restart.");

  declare("schedule", std::vector<std::int64_t>(estimate.schedule.begin(),
      estimate.schedule.end()),
    "The highest harmonic matched at each stage, in order.");
  declareCount("steps_per_stage", estimate.steps_per_stage,
    "The most steps that one stage takes.");
  declare("damping_start", estimate.damping_start,
    "The damping at the start of a stage.");
  declare("damping_up", estimate.damping_up,
    "The factor on the damping after a rejected step.");
  declare("damping_down", estimate.damping_down,
    "The divisor of the damping after a kept step.");
  declareCount("damping_tries", estimate.damping_tries,
    "How often one step is solved before a stage ends.");
  declare("ridge", estimate.ridge,
    "What is added to the diagonal of the linear system of a step.");
  declare("step_epsilon_xy", estimate.step_epsilon_xy_m,
    "A stage ends at a step shorter than this, in metres, that also turns by "
    "less than step_epsilon_heading.");
  declare("step_epsilon_heading", estimate.step_epsilon_heading_rad,
    "A stage ends at a step that turns by less than this, in radians, and is "
    "also shorter than step_epsilon_xy.");
  declare("limit_deviations", estimate.limit_deviations,
    "The limit on a range difference, in robust deviations.");
  declareCount("far_rays_below_harmonic", estimate.far_rays_below_harmonic,
    "A ray beyond the limit steers the steps up to the stage before this "
    "harmonic.");
  declare("widest_bridge", estimate.widest_bridge_rad,
    "The widest angle between two measured rays that is bridged, in "
    "radians.");
  declareCount("bridges_below_harmonic", estimate.bridges_below_harmonic,
    "The bridges hold up to the stage before this harmonic.");
  declareCount("last_stage_steps", estimate.last_stage_steps,
    "The most steps of the last stage.");
  declareCount("last_stage_tries", estimate.last_stage_tries,
    "How often one step of the last stage is solved before that stage ends.");
  declare("last_stage_tolerance", estimate.last_stage_tolerance,
    "The last stage ends at a step shorter than this share of one deviation "
    "of the estimate.");
  declare("acceptance_deviations", estimate.acceptance_deviations,
    "The limit of the acceptance test, in deviations of the noise.");
  declare("acceptance_offset", estimate.acceptance_offset_m,
    "What is added to the limit of the acceptance test, in metres.");

  declare("jump_edges", "unseen",
    "Odometry mode. unseen or walls, what a match makes of the edges at which "
    "the keyframe jumps from one wall to another.");
  declare("keyframe_distance", odometry.keyframe_distance_m,
    "Odometry mode. A scan this far from the keyframe becomes the new one, in "
    "metres.");
  declare("keyframe_angle", odometry.keyframe_angle_rad,
    "Odometry mode. A scan turned this far from the keyframe becomes the new "
    "one, in radians.");
  declare("start_from_previous_motion", odometry.start_from_previous_motion,
    "Odometry mode. Starts a match where the previous motion leads when it is "
    "continued, and not at the keyframe.");
  declare("start_from_wheel_odometry", odometry.start_from_wheel_odometry,
    "Odometry mode. Starts a match where the motion of the wheel odometry "
    "leads.");
  declare("odom_frame_id", "odom",
    "Odometry mode. The frame of the wheel odometry.");
  declare("max_speed", odometry.max_speed_m_s,
    "Odometry mode. The fastest the sensor can move, in metres per second. 0 "
    "sets no limit.");
  declare("max_turn_rate", odometry.max_turn_rate_rad_s,
    "Odometry mode. The fastest the sensor can turn, in radians per second. 0 "
    "sets no limit.");
  declare("initial_pose_topic", name + "/initial_pose",
    "Odometry mode. Where an initial pose may be given.");
  declare("path_estimate_topic", name + "/path_estimate",
    "Odometry mode. Where the path is published.");
  declare("lo_topic", name + "/lo",
    "Odometry mode. Where the motion since the last scan is published.");
  declare("lo_frame_id", "lo", "Odometry mode. The odometry frame.");

  declare("map_topic", "/map", "Amelioration mode. Where the map is read.");
  declare("pose_estimate_input_topic", "/amcl_pose",
    "Amelioration mode. Where the estimates to correct are read.");
  declare("map_scan_topic", name + "/map_scan",
    "Amelioration mode. Where the scan cast from the map is published. Empty "
    "publishes nothing.");
  declare("occupancy_threshold", 65,
    "Amelioration mode. The least occupancy of a blocked cell, in percent.");
  declare("map_noise", 0.0,
    "Amelioration mode. The standard deviation of the error of the map, in "
    "metres, for the acceptance test.");
  declare("covariance_source", "estimate",
    "Amelioration mode. estimate or match, where the covariance of the "
    "corrected pose comes from.");
  declare("robot_frame_id", "base_footprint",
    "Amelioration mode. The frame of the robot.");
  declare("estimate_frame_id", name + "/estimate",
    "Amelioration mode. The frame that receives the estimate as it came.");
  declare("correction_frame_id", name + "/corrected",
    "Amelioration mode. The frame that receives the correction.");
  declare("tf_lookup_timeout", 0.1,
    "The longest wait for a transform, in seconds.");
}

void Interface::estimateCallback(
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr estimate)
{
  {
    const std::lock_guard<std::mutex> lock(held_mutex_);
    latest_estimate_ = estimate;
  }

  if (locked_)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "Will not correct this estimate: the node is stopped");
    return;
  }

  if (const Correction correction = correctFrom(*estimate);
    !correction.is_published)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "No correction from this estimate: %s", correction.message.c_str());
  }
}

JointEstimator& Interface::estimatorFor(const std::size_t ray_count)
{
  if (!estimator_ || estimator_ray_count_ != ray_count)
  {
    estimator_ =
      std::make_unique<JointEstimator>(estimate_settings_, ray_count);
    estimator_ray_count_ = ray_count;
  }
  return *estimator_;
}

/** @details The limit is the one that a match uses, as the settings of the
 * acceptance test in `Parameters` say. */
bool Interface::failsAcceptance(const Estimate& estimate) const
{
  if (!range_difference_m_)
  {
    return false;
  }
  const double limit_m =
    estimate_settings_.acceptance_deviations * *range_difference_m_ +
    estimate_settings_.acceptance_offset_m;
  return !(estimate.spread <= limit_m);
}

void Interface::mapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
{
  if (const std::string problem = mapProblemOf(*map); !problem.empty())
  {
    RCLCPP_ERROR(get_logger(), "Ignoring this map: %s", problem.c_str());
    return;
  }

  const auto reference = std::make_shared<const Reference>(
    gridToReference(gridOf(*map), occupancy_threshold_));
  {
    const std::lock_guard<std::mutex> lock(held_mutex_);
    map_ = reference;
  }

  RCLCPP_INFO(get_logger(), "Map taken: %u by %u cells at %.3f m.",
    map->info.width, map->info.height, map->info.resolution);
}

std::optional<Estimate> Interface::match(const std::vector<double>& scan,
  const Reference& reference, const Pose& initial)
{
  return estimatorFor(scan.size()).match(scan, reference, initial,
    range_difference_m_, uniformRestarts(initial, reference,
      estimate_settings_, restart_engine_));
}

void Interface::publishCorrectedPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped& estimate,
  const Pose& corrected_base, const std::optional<Eigen::Matrix3d>& covariance)
{
  geometry_msgs::msg::PoseWithCovarianceStamped message;
  message.header.stamp = estimate.header.stamp;
  message.header.frame_id = global_frame_id_;
  message.pose.pose = retypePose(corrected_base);
  message.pose.covariance = covariance ? retypeCovariance(*covariance) :
    estimate.pose.covariance;

  corrected_pose_publisher_->publish(message);
}

void Interface::publishCorrectionTransforms(const Pose& estimated_base,
  const Pose& corrected_base, const rclcpp::Time& stamp)
{
  transform_broadcaster_->sendTransform(retypeTransform(
    global_frame_id_, estimate_frame_id_, estimated_base, stamp));
  transform_broadcaster_->sendTransform(retypeTransform(
    estimate_frame_id_, correction_frame_id_,
    between(estimated_base, corrected_base), stamp));
}

/**
 * @details The cast has as many rays to a turn as the scan, to the nearest
 * whole number, and it is turned so that ray 0 of the scan falls on one of its
 * rays. It is then read along the rays of the scan, whatever the sensor covers.
 * A cell of which nothing is known stops a ray as a wall does. A ray that meets
 * nothing within the greatest range of the scan gets that range.
 */
void Interface::publishMapScan(const sensor_msgs::msg::LaserScan& real_scan,
  const SensorScan& sensor_scan, const Pose& corrected_sensor,
  const Reference& map, const rclcpp::Time& stamp)
{
  WholeTurnScan cast =
    layOutScan(sensor_scan, raysPerTurn(sensor_scan.spacing_rad));
  std::vector<double> known(cast.ranges.size());
  castScan(compose(corrected_sensor, poseOnSensor(cast)), map, cast.ranges,
    known);

  sensor_msgs::msg::LaserScan message;
  message.header.stamp = stamp;
  message.header.frame_id = real_scan.header.frame_id;
  message.angle_min = real_scan.angle_min;
  message.angle_max = real_scan.angle_max;
  message.angle_increment = real_scan.angle_increment;
  message.range_min = real_scan.range_min;
  message.range_max = real_scan.range_max;
  message.ranges.reserve(real_scan.ranges.size());
  for (const double range : rangesAlongRays(cast, sensor_scan))
  {
    message.ranges.push_back(
      std::min(static_cast<float>(range), real_scan.range_max));
  }

  map_scan_publisher_->publish(message);
}

void Interface::publishOdometry(const MatchResult& result,
  const std::string& sensor_frame_id, const rclcpp::Time& stamp,
  double interval)
{
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp;
  message.header.frame_id = lo_frame_id_;
  message.child_frame_id = sensor_frame_id;

  message.pose.pose = retypePose(result.increment);
  message.pose.covariance = retypeCovariance(result.covariance);

  if (interval > 0.0)
  {
    message.twist.twist.linear.x = result.increment.x / interval;
    message.twist.twist.linear.y = result.increment.y / interval;
    message.twist.twist.angular.z = result.increment.heading / interval;
  }
  else
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "Scans %.9f seconds apart carry no velocity between them, so this "
      "odometry message reports none. The displacement it reports stands.",
      interval);
  }

  odometry_publisher_->publish(message);
}

void Interface::publishPath(const MatchResult& result,
  const rclcpp::Time& stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = global_frame_id_;
  pose.pose = retypePose(result.accumulated);

  path_.header.stamp = stamp;
  path_.header.frame_id = global_frame_id_;
  path_.poses.push_back(pose);

  path_publisher_->publish(path_);
}

void Interface::publishPose(const MatchResult& result,
  const rclcpp::Time& stamp)
{
  geometry_msgs::msg::PoseStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = global_frame_id_;
  message.pose = retypePose(result.accumulated);

  pose_publisher_->publish(message);
}

void Interface::publishTransform(const MatchResult& result,
  const rclcpp::Time& stamp)
{
  transform_broadcaster_->sendTransform(
    retypeTransform(lo_frame_id_, base_frame_id_, result.increment, stamp));
}

std::size_t Interface::readCount(const std::string& name) const
{
  const std::int64_t value = get_parameter(name).as_int();
  if (value < 0)
  {
    refuse(std::format("{} must not be negative, got {}", name, value));
  }
  return static_cast<std::size_t>(value);
}

/** @details The acceptance test takes the mean of the range differences
 * against a map and their median against a keyframe, as `Parameters` says. The
 * noise of a range difference is that of the range and that of the reference
 * together. A keyframe is a scan, so its noise is that of a range. */
Parameters Interface::readEstimateSettings(const Mode mode) const
{
  Parameters settings;
  settings.schedule = readSchedule();
  settings.steps_per_stage = readCount("steps_per_stage");
  settings.damping_start = readNotNegative("damping_start");
  settings.damping_up = readPositive("damping_up");
  settings.damping_down = readPositive("damping_down");
  settings.damping_tries = readCount("damping_tries");
  settings.ridge = readNotNegative("ridge");
  settings.step_epsilon_xy_m = readNotNegative("step_epsilon_xy");
  settings.step_epsilon_heading_rad = readNotNegative("step_epsilon_heading");
  settings.limit_deviations = readNotNegative("limit_deviations");
  settings.far_rays_below_harmonic = readCount("far_rays_below_harmonic");
  settings.widest_bridge_rad = readNotNegative("widest_bridge");
  settings.bridges_below_harmonic = readCount("bridges_below_harmonic");
  settings.last_stage_steps = readCount("last_stage_steps");
  settings.last_stage_tries = readCount("last_stage_tries");
  settings.last_stage_tolerance = readNotNegative("last_stage_tolerance");
  settings.bound_xy_m = readNotNegative("xy_bound");
  settings.bound_heading_rad = readNotNegative("t_bound");
  settings.acceptance_deviations = readNotNegative("acceptance_deviations");
  settings.acceptance_offset_m = readNotNegative("acceptance_offset");
  settings.max_restarts = readCount("max_recoveries");

  if (mode == Mode::odometry)
  {
    const std::string name = get_parameter("jump_edges").as_string();
    if (name != "unseen" && name != "walls")
    {
      refuse("jump_edges must be \"unseen\" or \"walls\", got \"" + name +
        "\"");
    }
    settings.jump_edges =
      name == "walls" ? JumpEdges::walls : JumpEdges::unseen;
    settings.acceptance_spread = Spread::median;
  }
  else
  {
    settings.acceptance_spread = Spread::mean;
  }
  return settings;
}

std::string Interface::readFrame(const std::string& name) const
{
  const std::string frame = get_parameter(name).as_string();
  if (frame.empty() || frame.front() == '/')
  {
    refuse(name + " must name a frame and must not begin with a slash, got \"" +
      frame + "\"");
  }
  return frame;
}

Mode Interface::readMode() const
{
  const std::string name = get_parameter("mode").as_string();
  const std::optional<Mode> mode = modeFromName(name);
  if (!mode)
  {
    refuse("mode must be \"odometry\" or \"amelioration\", got \"" + name +
      "\"");
  }
  return *mode;
}

double Interface::readNotNegative(const std::string& name) const
{
  const double value = get_parameter(name).as_double();
  if (!std::isfinite(value) || value < 0.0)
  {
    refuse(std::format(
      "{} must be a finite number and must not be negative, got {}", name,
      value));
  }
  return value;
}

OdometrySettings Interface::readOdometrySettings() const
{
  OdometrySettings settings;
  settings.keyframe_distance_m = readNotNegative("keyframe_distance");
  settings.keyframe_angle_rad = readNotNegative("keyframe_angle");
  settings.start_from_previous_motion =
    get_parameter("start_from_previous_motion").as_bool();
  settings.start_from_wheel_odometry =
    get_parameter("start_from_wheel_odometry").as_bool();
  settings.max_speed_m_s = readNotNegative("max_speed");
  settings.max_turn_rate_rad_s = readNotNegative("max_turn_rate");
  return settings;
}

double Interface::readPositive(const std::string& name) const
{
  const double value = get_parameter(name).as_double();
  if (!std::isfinite(value) || value <= 0.0)
  {
    refuse(std::format(
      "{} must be a finite number greater than zero, got {}", name, value));
  }
  return value;
}

std::vector<std::size_t> Interface::readSchedule() const
{
  const std::vector<std::int64_t> schedule =
    get_parameter("schedule").as_integer_array();
  if (schedule.empty() || std::ranges::min(schedule) < 1)
  {
    refuse("schedule must hold the highest harmonic of at least one stage, and "
      "each must be greater than zero, got " +
      get_parameter("schedule").value_to_string());
  }
  const std::size_t highest = most_rays_per_turn / rays_per_period - 1;
  if (std::cmp_greater(std::ranges::max(schedule), highest))
  {
    refuse(std::format("schedule must hold no harmonic above {}, because that "
      "one needs the {} rays to a whole turn that can be matched, got {}",
      highest, most_rays_per_turn,
      get_parameter("schedule").value_to_string()));
  }
  return {schedule.begin(), schedule.end()};
}

rclcpp::QoS Interface::readScanQos() const
{
  rclcpp::QoS qos(readCount("scan_qos_depth"));
  const std::string reliability =
    get_parameter("scan_qos_reliability").as_string();
  if (reliability != "reliable" && reliability != "best_effort")
  {
    refuse("scan_qos_reliability must be \"reliable\" or \"best_effort\", got "
      "\"" + reliability + "\"");
  }
  return reliability == "best_effort" ? qos.best_effort() : qos.reliable();
}

std::size_t Interface::readSizeOfScan() const
{
  const std::int64_t size = get_parameter("size_scan").as_int();
  const std::size_t least = leastRayCount(estimate_settings_.schedule);
  if (size != 0 && (std::cmp_less(size, least) ||
    std::cmp_greater(size, most_rays_per_turn)))
  {
    refuse(std::format("size_scan must be 0, or at least {} for harmonic {} of "
      "the schedule and at most {}, got {}", least,
      std::ranges::max(estimate_settings_.schedule), most_rays_per_turn,
      size));
  }
  return static_cast<std::size_t>(size);
}

std::string Interface::readTopic(const std::string& name) const
{
  const std::string topic = get_parameter(name).as_string();
  if (topic.empty())
  {
    refuse(name + " must name a topic");
  }
  std::string problem;
  try
  {
    rclcpp::expand_topic_or_service_name(topic, get_name(), get_namespace());
  }
  catch (const rclcpp::exceptions::NameValidationError& error)
  {
    problem = error.error_msg;
  }
  catch (const std::exception&)
  {
    problem = "it cannot be expanded to a full name";
  }
  if (!problem.empty())
  {
    refuse(name + " must name a topic, got \"" + topic + "\": " + problem);
  }
  return topic;
}

void Interface::refuse(const std::string& problem) const
{
  RCLCPP_FATAL(get_logger(), "Refusing to start: %s", problem.c_str());
  throw std::invalid_argument(problem);
}

/**
 * @details `odometry_` works with the laid-out scans, whose headings are those
 * of the sensor plus the turn of each layout. The wheel odometry goes in with
 * that turn, and the pose that comes out is turned back. The pose of the sensor
 * then lies in the frame of the first laid-out scan, and the motion between two
 * such poses is what the sensor did, whatever the turns are.
 */
void Interface::scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  if (mode_ == Mode::amelioration)
  {
    const std::lock_guard<std::mutex> lock(held_mutex_);
    latest_scan_ = std::move(scan);
    return;
  }

  if (locked_)
  {
    RCLCPP_WARN(get_logger(), "Will not process this scan");
    return;
  }

  if (scan->header.stamp.sec < 0)
  {
    RCLCPP_WARN(get_logger(),
      "Scan stamped before zero, which a ROS time cannot hold; ignoring it");
    return;
  }

  const SensorScan sensor_scan = sensorScanOf(*scan);
  if (const std::string problem =
      anglesProblemOf(sensor_scan, estimate_settings_.schedule);
    !problem.empty())
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "Ignoring this scan: %s", problem.c_str());
    return;
  }

  std::optional<Pose> wheel_pose;
  if (start_from_wheel_odometry_)
  {
    wheel_pose = sensorInWheelOdometry(*scan);
  }

  const std::lock_guard<std::mutex> lock(matcher_mutex_);
  if (locked_)
  {
    RCLCPP_WARN(get_logger(), "Will not process this scan");
    return;
  }

  const std::size_t ray_count =
    size_scan_ > 0 ? size_scan_ : raysPerTurn(sensor_scan.spacing_rad);
  const WholeTurnScan laid_out = layOutScan(sensor_scan, ray_count);
  if (std::ranges::all_of(laid_out.ranges, isMissing))
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "Ignoring this scan: it has no usable range");
    return;
  }

  const Pose scan_on_sensor = poseOnSensor(laid_out);
  if (wheel_pose)
  {
    wheel_pose = compose(*wheel_pose, scan_on_sensor);
  }

  const rclcpp::Time stamp(scan->header.stamp);
  const Clock::time_point match_start = Clock::now();
  const std::optional<Pose> matched = odometry_->process(
    {stamp.seconds(), laid_out.ranges, wheel_pose});
  const double execution_time = secondsSince(match_start);

  const double scan_interval = (stamp - previous_stamp_).seconds();
  previous_stamp_ = stamp;

  if (const std::optional<NoPose> reason = odometry_->reasonForNoPose())
  {
    if (*reason == NoPose::first_scan)
    {
      size_scan_ = ray_count;
      previous_sensor_ = inverseOf(scan_on_sensor);
      accepted_stamp_ = stamp;
    }
    warnOfNoPose(*reason);
    return;
  }

  RCLCPP_INFO(get_logger(), "CHORD executed in %.1f ms",
    milliseconds_per_second * execution_time);

  if (scan_interval > 0.0 && execution_time > scan_interval)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "A match takes %.0f ms but scans arrive every %.0f ms, so scans are "
      "being dropped. Matching is at %zu rays; setting size_scan below that "
      "matches fewer and takes less time over it.",
      milliseconds_per_second * execution_time,
      milliseconds_per_second * scan_interval, ray_count);
  }
  warnOfRestarts(*last_match_);
  warnOfBound(
    boundRemarkOf(last_start_, last_match_->pose, estimate_settings_));
  if (odometry_->leftWheelsOut())
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "A match that started from the motion of the wheel odometry had no "
      "result, so this scan was matched from the last pose instead. What the "
      "sensor moved beyond xy_bound since the scan before is lost");
  }

  const Pose sensor = compose(*matched, inverseOf(scan_on_sensor));
  const Pose increment = between(previous_sensor_, sensor);
  const double keyframe_heading = matched->heading - last_match_->pose.heading;
  accumulated_ = compose(accumulated_, increment);
  const MatchResult result{
    increment,
    accumulated_,
    last_match_->covariance ?
      turnedCovariance(*last_match_->covariance,
        keyframe_heading - previous_sensor_.heading) :
      covarianceOfBounds(estimate_settings_)};

  const double interval = (stamp - accepted_stamp_).seconds();
  previous_sensor_ = sensor;
  accepted_stamp_ = stamp;

  publishTransform(result, stamp);
  publishOdometry(result, scan->header.frame_id, stamp, interval);
  publishPose(result, stamp);
  publishPath(result, stamp);
}

/** @details A sensor mounted upside down sees its surroundings as the mirror
 * image of what an upright one sees, and it moves through that image. In it, y
 * and the heading have the other sign. */
std::optional<Pose> Interface::sensorInWheelOdometry(
  const sensor_msgs::msg::LaserScan& scan)
{
  const bool route_known = transform_buffer_->canTransform(odom_frame_id_,
    scan.header.frame_id, tf2::TimePointZero);
  const rclcpp::Duration timeout =
    route_known ? transform_timeout_ : rclcpp::Duration(0, 0);

  geometry_msgs::msg::TransformStamped placement;
  std::optional<double> yaw;
  std::string problem = "its rotation carries no heading";
  try
  {
    placement = transform_buffer_->lookupTransform(odom_frame_id_,
      scan.header.frame_id, rclcpp::Time(scan.header.stamp), timeout);
    yaw = yawOf(placement.transform.rotation);
  }
  catch (const tf2::TransformException& exception)
  {
    problem = exception.what();
  }
  if (!yaw)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "The sensor could not be placed in %s within %.3f s, so this match "
      "does not start from the wheel odometry: %s", odom_frame_id_.c_str(),
      timeout.seconds(), problem.c_str());
    return std::nullopt;
  }
  const double side = isUpsideDown(placement.transform.rotation) ? -1.0 : 1.0;
  return Pose{placement.transform.translation.x,
    side * placement.transform.translation.y, side * *yaw};
}

/** @details The subscription belongs to this node and lives as long as the
 * call. Its group is in no executor, so nobody but this call takes the
 * message. */
void Interface::setInitialPose(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  const auto fail = [this, &response](const std::string& problem)
  {
    response->success = false;
    response->message = problem;
    RCLCPP_ERROR(get_logger(), "%s", problem.c_str());
  };

  const std::unique_lock<std::mutex> only_call(initial_pose_mutex_,
    std::try_to_lock);
  if (!only_call.owns_lock())
  {
    fail("a call is already waiting for a message on " + initial_pose_topic_);
    return;
  }

  rclcpp::SubscriptionOptions options;
  options.callback_group = initial_pose_group_;
  const auto subscription =
    create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, rclcpp::SystemDefaultsQoS(),
      [](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr) {},
      options);
  geometry_msgs::msg::PoseWithCovarianceStamped message;
  if (!rclcpp::wait_for_message(message, subscription,
      get_node_base_interface()->get_context()))
  {
    fail("no message on " + initial_pose_topic_);
    return;
  }

  const auto& position = message.pose.pose.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y))
  {
    fail("initial pose position is not a finite point");
    return;
  }
  const std::optional<double> yaw = yawOf(message.pose.pose.orientation);
  if (!yaw)
  {
    fail("initial pose orientation carries no heading: a quaternion must be "
      "finite and must have a length to be normalised by, and four zeros "
      "have neither");
    return;
  }

  {
    const std::lock_guard<std::mutex> lock(matcher_mutex_);
    accumulated_ = {position.x, position.y, *yaw};
  }

  response->success = true;
  response->message = "initial pose set";
  RCLCPP_INFO(get_logger(), "Setting initial pose to (%.2f,%.2f,%.2f)",
    position.x, position.y, *yaw);
}

/** @details The listener to the transform tree comes last. When anything after
 * it threw, it would be destroyed right after it was made, which can hang in
 * some versions of `tf2_ros`. */
void Interface::setUpAmelioration()
{
  const std::int64_t threshold = get_parameter("occupancy_threshold").as_int();
  if (threshold < 0 || threshold > greatest_occupancy)
  {
    refuse(std::format("occupancy_threshold must be between 0 and {}, got {}",
      greatest_occupancy, threshold));
  }
  occupancy_threshold_ = static_cast<std::int8_t>(threshold);

  const std::string source = get_parameter("covariance_source").as_string();
  if (source != "estimate" && source != "match")
  {
    refuse("covariance_source must be \"estimate\" or \"match\", got \"" +
      source + "\"");
  }
  publishes_match_covariance_ = source == "match";

  const double range_noise_m = readNotNegative("range_noise");
  const double map_noise_m = readNotNegative("map_noise");
  if (range_noise_m > 0.0)
  {
    range_difference_m_ = std::hypot(range_noise_m, map_noise_m);
  }

  transform_timeout_ =
    rclcpp::Duration::from_seconds(readNotNegative("tf_lookup_timeout"));

  const std::string map_topic = readTopic("map_topic");
  const std::string estimate_topic = readTopic("pose_estimate_input_topic");
  const std::string corrected_topic = readTopic("pose_estimate_topic");
  const std::string map_scan_topic =
    get_parameter("map_scan_topic").as_string().empty() ?
    std::string() : readTopic("map_scan_topic");

  global_frame_id_ = readFrame("global_frame_id");
  robot_frame_id_ = readFrame("robot_frame_id");
  estimate_frame_id_ = readFrame("estimate_frame_id");
  correction_frame_id_ = readFrame("correction_frame_id");

  corrected_pose_publisher_ =
    create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      corrected_topic, 1);

  if (!map_scan_topic.empty())
  {
    map_scan_publisher_ = create_publisher<sensor_msgs::msg::LaserScan>(
      map_scan_topic, 1);
  }

  map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, rclcpp::QoS(1).transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
    {
      mapCallback(std::move(map));
    });

  estimate_subscription_ =
    create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      estimate_topic, 1,
      [this](
        geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr estimate)
      {
        estimateCallback(std::move(estimate));
      });

  correct_once_service_ = create_service<std_srvs::srv::Trigger>(
    "~/correct_once",
    std::bind(&Interface::correctOnce, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), service_group_);

  transform_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  transform_listener_ =
    std::make_shared<tf2_ros::TransformListener>(*transform_buffer_, this);
}

/** @details The listener to the transform tree comes last, as in amelioration
 * mode. */
void Interface::setUpOdometry()
{
  const double range_noise_m = readNotNegative("range_noise");
  if (range_noise_m > 0.0)
  {
    range_difference_m_ = std::hypot(range_noise_m, range_noise_m);
  }

  const OdometrySettings settings = readOdometrySettings();
  odometry_ = std::make_unique<Odometry>(settings,
    [this](const std::vector<double>& scan,
      const std::vector<Keyframe>& keyframes, const Pose& start)
    {
      const Keyframe& keyframe = keyframes.front();
      last_start_ = start;
      last_match_ = match(scan, scanToReference(keyframe.scan, keyframe.pose,
        estimate_settings_), start);
      return last_match_ ? std::optional<Pose>(last_match_->pose) :
        std::nullopt;
    },
    goesAroundSensor);

  base_frame_id_ = get_parameter("base_frame_id").as_string();
  lo_frame_id_ = get_parameter("lo_frame_id").as_string();
  initial_pose_topic_ = readTopic("initial_pose_topic");

  const std::string pose_topic = readTopic("pose_estimate_topic");
  const std::string path_topic = readTopic("path_estimate_topic");
  const std::string odometry_topic = readTopic("lo_topic");

  odometry_publisher_ =
    create_publisher<nav_msgs::msg::Odometry>(odometry_topic, 1);
  pose_publisher_ =
    create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic, 1);
  path_publisher_ = create_publisher<nav_msgs::msg::Path>(path_topic, 1);

  clear_trajectory_service_ = create_service<std_srvs::srv::Trigger>(
    "~/clear_estimated_trajectory",
    std::bind(&Interface::clearTrajectory, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), service_group_);

  const bool is_served_by_executor = false;
  initial_pose_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, is_served_by_executor);
  set_initial_pose_service_ = create_service<std_srvs::srv::Trigger>(
    "~/set_initial_pose",
    std::bind(&Interface::setInitialPose, this, std::placeholders::_1,
      std::placeholders::_2),
    rclcpp::ServicesQoS(), service_group_);

  path_.header.frame_id = global_frame_id_;

  start_from_wheel_odometry_ = settings.start_from_wheel_odometry;
  if (start_from_wheel_odometry_)
  {
    odom_frame_id_ = readFrame("odom_frame_id");
    transform_timeout_ =
      rclcpp::Duration::from_seconds(readNotNegative("tf_lookup_timeout"));
    transform_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    transform_listener_ =
      std::make_shared<tf2_ros::TransformListener>(*transform_buffer_, this);
  }
}

void Interface::start(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (locked_ && odometry_)
  {
    const std::lock_guard<std::mutex> lock(matcher_mutex_);
    odometry_->forgetMotion();
  }
  RCLCPP_INFO(get_logger(), "%s is now available.",
    std::string(nameOfMode(mode_)).c_str());
  locked_ = false;

  response->success = true;
  response->message = std::string(nameOfMode(mode_)) + " started";
}

/** @details A scan or an estimate may have passed the first check of `locked_`
 * before the stop. It either holds the mutex, and the stop waits until its
 * result is published, or it takes the mutex later and reads `locked_` again.
 * No code waits for a service, a transform or an initial pose while it holds
 * the mutex, so the stop waits for one match at most. */
void Interface::stop(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  RCLCPP_INFO(get_logger(), "%s is shut down.",
    std::string(nameOfMode(mode_)).c_str());
  locked_ = true;
  {
    const std::lock_guard<std::mutex> lock(matcher_mutex_);
  }

  response->success = true;
  response->message = std::string(nameOfMode(mode_)) + " stopped";
}

void Interface::warnOfBound(const std::string& remark)
{
  if (!remark.empty())
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
      "The published pose %s", remark.c_str());
  }
}

void Interface::warnOfNoPose(const NoPose reason)
{
  switch (reason)
  {
    case NoPose::first_scan:
      return;
    case NoPose::unfit_first_scan:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
        "The first scan sees too little of a turn. Its end-points do not go "
        "around the sensor, so no scan can be matched against it; waiting for "
        "one that sees more");
      return;
    case NoPose::no_match:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
        "A match had no result, because it started outside the scan that it is "
        "matched against or because no ray had both a range and a wall to be "
        "compared with; this scan is not used");
      return;
    case NoPose::too_fast:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), slow_interval_ms,
        "A match moved the sensor faster than max_speed or turned it faster "
        "than max_turn_rate since the last scan; this scan is not used");
      return;
  }
}

void Interface::warnOfRestarts(const Estimate& estimate)
{
  if (failsAcceptance(estimate))
  {
    RCLCPP_WARN(get_logger(),
      "The published pose fails the acceptance test after %zu restarts. It is "
      "the one that fits best", estimate.restarts);
  }
  else if (estimate.restarts > 0)
  {
    RCLCPP_WARN(get_logger(),
      "A match needed %zu restarts to pass the acceptance test",
      estimate.restarts);
  }
}

}  // namespace chord_localisation
