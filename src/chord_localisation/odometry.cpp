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

#include "chord_localisation/odometry.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "chord_localisation/joint_estimator.hpp"
#include "chord_localisation/scan_layout.hpp"

namespace chord_localisation
{

namespace
{

/** @brief Below this turn an arc counts as a straight line, in radians. */
constexpr double straight_rad = 1e-9;

/** @brief Where an arc of unit length ends that turns by an angle: along the
 * first heading and to the left of it. */
struct ArcEnd
{
  double along;
  double left;
};

ArcEnd arcEnd(double turn)
{
  if (std::abs(turn) < straight_rad)
  {
    return {1.0, 0.0};
  }
  return {std::sin(turn) / turn, (1.0 - std::cos(turn)) / turn};
}

/** @brief Returns the constant velocity, in the frame of the sensor, that gives
 * a motion in one unit of time. */
Pose velocityOf(const Pose& motion)
{
  const ArcEnd arc = arcEnd(motion.heading);
  const double square = arc.along * arc.along + arc.left * arc.left;
  return {
    (arc.along * motion.x + arc.left * motion.y) / square,
    (arc.along * motion.y - arc.left * motion.x) / square,
    motion.heading};
}

/** @brief Returns how many rays of a scan have a range. */
double rangeCountOf(const std::vector<double>& scan)
{
  return static_cast<double>(
    std::ssize(scan) - std::ranges::count_if(scan, isMissing));
}

/** @brief Returns the motion that keeps the speed and the turning rate of
 * another for `ratio` times as long. */
Pose scaledMotion(const Pose& motion, double ratio)
{
  const Pose velocity = velocityOf(motion);
  const double turn = ratio * motion.heading;
  const ArcEnd scaled = arcEnd(turn);
  return {
    ratio * (scaled.along * velocity.x - scaled.left * velocity.y),
    ratio * (scaled.left * velocity.x + scaled.along * velocity.y),
    turn};
}

/** @brief Returns the median of values, of which there is at least one, and
 * reorders them. Of an even number of values it is the lower middle one, so it
 * is finite when half of them are. */
double lowerMedian(std::vector<double>& values)
{
  const auto middle = values.begin() + (std::ssize(values) - 1) / 2;
  std::ranges::nth_element(values, middle);
  return *middle;
}

}  // namespace

Pose compose(const Pose& pose, const Pose& motion)
{
  const double cosine = std::cos(pose.heading);
  const double sine = std::sin(pose.heading);
  return {
    pose.x + cosine * motion.x - sine * motion.y,
    pose.y + sine * motion.x + cosine * motion.y,
    wrapAngle(pose.heading + motion.heading)};
}

Pose between(const Pose& from, const Pose& to)
{
  const double cosine = std::cos(from.heading);
  const double sine = std::sin(from.heading);
  const double x = to.x - from.x;
  const double y = to.y - from.y;
  return {
    cosine * x + sine * y,
    cosine * y - sine * x,
    wrapAngle(to.heading - from.heading)};
}

MatchedPose::MatchedPose(const Pose& matched)
: pose(matched)
{
}

/** @details A ray that does not count is infinite in the scan of the estimate,
 * and so is its range difference. */
MatchedPose matchedPoseOf(std::span<const double> scan,
  const Estimate& estimate, bool starts_outside, const Parameters& parameters)
{
  std::vector<double> differences_m;
  std::size_t counted = 0;
  for (std::size_t ray = 0; ray < scan.size(); ++ray)
  {
    if (!isMissing(scan[ray]))
    {
      differences_m.push_back(std::abs(scan[ray] - estimate.scan[ray]));
      counted += isMissing(estimate.scan[ray]) ? 0 : 1;
    }
  }
  const double measured = static_cast<double>(differences_m.size());
  const double limit = parameters.limit_deviations / std::sqrt(measured);

  MatchedPose matched = estimate.pose;
  matched.overlap = static_cast<double>(counted) / measured;
  matched.overlap_margin =
    limit * std::sqrt(matched.overlap * (1.0 - matched.overlap));
  matched.spread_m = lowerMedian(differences_m);
  matched.starts_outside = starts_outside;
  if (std::isfinite(matched.spread_m))
  {
    std::ranges::transform(differences_m, differences_m.begin(),
      [&matched](double difference_m)
      {
        return std::abs(difference_m - matched.spread_m);
      });
    matched.spread_margin_m =
      limit * median_to_deviation * lowerMedian(differences_m);
  }
  return matched;
}

bool isBetterFit(const MatchedPose& match, const MatchedPose& other)
{
  if (std::isinf(match.spread_m) && std::isinf(other.spread_m))
  {
    return match.overlap - other.overlap >
      std::hypot(match.overlap_margin, other.overlap_margin);
  }
  return other.spread_m - match.spread_m >
    std::hypot(match.spread_margin_m, other.spread_margin_m);
}

Odometry::Odometry(const OdometrySettings& settings, KeyframeMatch match,
  KeyframeCheck can_be_keyframe)
: settings_(settings),
  match_(std::move(match)),
  can_be_keyframe_(std::move(can_be_keyframe))
{
}

std::optional<Pose> Odometry::process(const StampedScan& scan)
{
  kept_second_match_ = false;
  left_previous_motion_out_ = false;
  left_wheels_out_ = false;
  if (keyframes_.empty())
  {
    if (!canBeFirstKeyframe(scan))
    {
      reason_for_no_pose_ = NoPose::unfit_first_scan;
      return std::nullopt;
    }
    addKeyframe(scan.ranges, {});
    last_stamp_s_ = scan.stamp_s;
    last_wheel_pose_ = scan.wheel_pose;
    reason_for_no_pose_ = NoPose::first_scan;
    return std::nullopt;
  }

  const std::optional<double> elapsed_s = scan.stamp_s > last_stamp_s_ ?
    std::optional<double>(scan.stamp_s - last_stamp_s_) : std::nullopt;
  const std::vector<double> ranges =
    settings_.corrects_sweep && elapsed_s ? stillScan(scan) : scan.ranges;
  const Pose start = startOf(scan, elapsed_s);
  const std::optional<MatchedPose> first_match =
    match_(ranges, keyframesFromNewest(), start);
  const bool starts_from_wheels = elapsed_s && hasWheelMotion(scan);
  const bool starts_from_motion = starts_from_wheels ||
    (elapsed_s && settings_.start_from_previous_motion && previous_motion_);
  const bool needs_second_match = first_match ?
    starts_from_motion && first_match->starts_outside : starts_from_wheels;
  const std::optional<MatchedPose> second_match = needs_second_match ?
    match_(ranges, keyframesFromNewest(), lastPoseFromKeyframe()) :
    std::nullopt;
  if (!first_match && !second_match)
  {
    forgetMotion();
    reason_for_no_pose_ = NoPose::no_match;
    return std::nullopt;
  }

  const bool is_first_usable = isUsable(first_match, elapsed_s);
  const bool is_second_usable = isUsable(second_match, elapsed_s);
  if (!is_first_usable && !is_second_usable)
  {
    reason_for_no_pose_ = NoPose::too_fast;
    return std::nullopt;
  }

  const bool keeps_second_match = is_second_usable &&
    (!is_first_usable || isBetterFit(*second_match, *first_match));
  const std::optional<MatchedPose>& matched =
    keeps_second_match ? second_match : first_match;
  const Pose pose = compose(keyframes_.front().pose, matched->pose);
  const Pose motion = between(last_pose_, pose);
  const bool leaves_motion_out = keeps_second_match &&
    (!first_match || !isWithinReach(start, matched->pose));

  reason_for_no_pose_ = std::nullopt;
  kept_second_match_ = keeps_second_match;
  left_previous_motion_out_ = leaves_motion_out && !starts_from_wheels;
  left_wheels_out_ = leaves_motion_out && starts_from_wheels;
  last_pose_ = pose;
  previous_motion_ = elapsed_s ?
    std::optional<TimedMotion>({motion, *elapsed_s}) : std::nullopt;
  last_stamp_s_ = scan.stamp_s;
  last_wheel_pose_ = scan.wheel_pose;

  const bool is_far_from_keyframe =
    std::hypot(matched->pose.x, matched->pose.y) >=
      settings_.keyframe_distance_m ||
    std::abs(wrapAngle(matched->pose.heading)) >=
      settings_.keyframe_angle_rad;
  const bool overlaps_too_little =
    matched->overlap < settings_.keyframe_overlap;
  if ((is_far_from_keyframe || overlaps_too_little) &&
    canReplaceKeyframe(ranges))
  {
    addKeyframe(ranges, pose);
  }
  return pose;
}

void Odometry::forgetMotion()
{
  previous_motion_ = std::nullopt;
}

bool Odometry::keptSecondMatch() const
{
  return kept_second_match_;
}

bool Odometry::leftPreviousMotionOut() const
{
  return left_previous_motion_out_;
}

bool Odometry::leftWheelsOut() const
{
  return left_wheels_out_;
}

std::optional<NoPose> Odometry::reasonForNoPose() const
{
  return reason_for_no_pose_;
}

void Odometry::addKeyframe(const std::vector<double>& scan, const Pose& pose)
{
  keyframes_.insert(keyframes_.begin(), {scan, pose});
  if (keyframes_.size() > settings_.keyframe_count)
  {
    keyframes_.pop_back();
  }
}

bool Odometry::canBeFirstKeyframe(const StampedScan& scan) const
{
  const std::size_t rays_in_view =
    scan.rays_in_view > 0 ? scan.rays_in_view : scan.ranges.size();
  const double least =
    settings_.keyframe_seen_share * static_cast<double>(rays_in_view);
  return can_be_keyframe_(scan.ranges) &&
    (rangeCountOf(scan.ranges) >= least || goesAroundSensor(scan.ranges));
}

bool Odometry::canReplaceKeyframe(const std::vector<double>& scan) const
{
  const double least = settings_.keyframe_replacement_share *
    rangeCountOf(keyframes_.front().scan);
  return can_be_keyframe_(scan) && rangeCountOf(scan) >= least;
}

std::vector<Keyframe> Odometry::keyframesFromNewest() const
{
  std::vector<Keyframe> keyframes = keyframes_;
  for (Keyframe& keyframe : keyframes)
  {
    keyframe.pose = between(keyframes_.front().pose, keyframe.pose);
  }
  return keyframes;
}

bool Odometry::hasWheelMotion(const StampedScan& scan) const
{
  return settings_.start_from_wheel_odometry && last_wheel_pose_ &&
    scan.wheel_pose;
}

Pose Odometry::lastPoseFromKeyframe() const
{
  return between(keyframes_.front().pose, last_pose_);
}

Pose Odometry::startOf(const StampedScan& scan,
  const std::optional<double>& elapsed_s) const
{
  if (!hasWheelMotion(scan) && !settings_.start_from_previous_motion)
  {
    return {};
  }

  const Pose last = lastPoseFromKeyframe();
  if (!elapsed_s)
  {
    return last;
  }
  if (hasWheelMotion(scan))
  {
    return compose(last, between(*last_wheel_pose_, *scan.wheel_pose));
  }
  return previous_motion_ ?
    compose(last, scaledMotion(previous_motion_->motion,
      *elapsed_s / previous_motion_->duration_s)) : last;
}

std::vector<double> Odometry::stillScan(const StampedScan& scan) const
{
  if (!previous_motion_)
  {
    return scan.ranges;
  }
  const Pose velocity = velocityOf(previous_motion_->motion);
  const double duration_s = previous_motion_->duration_s;
  return scanFromOnePose(scan.ranges, {velocity.x / duration_s,
    velocity.y / duration_s, velocity.heading / duration_s}, scan.ray_times);
}

bool Odometry::isPlausible(const Pose& motion, double elapsed_s) const
{
  const bool is_too_fast = settings_.max_speed_m_s > 0.0 &&
    std::hypot(motion.x, motion.y) > settings_.max_speed_m_s * elapsed_s;
  const bool turns_too_fast = settings_.max_turn_rate_rad_s > 0.0 &&
    std::abs(motion.heading) > settings_.max_turn_rate_rad_s * elapsed_s;
  return !is_too_fast && !turns_too_fast;
}

bool Odometry::isUsable(const std::optional<MatchedPose>& match,
  const std::optional<double>& elapsed_s) const
{
  return match && (!elapsed_s || isPlausible(
    between(last_pose_, compose(keyframes_.front().pose, match->pose)),
    *elapsed_s));
}

bool Odometry::isWithinReach(const Pose& start, const Pose& pose) const
{
  return std::abs(pose.x - start.x) <= settings_.match_reach_m &&
    std::abs(pose.y - start.y) <= settings_.match_reach_m &&
    std::abs(wrapAngle(pose.heading - start.heading)) <=
      settings_.match_reach_rad;
}

}  // namespace chord_localisation
