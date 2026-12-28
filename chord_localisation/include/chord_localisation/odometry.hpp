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

#ifndef CHORD_LOCALISATION_ODOMETRY_HPP
#define CHORD_LOCALISATION_ODOMETRY_HPP

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

/** @brief Returns the pose that `motion` leads to when it starts at `pose`. */
Pose compose(const Pose& pose, const Pose& motion);

/** @brief Returns the motion that leads from one pose to another. */
Pose between(const Pose& from, const Pose& to);

/** @brief The settings of the keyframe odometry. */
struct OdometrySettings
{
  /** @brief A scan becomes the keyframe when its match lies this far from
   * the keyframe, in metres, or is turned by this angle, in radians. */
  double keyframe_distance_m{0.0};
  double keyframe_angle_rad{0.0};
  /** @brief The most keyframes that a scan is matched against at once. It is
   * at least 1. */
  std::size_t keyframe_count{1};
  /** @brief Starts a match from the last pose, moved by the previous motion.
   * Without it, a match starts at the pose of the newest keyframe. The previous
   * motion is continued for as long as no scan came, so after a gap in which
   * the sensor slowed down the start lies too far on. */
  bool start_from_previous_motion{false};
  /** @brief Starts a match from the last pose, moved by the motion of the wheel
   * odometry since the last scan that was not refused. A match for which that
   * motion is not known starts as `start_from_previous_motion` says. When the
   * match from that motion has no result, the scan is matched once more from
   * the last pose itself. */
  bool start_from_wheel_odometry{false};
  /** @brief The fastest motion that a match may have. 0 sets no limit. */
  double max_speed_m_s{0.0};
  double max_turn_rate_rad_s{0.0};
};

/** @brief One scan with its time. */
struct StampedScan
{
  double stamp_s;
  /** @brief The ranges of a whole turn, as the matcher takes them. */
  std::vector<double> ranges;
  /** @brief The pose of the sensor at the scan, by the wheel odometry. */
  std::optional<Pose> wheel_pose;
};

/** @brief A scan that others are matched against. */
struct Keyframe
{
  std::vector<double> scan;
  Pose pose;
};

/**
 * @brief Matches a scan against the last keyframes and returns its pose in the
 * frame of the newest one. The arguments are the scan, the keyframes from the
 * newest to the oldest, in the frame of the newest, and the pose at which the
 * match starts. It returns nothing when the match has no result.
 */
using KeyframeMatch = std::function<std::optional<Pose>(
  const std::vector<double>&, const std::vector<Keyframe>&, const Pose&)>;

/** @brief Returns whether later scans can be matched against a scan. */
using KeyframeCheck = std::function<bool(const std::vector<double>&)>;

/** @brief Why a scan gets no pose. */
enum class NoPose
{
  /** @brief It is the first scan, so there was nothing to match it against. */
  first_scan,
  /** @brief There is nothing to match it against, and it cannot become the
   * first keyframe either. The next scan is taken as if this one had not
   * come. */
  unfit_first_scan,
  /** @brief Its match has no result. */
  no_match,
  /** @brief Its match moves faster than the limits. */
  too_fast
};

/**
 * @brief Keyframe odometry with any matcher.
 *
 * A match starts at the pose of the newest keyframe, unless a setting asks for
 * a motion. Then it starts from the last pose, moved by the motion since the
 * last scan that was not refused. This motion comes from the wheel odometry
 * when the setting `start_from_wheel_odometry` asks for it and both scans have
 * a wheel pose. Otherwise, with the setting `start_from_previous_motion`, it is
 * the previous motion, continued at the same speed and turning rate for the
 * time between the two scans.
 *
 * A match that asks for a motion starts from the last pose itself while no
 * motion is known. There is none before the second match, after a match with no
 * result, and after a call of `forgetMotion`. A scan whose stamp is not later
 * than that of the last scan with a pose gives no time between the two, as when
 * a drive is played again from its beginning. Its match uses no motion and no
 * limit, and the scans after it are timed from it.
 *
 * The motion of the wheels can lead out of sight of the keyframe, as when the
 * wheel odometry begins anew elsewhere, or when the sensor went into another
 * room without a scan. The scan is then matched from the last pose instead, so
 * the odometry goes on, but it loses what the sensor moved meanwhile beyond the
 * reach of the matcher. `leftWheelsOut` tells of such a scan.
 *
 * A scan becomes a keyframe only when later scans can be matched against it.
 * One that cannot still gets its pose, and the keyframe before it stays.
 */
class Odometry
{
  public:

  /**
   * @param[in] settings        The settings.
   * @param[in] match           Matches a scan against the keyframes.
   * @param[in] can_be_keyframe Says which scans may become a keyframe. For a
   * matcher that starts inside the ring of the keyframe, `goesAroundSensor` of
   * `scan_layout.hpp` is the answer.
   */
  Odometry(const OdometrySettings& settings, KeyframeMatch match,
    KeyframeCheck can_be_keyframe);

  /**
   * @brief Takes the next scan and returns the pose of the sensor in the
   * frame of the first scan.
   *
   * It returns nothing for the first scan, for a match with no result, and for
   * a match that moves faster than the limits. After such a match the next
   * scan is matched as if this one had not come, but a match with no result
   * also makes the odometry forget the previous motion.
   */
  std::optional<Pose> process(const StampedScan& scan);

  /** @brief Forgets the previous motion, for when the sensor may have moved
   * otherwise since. The motion of the wheel odometry is not forgotten, since
   * the wheels also know what the sensor did meanwhile. When that motion leads
   * to no result, the match starts from the last pose. */
  void forgetMotion();

  /** @brief Returns whether the last scan got its pose from a match that left
   * the wheels out, because the match from their motion had no result. */
  bool leftWheelsOut() const;

  /** @brief Returns why the last scan got no pose. It returns nothing when that
   * scan got one, or when no scan has come yet. */
  std::optional<NoPose> reasonForNoPose() const;

  private:

  /** @brief A motion and the time it took, which is above 0. */
  struct TimedMotion
  {
    Pose motion;
    double duration_s;
  };

  /** @brief Makes a scan the newest keyframe, and forgets the oldest one when
   * there are too many. */
  void addKeyframe(const std::vector<double>& scan, const Pose& pose);

  /** @brief Returns the keyframes in the frame of the newest one. */
  std::vector<Keyframe> keyframesFromNewest() const;

  /** @brief Returns whether the wheels are to be used and give the motion since
   * the last scan with a pose. */
  bool hasWheelMotion(const StampedScan& scan) const;

  /** @brief Returns the last pose in the frame of the newest keyframe. */
  Pose lastPoseFromKeyframe() const;

  /** @brief Returns the pose at which the match of a scan starts, in the frame
   * of the newest keyframe. The time is that since the last scan with a pose,
   * when it is known. */
  Pose startOf(const StampedScan& scan,
    const std::optional<double>& elapsed_s) const;

  /** @brief Returns whether the sensor can make a motion in a time. */
  bool isPlausible(const Pose& motion, double elapsed_s) const;

  OdometrySettings settings_;
  KeyframeMatch match_;
  KeyframeCheck can_be_keyframe_;
  /** @brief The keyframes from the newest to the oldest, in the frame of the
   * first scan. */
  std::vector<Keyframe> keyframes_;
  Pose last_pose_{};
  double last_stamp_s_{};
  std::optional<Pose> last_wheel_pose_;
  std::optional<TimedMotion> previous_motion_;
  std::optional<NoPose> reason_for_no_pose_;
  bool left_wheels_out_{};
};

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_ODOMETRY_HPP
