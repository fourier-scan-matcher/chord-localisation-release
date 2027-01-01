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
#include <span>
#include <vector>

#include "chord_localisation/geometry.hpp"
#include "chord_localisation/scan_layout.hpp"

namespace chord_localisation
{

struct Estimate;
struct Parameters;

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
   * the last pose itself. The class comment says when else that happens. */
  bool start_from_wheel_odometry{false};
  /** @brief The fastest motion that a match may have. 0 sets no limit. */
  double max_speed_m_s{0.0};
  double max_turn_rate_rad_s{0.0};
  /** @brief Corrects a scan for the previous motion, during which the scanner
   * turned, before its match. */
  bool corrects_sweep{false};
  /** @brief A scan also becomes the keyframe when the overlap of its match, as
   * `MatchedPose` gives it, is below this share. 0 switches this rule off. */
  double keyframe_overlap{0.0};
  /** @brief The first keyframe has a range on at least this share of the rays
   * of its sensor. The class comment says which other scan can be the first
   * one. 0 switches this rule off. */
  double keyframe_seen_share{0.5};
  /** @brief A scan replaces the keyframe only when it has at least this share
   * of the number of ranges of the newest keyframe. 0 switches this rule
   * off. */
  double keyframe_replacement_share{0.518};
  /** @brief How far a match can move its start along x and along y, in metres,
   * and turn it, in radians. The class comment says what these two decide. With
   * 0 a match reaches no pose but its start. */
  double match_reach_m{0.0};
  double match_reach_rad{0.0};
};

/** @brief One scan with its time. */
struct StampedScan
{
  double stamp_s;
  /** @brief The ranges of a whole turn, as the matcher takes them. */
  std::vector<double> ranges;
  /** @brief The pose of the sensor at the scan, by the wheel odometry. */
  std::optional<Pose> wheel_pose;
  /** @brief When the rays were taken, counted from the instant whose pose the
   * odometry returns. */
  RayTimes ray_times{};
  /** @brief How many of the rays lie in the field of view of the sensor, as
   * `WholeTurnScan` gives it. 0 stands for all of them. */
  std::size_t rays_in_view{0};
};

/** @brief A scan that others are matched against. */
struct Keyframe
{
  std::vector<double> scan;
  Pose pose;
};

/** @brief The result of a match. A pose alone converts to one, and the other
 * values then have their defaults. */
struct MatchedPose
{
  /** @brief Takes a pose alone. It is implicit, so that a match function may
   * return a pose. */
  MatchedPose(const Pose& matched);

  /** @brief The pose in the frame of the newest keyframe. */
  Pose pose;
  /** @brief The share of the rays of the scan with a range that count at the
   * pose. */
  double overlap{1.0};
  /** @brief The uncertainty of the overlap. Two matches of a scan have
   * different overlaps when these differ by more than the root of the sum of
   * the squares of the two margins. */
  double overlap_margin{0.0};
  /** @brief The median of the absolute range differences at the pose, in
   * metres, over all the rays of the scan that have a range. A ray that finds
   * no wall counts as the largest difference. The value is therefore infinite
   * when fewer than half of those rays count, so that a match of a few rays
   * never beats one of many. A lower value is a better fit. */
  double spread_m{0.0};
  /** @brief The uncertainty of the spread, in metres, which counts as that of
   * the overlap does. It is 0 for an infinite spread. */
  double spread_margin_m{0.0};
  /** @brief Whether the match started outside the area that the newest keyframe
   * saw. */
  bool starts_outside{false};
};

/**
 * @brief Returns the result of a match of `JointEstimator` as the odometry
 * takes it. The margins are `limit_deviations` deviations, which come from the
 * scan itself. The page `doc/chord_maintenance.md` gives the formulas.
 *
 * @param[in] scan           The scan that was matched. It has a measured ray.
 * @param[in] estimate       The result of its match.
 * @param[in] starts_outside Whether the match started outside the area that the
 * newest keyframe saw.
 * @param[in] parameters     The settings of the match.
 */
MatchedPose matchedPoseOf(std::span<const double> scan,
  const Estimate& estimate, bool starts_outside, const Parameters& parameters);

/** @brief Returns whether a match fits a scan better than another match of the
 * same scan, by more than the uncertainty of the two. The one with the lower
 * spread fits better. When both spreads are infinite it is the one with the
 * higher overlap. */
bool isBetterFit(const MatchedPose& match, const MatchedPose& other);

/**
 * @brief Matches a scan against the last keyframes and returns its pose in the
 * frame of the newest one, with what the match says about it. The arguments are
 * the scan, the keyframes from the newest to the oldest, in the frame of the
 * newest, and the pose at which the match starts. It returns nothing when the
 * match has no result.
 */
using KeyframeMatch = std::function<std::optional<MatchedPose>(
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
  /** @brief It has a match with a result, and each one moves faster than the
   * limits. */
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
 * a drive is played again from its beginning. Such a scan is matched as it
 * came. Its match uses no motion and no limit, and the scans after it are timed
 * from it.
 *
 * A motion can lead outside the area that the newest keyframe saw, as when the
 * wheel odometry begins anew elsewhere, or when the sensor went into another
 * room without a scan. A match from there may have no result. When the keyframe
 * did not see a whole turn, the match may also have a wrong result near its
 * start. When it has a result and says that it started outside that area, the
 * scan is matched from the last pose too. When a match from the motion of the
 * wheels has no result, the scan is matched from the last pose as well.
 *
 * Of two matches, one that moves faster than the limits is left out. The first
 * one is kept unless the second fits better, as `isBetterFit` says. Where the
 * scan does not fix the position, as in a bare corridor, both fit equally well,
 * and the motion is kept.
 *
 * The odometry goes on from a match that started from the last pose, but it
 * loses what the sensor moved meanwhile beyond the reach of the matcher. That
 * is so when the pose of the match lies out of reach of the start of the first
 * one, which is further away than `match_reach_m` along x or along y, or turned
 * by more than `match_reach_rad`. `leftWheelsOut` and `leftPreviousMotionOut`
 * tell of such a scan. `leftWheelsOut` also tells of one whose first match had
 * no result. When both matches have a result, a pose within that reach agrees
 * with the motion as far as a match can tell, and neither of them tells of it.
 *
 * A scan becomes a keyframe only when later scans can be matched against it.
 * The first keyframe also has to see the share `keyframe_seen_share` of the
 * rays of its sensor, or to go around the sensor, as `goesAroundSensor` says.
 * So a sensor that is covered at its first scans waits. A later keyframe needs
 * at least the share `keyframe_replacement_share` of the number of ranges of
 * the newest one. So a sensor keeps its keyframe while something covers most of
 * it, and still takes new ones when it drives into an open place, where its
 * scans lose their ranges little by little. A scan that does not become the
 * keyframe still gets its pose, and the keyframe before it stays.
 */
class Odometry
{
  public:

  /**
   * @param[in] settings        The settings.
   * @param[in] match           Matches a scan against the keyframes.
   * @param[in] can_be_keyframe Says which scans may become a keyframe at all.
   * For a matcher that takes the ring of the keyframe from `scanToReference`,
   * `hasWall` of that ring is the answer.
   */
  Odometry(const OdometrySettings& settings, KeyframeMatch match,
    KeyframeCheck can_be_keyframe);

  /**
   * @brief Takes the next scan and returns the pose of the sensor in the
   * frame of the first scan.
   *
   * It returns nothing for the first scan, for a scan of which no match has a
   * result, and for a scan of which every match with a result moves faster than
   * the limits. After the last two the next scan is matched as if this one had
   * not come, but a scan without any result also makes the odometry forget the
   * previous motion.
   */
  std::optional<Pose> process(const StampedScan& scan);

  /** @brief Forgets the previous motion, for when the sensor may have moved
   * otherwise since. The motion of the wheel odometry is not forgotten, since
   * the wheels also know what the sensor did meanwhile. */
  void forgetMotion();

  /** @brief Returns whether the last scan got its pose from its second match,
   * which started from the last pose. */
  bool keptSecondMatch() const;

  /** @brief Returns whether the last scan got its pose from its second match,
   * and that pose lies out of reach of the start from the previous motion. */
  bool leftPreviousMotionOut() const;

  /** @brief Returns whether the last scan got its pose from its second match,
   * and the match from the wheels had no result or that pose lies out of reach
   * of its start. */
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

  /** @brief Returns whether a scan may be the first keyframe. */
  bool canBeFirstKeyframe(const StampedScan& scan) const;

  /** @brief Returns whether a scan may take the place of the newest
   * keyframe. */
  bool canReplaceKeyframe(const std::vector<double>& scan) const;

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

  /** @brief Returns a scan as the sensor would have taken it standing still, by
   * the previous motion. */
  std::vector<double> stillScan(const StampedScan& scan) const;

  /** @brief Returns whether the sensor can make a motion in a time. */
  bool isPlausible(const Pose& motion, double elapsed_s) const;

  /** @brief Returns whether a match has a result to which the sensor can have
   * moved since the last scan with a pose. The time is that since then, and
   * there is no limit when it is not known. */
  bool isUsable(const std::optional<MatchedPose>& match,
    const std::optional<double>& elapsed_s) const;

  /** @brief Returns whether a match can lead from a start to a pose. */
  bool isWithinReach(const Pose& start, const Pose& pose) const;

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
  bool kept_second_match_{};
  bool left_previous_motion_out_{};
  bool left_wheels_out_{};
};

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_ODOMETRY_HPP
