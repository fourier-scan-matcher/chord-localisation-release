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

#ifndef CHORD_LOCALISATION_JOINT_ESTIMATOR_HPP
#define CHORD_LOCALISATION_JOINT_ESTIMATOR_HPP

#include <cstddef>
#include <functional>
#include <optional>
#include <random>
#include <span>
#include <vector>

#include <Eigen/Core>

#include "chord_localisation/geometry.hpp"
#include "chord_localisation/harmonics.hpp"

namespace chord_localisation
{

/** @brief What the acceptance test takes of the absolute range differences. */
enum class Spread
{
  mean,
  median
};

/** @brief The settings of the joint estimate. */
struct Parameters
{
  /** @brief The highest harmonic matched at each stage, in order. */
  std::vector<std::size_t> schedule{8, 12, 16, 24, 32, 48, 64};
  /** @brief The most steps that one stage takes. */
  std::size_t steps_per_stage{6};

  /** @brief The damping at the start of a stage of the schedule. */
  double damping_start{1e-3};
  /** @brief The factor on the damping after a rejected step. */
  double damping_up{100.0};
  /** @brief The divisor of the damping after a kept step. */
  double damping_down{5.0};
  /** @brief How often one step is solved before a stage of the schedule
   * ends. */
  std::size_t damping_tries{2};
  /** @brief What is added to the diagonal of the linear system. */
  double ridge{1e-12};

  /** @brief A stage of the schedule ends at a step that is shorter than this,
   * in metres, and turns by less than `step_epsilon_heading_rad`. */
  double step_epsilon_xy_m{1e-3};
  /** @brief A stage of the schedule ends at a step that turns by less than
   * this, in radians, and is shorter than `step_epsilon_xy_m`. */
  double step_epsilon_heading_rad{1e-4};

  /** @brief The limit on a range difference, in robust deviations. Two
   * headings fit a scan equally well when their mean absolute range differences
   * lie closer together than this number of deviations of the difference
   * between two such means. */
  double limit_deviations{4.0};
  /** @brief A ray whose range difference lies beyond the limit steers the steps
   * up to the stage before this harmonic. */
  std::size_t far_rays_below_harmonic{16};
  /** @brief The widest angle between two measured rays that is bridged. The
   * missing rays between them count as rays to a straight wall between their
   * end-points. */
  double widest_bridge_rad{0.09};
  /** @brief The bridges hold up to the stage before this harmonic. From this
   * stage on only the measured rays count. */
  std::size_t bridges_below_harmonic{32};

  /** @brief What a match makes of the jumps of a reference, which the ring of
   * an earlier scan has. The search for the heading takes them for walls
   * whatever this says. */
  JumpEdges jump_edges{JumpEdges::unseen};

  /** @brief The most steps of the last stage, which takes the rays within
   * the limit in place of the harmonics. */
  std::size_t last_stage_steps{10};
  /** @brief How often one step of the last stage is solved before the stage
   * ends. The last stage has no damping until a try fails to lower the cost.
   * After such a try the damping is at least that of the start of a stage,
   * times the factor after a rejected step. A kept step divides it as in a
   * stage of the schedule. */
  std::size_t last_stage_tries{4};
  /** @brief The last stage ends at a step shorter than this share of one
   * deviation of the estimate. */
  double last_stage_tolerance{0.1};

  /** @brief The bound around the initial estimate in x and in y, in metres. */
  double bound_xy_m{0.2};
  /** @brief The bound around the initial heading, in radians. */
  double bound_heading_rad{0.786};

  /** @brief What the acceptance test takes. The mean is for a map, the median
   * for scan matching. A match has an acceptance test only when its caller
   * gives the noise of a range difference. */
  Spread acceptance_spread{Spread::mean};
  /** @brief The limit of the acceptance test, in deviations of the noise. */
  double acceptance_deviations{4.0};
  /** @brief What is added to the limit of the acceptance test, in metres. */
  double acceptance_offset_m{0.001};
  /** @brief The most restarts of one match after a failed acceptance test. */
  std::size_t max_restarts{10};
};

/** @brief The result of a match and what it cost. */
struct Estimate
{
  Pose pose;
  /** @brief The virtual scan at the pose. A ray that does not stop at a wall
   * of the reference is missing. So is a ray that meets a one-sided wall from
   * behind, or that stops at a jump that the setting `jump_edges` leaves
   * unseen. */
  std::vector<double> scan;
  /** @brief The mean or the median of the absolute range differences at the
   * pose, whichever the acceptance test takes, in metres. It is infinite when
   * no ray counts there. */
  double spread;
  std::size_t scans_cast;
  /** @brief The starts after a failed acceptance test. */
  std::size_t restarts;
  /** @brief The time spent casting scans, in seconds. */
  double casting_s;
  /** @brief The covariance of the pose in x, y and heading, in square
   * metres, metres times radians and square radians. It says how far the
   * noise of the ranges moves the pose, and it takes the reference as right. A
   * result has none when its limit is 0 or not finite, or when the rays within
   * the limit do not fix the pose. It has none either when one ray alone fixes
   * a direction. So a covariance takes at least four rays. */
  std::optional<Eigen::Matrix3d> covariance{};
};

/** @brief Gives the pose of the next start after the initial estimate. */
using RestartSource = std::function<Pose()>;

/**
 * @brief Matches a scan against one or several references by matching harmonics
 * 0 to K of the scan and of a virtual scan jointly in x, y and heading.
 *
 * A ray that is missing from the scan (see isMissing), or that does not stop at
 * a wall of the reference, takes no part in the match. Neither does a ray that
 * meets a one-sided wall from behind. A ray that stops at a jump of the
 * reference takes no part either, unless the setting `jump_edges` takes the
 * jumps for walls. The search for the heading takes them for walls whatever the
 * setting says. The first stages bridge short runs of missing rays.
 *
 * One pass over the schedule takes its start or the pose at the end of one of
 * its stages, whichever fits the whole scan best, and returns that pose after
 * a last stage has moved it. The last stage takes the rays within the limit
 * in place of the harmonics.
 *
 * No part of a match needs the noise of the ranges. Every limit on a range
 * difference comes from the median of the absolute range differences.
 *
 * An estimator owns a HarmonicTransform, so it belongs to one thread, and two
 * threads need two estimators. Threads may make and destroy their estimators at
 * the same time.
 */
class JointEstimator
{
  public:

  /**
   * @param[in] parameters The settings.
   * @param[in] ray_count  The number of rays of every scan to be matched. It
   * is at least 2 * (K + 1) for the highest harmonic K of the schedule.
   * @throws std::invalid_argument when the number of rays is lower than that.
   */
  JointEstimator(Parameters parameters, std::size_t ray_count);

  /**
   * @brief Returns the estimate of the pose at which a scan was taken.
   *
   * The match starts from the initial estimate, turned to the heading within
   * the bounds at which the scan fits best. When the scan fits equally well at
   * several headings, the one nearest to the initial heading counts. The
   * result comes from the pose that fits the whole scan best among the start
   * and the ends of the stages.
   *
   * With the noise of a range difference the match has an acceptance test. It
   * starts again from another pose when the result fails the test. When the
   * results of all restarts fail too, it returns the one with the least
   * spread. Without the noise the match has no test and no restart.
   *
   * It returns no result when no start ends at a pose where a ray counts. It
   * returns none either when the initial estimate lies outside the reference,
   * unless that is the ring of an earlier scan with a gap. Around such a ring
   * the initial estimate and the result may lie anywhere.
   *
   * @param[in] scan      A whole-turn scan, with as many rays as the
   * estimator was made for.
   * @param[in] reference The map, or the ring of end-points of another scan.
   * @param[in] initial   The initial estimate. The bounds lie around it.
   * @param[in] range_difference_m The standard deviation of the noise on a
   * range difference, in metres, when the caller knows it. Only the
   * acceptance test uses it.
   * @param[in] restarts  Gives the poses of the starts after a failed
   * acceptance test. Each lies within the bounds, and inside the reference
   * unless that is a ring with a gap, because a start may be returned as it is.
   * It may be empty when the match has no noise, since no pose is then taken
   * from it.
   * @throws std::invalid_argument when the scan has another number of rays
   * than the estimator was made for. Every match and every pass does so.
   */
  std::optional<Estimate> match(std::span<const double> scan,
    const Reference& reference, const Pose& initial,
    std::optional<double> range_difference_m, const RestartSource& restarts);

  /**
   * @brief Matches a scan against several references at once, as the other
   * match does against one.
   *
   * @param[in] scan       A whole-turn scan.
   * @param[in] references The rings of earlier scans, at their poses in one
   * frame. There is at least one. With more than one, the estimate lies inside
   * the first one, as `isInsideOneOfSeveral` says, so that is the ring of the
   * latest scan. An initial estimate outside it has no result, also when the
   * ring has a gap. A reference takes
   * no part at a pose outside it. A wall counts on a ray when it lies at most a
   * margin nearer than the farthest wall there. The margin is the limit on the
   * range differences that the search for the heading finds.
   * @param[in] initial    The initial estimate. The bounds lie around it.
   * @param[in] range_difference_m The standard deviation of the noise on a
   * range difference, in metres, when the caller knows it. Only the
   * acceptance test uses it.
   * @param[in] restarts   Gives the poses of the starts after a failed
   * acceptance test. With more than one reference, a pose outside the first one
   * is left out and the next one is taken, so some have to lie inside it.
   */
  std::optional<Estimate> match(std::span<const double> scan,
    std::span<const Reference> references, const Pose& initial,
    std::optional<double> range_difference_m, const RestartSource& restarts);

  /**
   * @brief Returns the estimate that one pass over the schedule finds, with no
   * acceptance test.
   *
   * @param[in] scan      A whole-turn scan.
   * @param[in] reference The map, or the ring of end-points of another scan.
   * @param[in] start     The pose at which the steps begin. It lies inside
   * the reference, unless that is a ring with a gap.
   * @param[in] centre    The pose around which the bounds lie.
   */
  Estimate solve(std::span<const double> scan, const Reference& reference,
    const Pose& start, const Pose& centre);

  private:

  /** @brief Runs one pass over the schedule against several references, with
   * a margin between their walls in metres. */
  Estimate solve(std::span<const double> scan,
    std::span<const Reference> references, const Pose& start,
    const Pose& centre, double margin_m);

  Parameters parameters_;
  HarmonicTransform transform_;
};

/**
 * @brief Returns the ring of end-points of a whole-turn scan as the reference
 * of another scan.
 *
 * A run of missing rays gets an edge that counts as a wall when it spans at
 * most `widest_bridge_rad`, from the measured ray before it to the one after
 * it. A wider run leaves a gap, which stops no ray, because the walls of the
 * ring are one-sided. A pose may therefore lie outside a ring with a gap. In
 * every such run the sensor is a vertex of the ring between the two end-points,
 * so that the ring encloses what the scan saw and nothing else. The edge
 * between two rays is a jump when the range changes by more than
 * `limit_deviations` robust deviations of the change that the noise of the scan
 * alone gives, beyond the larger change of the same sign beside it.
 *
 * @param[in] ranges     The scan.
 * @param[in] pose       The pose at which the scan was taken.
 * @param[in] parameters The settings of the estimate, which give the
 * figures above.
 */
Reference scanToReference(std::span<const double> ranges, const Pose& pose,
  const Parameters& parameters);

/**
 * @brief Returns a source of poses drawn evenly within the bounds of the
 * parameters around the initial estimate. Each pose lies inside the reference,
 * unless that is the ring of an earlier scan with a gap.
 *
 * The source refers to the reference and to the engine, which must outlive it.
 * A call of it never returns when each pose has to lie inside the reference and
 * no pose within the bounds does.
 */
RestartSource uniformRestarts(const Pose& initial, const Reference& reference,
  const Parameters& parameters, std::mt19937_64& engine);

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_JOINT_ESTIMATOR_HPP
