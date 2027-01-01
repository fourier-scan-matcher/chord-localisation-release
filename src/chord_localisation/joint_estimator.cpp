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

#include "chord_localisation/joint_estimator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/LU>

namespace chord_localisation
{

namespace
{

/** @brief A harmonic is a real and an imaginary part, stored in that order. */
constexpr Eigen::Index parts_per_harmonic = 2;

/** @brief The weight of harmonics 1 to K in the cost. Harmonic 0 has weight
 * 1. */
constexpr double upper_harmonic_weight = 2.0;

/** @brief The samples that one period of a harmonic needs. */
constexpr std::size_t samples_per_period = 2;

/** @brief The linear system of a step without damping, `matrix * step =
 * right_side`. */
struct NormalEquations
{
  Eigen::Matrix3d matrix;
  Eigen::Vector3d right_side;
};

/** @brief The costs of the current pose and of a trial, taken over the same
 * rays. */
struct StepCosts
{
  double before;
  double after;
};

/** @brief Returns the pose within the bounds around a centre that is nearest
 * to a pose. */
Pose clampToBounds(const Pose& pose, const Pose& centre,
  const Parameters& parameters)
{
  const double bound_xy = parameters.bound_xy_m;
  const double bound_heading = parameters.bound_heading_rad;
  const double turn = wrapAngle(pose.heading - centre.heading);
  return {
    std::clamp(pose.x, centre.x - bound_xy, centre.x + bound_xy),
    std::clamp(pose.y, centre.y - bound_xy, centre.y + bound_xy),
    wrapAngle(
      centre.heading + std::clamp(turn, -bound_heading, bound_heading))};
}

/** @brief Returns whether a match against references may take a pose. It may
 * take one outside the first reference only when that is the only one and has
 * one-sided walls and a gap. */
bool isAllowed(const Pose& pose, std::span<const Reference> references)
{
  const Reference& first = references.front();
  if (references.size() > 1)
  {
    return isInsideOneOfSeveral(pose, first);
  }
  const bool may_lie_outside = first.one_sided && !first.gaps.empty();
  return may_lie_outside || isInside(pose, first);
}

/** @brief Moves the values that meet a condition to the front, and returns how
 * many there are. It has no branch on a value. */
template <typename Condition>
std::size_t moveToFront(std::span<double> values, Condition condition)
{
  std::size_t count = 0;
  for (double& value : values)
  {
    const double moved = value;
    value = values[count];
    values[count] = moved;
    count += condition(moved) ? 1 : 0;
  }
  return count;
}

/** @brief Reorders the values as `std::nth_element` does, so that the value at
 * a rank is the one that sorting would put there. On range differences it
 * takes less time, because the processor has no branch to guess. */
void placeRank(std::span<double> values, std::size_t rank)
{
  while (true)
  {
    const double first = values.front();
    const double middle = values[values.size() / 2];
    const double pivot = std::max(std::min(first, middle),
      std::min(std::max(first, middle), values.back()));
    std::size_t split = moveToFront(values,
      [pivot](double value) { return value < pivot; });
    if (split == 0)
    {
      split = moveToFront(values,
        [pivot](double value) { return !(value > pivot); });
      if (rank < split)
      {
        return;
      }
    }
    if (rank < split)
    {
      values = values.first(split);
    }
    else
    {
      values = values.subspan(split);
      rank -= split;
    }
  }
}

/** @brief Returns the median, and reorders the values. That of no value is
 * infinite. */
double median(std::span<double> values)
{
  if (values.empty())
  {
    return std::numeric_limits<double>::infinity();
  }
  const std::size_t middle = values.size() / 2;
  placeRank(values, middle);
  if (values.size() % 2 == 1)
  {
    return values[middle];
  }
  return 0.5 * (std::ranges::max(values.first(middle)) + values[middle]);
}

/**
 * @brief Returns how the range of every ray changes with x, y and the heading,
 * from the slopes of its scan and the heading of the sensor.
 *
 * @details The change with x and y is `-u + t * v`, where u is the unit vector
 * of the ray, v is u after a quarter turn to the left and t is the relative
 * slope. The change with the heading is the slope. The slopes are those that
 * `limitedSlopes` gives.
 */
std::vector<Eigen::Vector3d> rangeDerivatives(const ScanSlopes& slopes,
  double heading)
{
  const std::vector<Point>& directions = rayDirections(slopes.range.size());
  const double axis_x = -std::cos(heading);
  const double axis_y = -std::sin(heading);
  std::vector<Eigen::Vector3d> derivatives(directions.size());
  for (std::size_t ray = 0; ray < directions.size(); ++ray)
  {
    const Point& direction = directions[ray];
    const double cosine = axis_x * direction.x - axis_y * direction.y;
    const double sine = axis_y * direction.x + axis_x * direction.y;
    const double relative = slopes.relative[ray];
    derivatives[ray] = {-cosine - relative * sine, -sine + relative * cosine,
      slopes.range[ray]};
  }
  return derivatives;
}

/** @brief Returns the ray of a whole turn that a number of rays from ray 0
 * lands on, for any number. */
std::ptrdiff_t wrappedRay(std::ptrdiff_t rays, std::ptrdiff_t ray_count)
{
  return ((rays % ray_count) + ray_count) % ray_count;
}

/** @brief Returns the real and imaginary parts of harmonics 0 to K, one below
 * the other. */
Eigen::Map<const Eigen::VectorXd> partsOf(
  std::span<const std::complex<double>> harmonics, std::size_t max_harmonic)
{
  return {reinterpret_cast<const double*>(harmonics.data()),
    parts_per_harmonic * static_cast<Eigen::Index>(max_harmonic + 1)};
}

/** @brief Returns the cost of harmonics 0 to K of range differences. */
double costOf(std::span<const std::complex<double>> harmonics,
  std::size_t max_harmonic)
{
  const auto parts = partsOf(harmonics, max_harmonic);
  return parts.head<parts_per_harmonic>().squaredNorm() +
    upper_harmonic_weight *
    parts.tail(parts.size() - parts_per_harmonic).squaredNorm();
}

/** @brief Returns the normal equations of harmonics 0 to K, from the Jacobian
 * and the harmonics of the range differences. */
NormalEquations normalEquations(const HarmonicJacobian& jacobian,
  std::span<const std::complex<double>> harmonics, std::size_t max_harmonic)
{
  const auto parts = partsOf(harmonics, max_harmonic);
  const Eigen::Index upper_count = parts.size() - parts_per_harmonic;
  const Eigen::Map<const Eigen::MatrixX3d, Eigen::Unaligned,
    Eigen::OuterStride<>> rows(
    reinterpret_cast<const double*>(jacobian.data()), parts.size(), 3,
    Eigen::OuterStride<>(parts_per_harmonic * jacobian.rows()));
  const auto first = rows.topRows<parts_per_harmonic>();
  const auto upper = rows.bottomRows(upper_count);
  return {
    first.transpose() * first + upper_harmonic_weight *
      upper.transpose().lazyProduct(upper),
    first.transpose() * parts.head<parts_per_harmonic>() +
      upper_harmonic_weight *
      upper.transpose().lazyProduct(parts.tail(upper_count))};
}

/** @brief Writes the absolute range differences of the rays whose weight is not
 * 0 to the front of a buffer, and returns that part of the buffer. */
std::span<double> absoluteDifferences(std::span<const double> scan,
  std::span<const double> virtual_scan, std::span<const double> weights,
  std::span<double> buffer)
{
  std::size_t count = 0;
  for (std::size_t i = 0; i < scan.size(); ++i)
  {
    buffer[count] = std::abs(scan[i] - virtual_scan[i]);
    count += weights[i] > 0.0 ? 1 : 0;
  }
  return buffer.first(count);
}

/** @brief Returns the mean or the median of absolute range differences, and
 * reorders them. That of no difference is infinite. */
double spreadOf(std::span<double> differences, Spread spread)
{
  if (spread == Spread::median || differences.empty())
  {
    return median(differences);
  }
  return std::reduce(differences.begin(), differences.end()) /
    static_cast<double>(differences.size());
}

/** @brief Adds what a restart of the same match cost to the best result so
 * far, and replaces that result by the one of the restart when the restart has
 * the smaller spread. */
void addRestart(Estimate& best, Estimate& restart)
{
  if (restart.spread < best.spread)
  {
    best.spread = restart.spread;
    best.pose = restart.pose;
    best.scan.swap(restart.scan);
    best.covariance = restart.covariance;
  }
  best.scans_cast += restart.scans_cast;
  best.casting_s += restart.casting_s;
  ++best.restarts;
}

/** @brief One pass over the schedule, with the buffers that its steps share. */
class SchedulePass
{
  public:

  /** @param[in] margin_m The margin between the walls of several references,
   * in metres. */
  SchedulePass(const Parameters& parameters, HarmonicTransform& transform,
    std::span<const double> scan, std::span<const Reference> references,
    const Pose& centre, double margin_m);

  /**
   * @brief Turns a pose within the bounds, in whole steps of the rays, and
   * returns it with the heading at which the scan fits best. Of headings at
   * which it fits equally well, to within the uncertainty of the fit, it takes
   * the one nearest to that of the pose. The limit at the turn with the least
   * mean absolute range difference, before any shift of the position, becomes
   * the margin of every later cast. When no ray counts at any heading, it
   * returns the pose as it is and the margin is 0.
   */
  Pose turnToScan(const Pose& pose);

  /** @brief Returns the margin between the walls of several references, in
   * metres. */
  double margin() const;

  /** @brief Runs the stages of the schedule from a pose, and returns the
   * candidate that fits the whole scan best, after the last stage has moved
   * it. */
  Estimate run(const Pose& start);

  private:

  /** @brief A pose that the pass may return, with its virtual scan. */
  struct Candidate
  {
    Pose pose;
    std::vector<double> scan;
    std::vector<double> known;
    /** @brief The median absolute range difference, in metres. */
    double median_difference_m{};
  };

  /** @brief A turn that the search for the heading compares with others, in
   * steps of the search, with its score. */
  struct ScoredTurn
  {
    std::ptrdiff_t turns;
    /** @brief The mean absolute range difference, in metres. That of no ray is
     * infinite. */
    double score_m;
    /** @brief The number of rays that count after the turn. */
    double ray_count;
  };

  /** @brief Casts a virtual scan, says which of its rays stop at a wall, and
   * adds it to the count and to the time. */
  void cast(const Pose& pose, std::span<double> ranges,
    std::span<double> known, JumpEdges jump_edges);

  /** @brief Returns the absolute differences between the scan and a virtual
   * scan, of the measured rays that stop at a wall. They lie in a buffer that
   * later calls reuse, and the weights become those of these rays. */
  std::span<double> differencesTo(std::span<const double> virtual_scan,
    std::span<const double> known);

  /** @brief Returns the absolute range differences after a turn of the current
   * pose, of the rays that count then. The turn is given by the ray of the
   * virtual scan that ray 0 of the scan then meets. */
  std::span<double> differencesAfterTurn(std::ptrdiff_t first);

  /** @brief Returns the absolute range differences after the same turn and
   * after the shift of the position that fits best to first order. */
  std::span<double> differencesAfterTurnAndShift(std::ptrdiff_t first);

  /** @brief Returns the turn nearest to the current pose among those that fit
   * as well as the best one, each after the shift that fits it best. */
  std::ptrdiff_t nearestOfBest(std::span<const std::ptrdiff_t> candidates,
    std::ptrdiff_t rays_per_turn);

  /** @brief Returns the covariance of the current pose, from the rays within
   * the limit and the matrix of their normal equations, when they give one. */
  std::optional<Eigen::Matrix3d> covariance(const Eigen::Matrix3d& fit_matrix);

  /** @brief Computes the slopes of the virtual scan of the current pose, with
   * jumps cut to the limit. */
  void setSlopes();

  /** @brief Computes how the range of every ray of the virtual scan changes
   * with the current pose, from the slopes of that scan. */
  void setDerivatives();

  /** @brief Returns the limit on the range differences whose median absolute
   * value is given. */
  double limitFor(double median_difference_m) const;

  /** @brief Returns the limit on absolute range differences that comes from
   * the median of those within the limit itself, and reorders them. */
  double settledLimit(std::span<double> differences) const;

  /** @brief Returns the mean over the rays that neither scan misses of the
   * squared range differences to a virtual scan, each cut to the limit. That
   * of no ray is infinite. */
  double cutCost(std::span<const double> virtual_scan,
    std::span<const double> known) const;

  /** @brief Runs every stage of the schedule from a pose. That pose and the
   * end of every stage that moved become candidates for the result. */
  void runStages(const Pose& start);

  /** @brief Makes the candidate that fits best the current pose, and its limit
   * the current one. The limit of the cost comes from the candidate with the
   * least median difference. */
  void takeBestCandidate();

  /** @brief Lowers the cut cost of all rays from the current pose, with the
   * limit held at its value there, and computes the covariance. */
  void runLastStage();

  /** @brief Returns whether neither scan misses a ray and its range difference
   * lies within the limit at the current pose. */
  bool isWithinLimit(std::size_t ray) const;

  /** @brief Returns the normal equations of the rays whose range difference
   * lies within the limit at the current pose. */
  NormalEquations rayEquations() const;

  /**
   * @brief Tries the step that the equations give, with more damping after
   * every try that does not lower the cost, and returns whether the pose has
   * moved. `isShort` says whether a movement in x, y and heading is so short
   * that the stage ends, and `costsOfTrial` gives the costs that the trial scan
   * is judged by, from the cost of the current pose. After a failed try the
   * damping is at least `least_retry_damping` times the factor on it.
   */
  template <typename IsShort, typename CostsOfTrial>
  bool dampedStep(const NormalEquations& equations, std::size_t tries,
    double least_retry_damping, double& damping, double& cost,
    IsShort isShort, CostsOfTrial costsOfTrial);

  /** @brief Returns the costs of harmonics 0 to K at the current pose and at
   * the trial, from the cost at the current pose. A ray that has no range at
   * the trial takes no part in either. */
  StepCosts costsOfTrial(double cost, std::size_t max_harmonic);

  /** @brief Makes a pose the current one, and takes its virtual scan out of
   * the two buffers. */
  void moveTo(const Pose& pose, std::vector<double>& scan,
    std::vector<double>& known);

  /** @brief Fills the missing rays of the scan that lie on a bridge. */
  void bridgeMissingRays();

  /** @brief Gives weight 1 to the rays that count at the current pose and
   * weight 0 to the others. A ray counts when it was measured, or lies on a
   * bridge while those hold, and stops at a wall. */
  void weighRays(bool with_bridges);

  /** @brief Computes the harmonics of the limited differences between the
   * scan and a virtual scan, each multiplied by the weight of its ray. */
  void computeDifferences(std::span<const double> virtual_scan,
    std::span<const double> weights,
    std::span<std::complex<double>> harmonics);

  /** @brief Computes the Jacobian of the limited range differences at the
   * current pose. A far ray, whose difference lies beyond the limit, is left
   * out of it or counts as if it were not limited. */
  void linearise(bool without_far_rays);

  /** @brief Computes the limit on the range differences at the current pose. */
  void setLimit();

  /** @brief Tries to lower the cost of harmonics 0 to K, and returns whether
   * the pose has moved. */
  bool step(std::size_t max_harmonic, double& damping);

  /** @brief Returns the pose after the step that the equations give with a
   * damping, clamped to the bounds. */
  Pose trialPose(const NormalEquations& equations, double damping) const;

  const Parameters& parameters_;
  HarmonicTransform& transform_;
  std::span<const Reference> references_;
  Pose centre_;
  /** @brief The margin between the walls of several references. A pass casts
   * every scan after the search for the heading with the same one, so that its
   * costs compare. */
  double margin_m_;

  /** @brief The scan with its bridges, and with 0 for every other missing
   * ray. */
  std::vector<double> scan_;
  /** @brief 0 for every missing ray of the scan and 1 for every other. */
  std::vector<double> measured_;
  /** @brief 1 for every measured ray and every ray on a bridge, 0 for every
   * other. */
  std::vector<double> bridged_;
  bool has_bridges_;
  /** @brief 1 for every ray that stops at a wall at the current pose and 0 for
   * every other. */
  std::vector<double> known_;
  std::vector<double> weights_;

  /** @brief The current pose and its virtual scan, with what the pass has
   * cost so far. */
  Estimate estimate_;
  std::vector<Candidate> candidates_;
  /** @brief The limit on a range difference, in metres. The search for the
   * heading sets it, then the stages at every pose that they reach, and last
   * the choice of the pose. The last stage keeps it. */
  double limit_;
  HarmonicJacobian jacobian_;
  std::vector<double> trial_scan_;
  std::vector<double> trial_known_;
  std::vector<double> ray_values_;
  ScanSlopes slopes_;
  /** @brief How the range of every ray of the virtual scan changes with x, y
   * and the heading. */
  std::vector<Eigen::Vector3d> derivatives_;
  std::vector<std::complex<double>> difference_harmonics_;
  std::vector<std::complex<double>> trial_harmonics_;
};

SchedulePass::SchedulePass(const Parameters& parameters,
  HarmonicTransform& transform, std::span<const double> scan,
  std::span<const Reference> references, const Pose& centre, double margin_m)
: parameters_(parameters),
  transform_(transform),
  references_(references),
  centre_(centre),
  margin_m_(margin_m),
  scan_(scan.begin(), scan.end()),
  measured_(scan.size()),
  has_bridges_(false),
  known_(scan.size()),
  weights_(scan.size()),
  estimate_{centre, std::vector<double>(scan.size()), 0.0, 0, 0, 0.0},
  limit_(std::numeric_limits<double>::infinity()),
  trial_scan_(scan.size()),
  trial_known_(scan.size()),
  ray_values_(scan.size()),
  slopes_{std::vector<double>(scan.size()), std::vector<double>(scan.size())}
{
  if (scan.size() != transform.rayCount())
  {
    throw std::invalid_argument(
      "The scan has another number of rays than the estimator.");
  }
  std::ranges::transform(scan, measured_.begin(),
    [](double range) { return isMissing(range) ? 0.0 : 1.0; });
  std::ranges::replace_if(scan_, isMissing, 0.0);
  bridged_ = measured_;
  bridgeMissingRays();

  const std::size_t harmonic_count =
    std::ranges::max(parameters.schedule) + 1;
  difference_harmonics_.resize(harmonic_count);
  trial_harmonics_.resize(harmonic_count);
}

/**
 * @details The virtual scan of a turned pose is the one of the pose itself with
 * its rays moved on, so one cast gives the scan at every heading. The first
 * score of a turn is the mean absolute range difference. Every turn at which
 * that score is a minimum, and the pose as it is, get a second score after the
 * shift of the position that fits them best. The second scores choose the turn.
 * The page `doc/chord_maintenance.md` gives the reasons.
 */
Pose SchedulePass::turnToScan(const Pose& pose)
{
  estimate_.pose = pose;
  cast(pose, estimate_.scan, known_, JumpEdges::walls);
  const auto rays_per_turn = static_cast<std::ptrdiff_t>(scan_.size() /
    (samples_per_period * difference_harmonics_.size()));
  const double turn_rad = 2.0 * std::numbers::pi *
    static_cast<double>(rays_per_turn) / static_cast<double>(scan_.size());
  const std::ptrdiff_t most_turns =
    static_cast<std::ptrdiff_t>(parameters_.bound_heading_rad / turn_rad);
  const auto firstRayOf = [&](std::ptrdiff_t turns)
  {
    return wrappedRay(turns * rays_per_turn, std::ssize(scan_));
  };

  std::vector<double> scores;
  for (std::ptrdiff_t turns = -most_turns; turns <= most_turns; ++turns)
  {
    scores.push_back(
      spreadOf(differencesAfterTurn(firstRayOf(turns)), Spread::mean));
  }
  const auto scoreOf = [&](std::ptrdiff_t turns)
  {
    return scores[static_cast<std::size_t>(turns + most_turns)];
  };
  std::vector<std::ptrdiff_t> candidates;
  for (std::ptrdiff_t turns = -most_turns; turns <= most_turns; ++turns)
  {
    const bool is_minimum =
      (turns == -most_turns || scoreOf(turns) <= scoreOf(turns - 1)) &&
      (turns == most_turns || scoreOf(turns) <= scoreOf(turns + 1));
    if (is_minimum || turns == 0)
    {
      candidates.push_back(turns);
    }
  }

  const std::ptrdiff_t first_turns =
    std::ranges::min_element(scores) - scores.begin() - most_turns;
  limit_ = limitFor(median(differencesAfterTurn(firstRayOf(first_turns))));
  margin_m_ = std::isfinite(limit_) ? limit_ : 0.0;
  setSlopes();
  setDerivatives();

  const std::ptrdiff_t best_turns = nearestOfBest(candidates, rays_per_turn);
  return {pose.x, pose.y,
    wrapAngle(pose.heading + static_cast<double>(best_turns) * turn_rad)};
}

double SchedulePass::margin() const
{
  return margin_m_;
}

void SchedulePass::setSlopes()
{
  limitedSlopes(estimate_.scan, limit_, slopes_);
}

void SchedulePass::setDerivatives()
{
  derivatives_ = rangeDerivatives(slopes_, estimate_.pose.heading);
}

std::span<double> SchedulePass::differencesTo(
  std::span<const double> virtual_scan, std::span<const double> known)
{
  std::ranges::transform(measured_, known, weights_.begin(),
    std::multiplies<>());
  return absoluteDifferences(scan_, virtual_scan, weights_, ray_values_);
}

std::span<double> SchedulePass::differencesAfterTurn(std::ptrdiff_t first)
{
  std::ranges::rotate_copy(estimate_.scan, estimate_.scan.begin() + first,
    trial_scan_.begin());
  std::ranges::rotate_copy(known_, known_.begin() + first,
    trial_known_.begin());
  return differencesTo(trial_scan_, trial_known_);
}

/**
 * @details The shift is the least-squares answer of the range differences,
 * each cut to the limit, to the change of every range with x and with y. It
 * stays within the bound on the position. The differences that are left after
 * the shift are not cut.
 */
std::span<double> SchedulePass::differencesAfterTurnAndShift(
  std::ptrdiff_t first)
{
  const std::ptrdiff_t ray_count = std::ssize(scan_);
  double xx = 0.0;
  double xy = 0.0;
  double yy = 0.0;
  double x_side = 0.0;
  double y_side = 0.0;
  std::ptrdiff_t from = first;
  for (std::ptrdiff_t ray = 0; ray < ray_count; ++ray)
  {
    const double weight = measured_[ray] * known_[from];
    const double difference = weight > 0.0 ?
      std::clamp(scan_[ray] - estimate_.scan[from], -limit_, limit_) : 0.0;
    const double by_x = weight * derivatives_[from].x();
    const double by_y = weight * derivatives_[from].y();
    xx += by_x * by_x;
    xy += by_x * by_y;
    yy += by_y * by_y;
    x_side += by_x * difference;
    y_side += by_y * difference;
    from = from + 1 == ray_count ? 0 : from + 1;
  }
  xx += parameters_.ridge;
  yy += parameters_.ridge;
  const double determinant = xx * yy - xy * xy;
  const double bound_m = parameters_.bound_xy_m;
  const double shift_x_m = determinant > 0.0 ? std::clamp(
    (yy * x_side - xy * y_side) / determinant, -bound_m, bound_m) : 0.0;
  const double shift_y_m = determinant > 0.0 ? std::clamp(
    (xx * y_side - xy * x_side) / determinant, -bound_m, bound_m) : 0.0;

  std::size_t count = 0;
  from = first;
  for (std::ptrdiff_t ray = 0; ray < ray_count; ++ray)
  {
    ray_values_[count] = std::abs(scan_[ray] - estimate_.scan[from] -
      derivatives_[from].x() * shift_x_m - derivatives_[from].y() * shift_y_m);
    count += measured_[ray] * known_[from] > 0.0 ? 1 : 0;
    from = from + 1 == ray_count ? 0 : from + 1;
  }
  return std::span(ray_values_).first(count);
}

/**
 * @details A turn fits as well as the best one when its score lies above the
 * least score by less than a limit, which the page
 * `doc/chord_maintenance.md` derives. Of two turns that are equally
 * near, the one with the lower score counts as the nearer.
 */
std::ptrdiff_t SchedulePass::nearestOfBest(
  std::span<const std::ptrdiff_t> candidates, std::ptrdiff_t rays_per_turn)
{
  const auto differencesAfter = [&](std::ptrdiff_t turns)
  {
    return differencesAfterTurnAndShift(
      wrappedRay(turns * rays_per_turn, std::ssize(scan_)));
  };
  std::vector<ScoredTurn> scored;
  for (const std::ptrdiff_t turns : candidates)
  {
    const std::span<double> differences = differencesAfter(turns);
    scored.push_back({turns, spreadOf(differences, Spread::mean),
      static_cast<double>(differences.size())});
  }
  const ScoredTurn best = *std::ranges::min_element(scored, {},
    [](const ScoredTurn& turn)
    {
      return std::pair(turn.score_m, std::abs(turn.turns));
    });
  const std::span<double> differences = differencesAfter(best.turns);
  const double middle = median(differences);
  std::ranges::transform(differences, differences.begin(),
    [middle](double difference) { return std::abs(difference - middle); });
  const double limit_m = limitFor(median(differences));
  const auto distanceOf = [](const ScoredTurn& turn)
  {
    return std::pair(std::abs(turn.turns), turn.score_m);
  };
  ScoredTurn nearest = best;
  for (const ScoredTurn& turn : scored)
  {
    const double score_limit_m = limit_m *
      std::sqrt(1.0 / turn.ray_count + 1.0 / best.ray_count);
    if (turn.score_m - best.score_m < score_limit_m &&
      distanceOf(turn) < distanceOf(nearest))
    {
      nearest = turn;
    }
  }
  return nearest.turns;
}

/**
 * @details It returns `inverse(A) * B * inverse(A)'`, which the page
 * `doc/chord_maintenance.md` derives. It returns nothing when the rays
 * within the limit do not fix the pose or one ray alone fixes a direction.
 * Both tests compare a share with `least_rest`, below which rounding can have
 * taken more than half of the digits. The first share is the least pivot of
 * the fit matrix over the greatest one. Before it is taken, the heading gets a
 * unit that makes its entry the mean of those of x and y, so that the size of
 * the room does not change the share.
 */
std::optional<Eigen::Matrix3d> SchedulePass::covariance(
  const Eigen::Matrix3d& fit_matrix)
{
  const double least_rest =
    std::sqrt(std::numeric_limits<double>::epsilon());
  Eigen::Vector3d units =
    Eigen::Vector3d::Constant(std::sqrt(fit_matrix(2, 2)));
  units[2] = std::sqrt(fit_matrix.diagonal().head<2>().mean());
  const Eigen::Matrix3d in_one_unit =
    units.asDiagonal() * fit_matrix * units.asDiagonal();
  if (!Eigen::FullPivLU<Eigen::Matrix3d>(in_one_unit).setThreshold(least_rest)
    .isInvertible())
  {
    return std::nullopt;
  }
  const Eigen::Matrix3d fit_inverse = fit_matrix.fullPivLu().inverse();
  std::ranges::transform(scan_, estimate_.scan, trial_scan_.begin(),
    [](double range, double virtual_range)
    {
      return range > 0.0 ? range : virtual_range;
    });
  limitedSlopes(trial_scan_, limit_, slopes_);
  const std::vector<Eigen::Vector3d> scan_derivatives =
    rangeDerivatives(slopes_, estimate_.pose.heading);

  Eigen::Matrix3d bread = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d meat = Eigen::Matrix3d::Zero();
  for (std::size_t ray = 0; ray < scan_.size(); ++ray)
  {
    if (!isWithinLimit(ray))
    {
      continue;
    }
    const Eigen::Vector3d& of_reference = derivatives_[ray];
    const Eigen::Vector3d& of_scan = scan_derivatives[ray];
    const double rest =
      1.0 - of_reference.dot(fit_inverse * of_reference);
    if (rest < least_rest)
    {
      return std::nullopt;
    }
    const double difference = scan_[ray] - estimate_.scan[ray];
    bread += of_reference * of_scan.transpose();
    meat += difference * difference / rest * of_reference *
      of_reference.transpose();
  }
  const Eigen::FullPivLU<Eigen::Matrix3d> factors(bread);
  if (!factors.isInvertible())
  {
    return std::nullopt;
  }
  const Eigen::Matrix3d inverse = factors.inverse();
  return inverse * meat * inverse.transpose();
}

double SchedulePass::limitFor(double median_difference_m) const
{
  return parameters_.limit_deviations * median_to_deviation *
    median_difference_m;
}

/**
 * @details Wrong rays raise the median of all differences, and with it the
 * limit. The limit is therefore taken again from the differences within it,
 * until it falls no further.
 */
double SchedulePass::settledLimit(std::span<double> differences) const
{
  double limit = limitFor(median(differences));
  while (true)
  {
    const std::size_t count = moveToFront(differences,
      [limit](double difference) { return difference <= limit; });
    differences = differences.first(count);
    const double next = limitFor(median(differences));
    if (!(next < limit))
    {
      return limit;
    }
    limit = next;
  }
}

double SchedulePass::cutCost(std::span<const double> virtual_scan,
  std::span<const double> known) const
{
  double sum = 0.0;
  std::size_t count = 0;
  for (std::size_t i = 0; i < scan_.size(); ++i)
  {
    if (measured_[i] * known[i] == 0.0)
    {
      continue;
    }
    const double difference =
      std::clamp(scan_[i] - virtual_scan[i], -limit_, limit_);
    sum += difference * difference;
    ++count;
  }
  return count > 0 ? sum / static_cast<double>(count)
    : std::numeric_limits<double>::infinity();
}

/**
 * @details The candidates are compared by one limit, so that none gains from a
 * wide limit of its own. The limit is that of the candidate with the least
 * median difference, which is the one whose better half of the rays fits
 * closest. That candidate wins when costs are equal, as they all are when it
 * fits without any difference and the limit is 0. The last stage gets the
 * settled limit of the winner.
 */
void SchedulePass::takeBestCandidate()
{
  for (Candidate& candidate : candidates_)
  {
    candidate.median_difference_m =
      median(differencesTo(candidate.scan, candidate.known));
  }
  Candidate* best = &*std::ranges::min_element(candidates_, {},
    &Candidate::median_difference_m);
  limit_ = limitFor(best->median_difference_m);

  const Candidate* const with_least_median = best;
  double least = cutCost(best->scan, best->known);
  for (Candidate& candidate : candidates_)
  {
    if (&candidate == with_least_median)
    {
      continue;
    }
    const double cost = cutCost(candidate.scan, candidate.known);
    if (cost < least)
    {
      least = cost;
      best = &candidate;
    }
  }
  limit_ = settledLimit(differencesTo(best->scan, best->known));
  moveTo(best->pose, best->scan, best->known);
}

/**
 * @details Only the rays within the limit pull, and the limit does not move
 * with the pose. The steps are Gauss-Newton steps, and the damping is 0 until
 * a step fails to lower the cost. A step that is short against the deviation
 * of the estimate ends the stage, where the length of a step is measured by
 * the matrix of the normal equations. The stage does not run when the limit
 * is 0 or infinite.
 */
void SchedulePass::runLastStage()
{
  if (!(limit_ > 0.0) || std::isinf(limit_))
  {
    return;
  }
  setSlopes();
  setDerivatives();
  const double deviation_m = limit_ / parameters_.limit_deviations;
  double damping = 0.0;
  NormalEquations equations = rayEquations();
  double cost = cutCost(estimate_.scan, known_);
  const auto isShort = [&](const Eigen::Vector3d& movement)
  {
    const double length =
      std::sqrt(movement.dot(equations.matrix * movement)) / deviation_m;
    return length < parameters_.last_stage_tolerance;
  };
  const auto costsOfTrial = [this](double before)
  {
    return StepCosts{before, cutCost(trial_scan_, trial_known_)};
  };
  for (std::size_t i = 0; i < parameters_.last_stage_steps; ++i)
  {
    if (!dampedStep(equations, parameters_.last_stage_tries,
      parameters_.damping_start, damping, cost, isShort, costsOfTrial))
    {
      break;
    }
    setSlopes();
    setDerivatives();
    equations = rayEquations();
  }
  estimate_.covariance = covariance(equations.matrix);
}

bool SchedulePass::isWithinLimit(std::size_t ray) const
{
  return measured_[ray] * known_[ray] > 0.0 &&
    std::abs(scan_[ray] - estimate_.scan[ray]) <= limit_;
}

NormalEquations SchedulePass::rayEquations() const
{
  NormalEquations equations{Eigen::Matrix3d::Zero(), Eigen::Vector3d::Zero()};
  for (std::size_t ray = 0; ray < scan_.size(); ++ray)
  {
    if (!isWithinLimit(ray))
    {
      continue;
    }
    const double difference = scan_[ray] - estimate_.scan[ray];
    const Eigen::Vector3d& derivative = derivatives_[ray];
    equations.matrix += derivative * derivative.transpose();
    equations.right_side += derivative * difference;
  }
  return equations;
}

template <typename IsShort, typename CostsOfTrial>
bool SchedulePass::dampedStep(const NormalEquations& equations,
  std::size_t tries, double least_retry_damping, double& damping,
  double& cost, IsShort isShort, CostsOfTrial costsOfTrial)
{
  for (std::size_t i = 0; i < tries; ++i)
  {
    const Pose trial = trialPose(equations, damping);
    const Pose& pose = estimate_.pose;
    const Eigen::Vector3d movement(trial.x - pose.x, trial.y - pose.y,
      wrapAngle(trial.heading - pose.heading));
    if (isShort(movement))
    {
      return false;
    }
    if (isAllowed(trial, references_))
    {
      cast(trial, trial_scan_, trial_known_, parameters_.jump_edges);
      const StepCosts costs = costsOfTrial(cost);
      if (costs.after < costs.before)
      {
        cost = costs.after;
        moveTo(trial, trial_scan_, trial_known_);
        damping /= parameters_.damping_down;
        return true;
      }
    }
    damping = std::max(damping, least_retry_damping) * parameters_.damping_up;
  }
  return false;
}

void SchedulePass::moveTo(const Pose& pose, std::vector<double>& scan,
  std::vector<double>& known)
{
  estimate_.pose = pose;
  estimate_.scan.swap(scan);
  known_.swap(known);
}

/**
 * @details The harmonics of every stage are computed at once, because those of
 * a low stage are the first ones of a high stage. They are computed again only
 * when the pose has moved or the rays count in another way.
 */
void SchedulePass::runStages(const Pose& start)
{
  estimate_.pose = start;
  cast(start, estimate_.scan, known_, parameters_.jump_edges);
  candidates_.push_back({estimate_.pose, estimate_.scan, known_});
  bool moved = true;
  bool was_bridged = false;
  bool was_without_far_rays = false;
  for (const std::size_t max_harmonic : parameters_.schedule)
  {
    const bool bridged = has_bridges_ &&
      max_harmonic < parameters_.bridges_below_harmonic;
    const bool without_far_rays =
      max_harmonic >= parameters_.far_rays_below_harmonic;
    double damping = parameters_.damping_start;
    bool moved_in_stage = false;
    for (std::size_t i = 0; i < parameters_.steps_per_stage; ++i)
    {
      if (moved || bridged != was_bridged ||
        without_far_rays != was_without_far_rays)
      {
        weighRays(bridged);
        setLimit();
        linearise(without_far_rays);
        computeDifferences(estimate_.scan, weights_, difference_harmonics_);
        was_bridged = bridged;
        was_without_far_rays = without_far_rays;
      }
      moved = step(max_harmonic, damping);
      if (!moved)
      {
        break;
      }
      moved_in_stage = true;
    }
    if (moved_in_stage)
    {
      candidates_.push_back({estimate_.pose, estimate_.scan, known_});
    }
  }
}

Estimate SchedulePass::run(const Pose& start)
{
  runStages(start);
  takeBestCandidate();
  runLastStage();
  estimate_.spread = spreadOf(differencesTo(estimate_.scan, known_),
    parameters_.acceptance_spread);
  std::ranges::transform(estimate_.scan, known_, estimate_.scan.begin(),
    [](double range, double known)
    {
      return known > 0.0 ? range : std::numeric_limits<double>::infinity();
    });
  return std::move(estimate_);
}

void SchedulePass::cast(const Pose& pose, std::span<double> ranges,
  std::span<double> known, JumpEdges jump_edges)
{
  using Clock = std::chrono::steady_clock;
  const Clock::time_point start = Clock::now();
  castScan(pose, references_, margin_m_, ranges, known, jump_edges);
  estimate_.casting_s +=
    std::chrono::duration<double>(Clock::now() - start).count();
  ++estimate_.scans_cast;
}

/**
 * @details With the ranges `a` and `b` of the two measured rays beside a run,
 * the ray at the angle `s` from the first and `t` from the second meets the
 * edge between their end-points at `a * b * sin(s + t) / (a * sin(s) + b *
 * sin(t))`.
 */
void SchedulePass::bridgeMissingRays()
{
  const std::size_t ray_count = scan_.size();
  const double spacing_rad =
    2.0 * std::numbers::pi / static_cast<double>(ray_count);
  const std::size_t most_spacings =
    static_cast<std::size_t>(parameters_.widest_bridge_rad / spacing_rad);
  const auto sineOf = [spacing_rad](std::size_t spacings)
  {
    return std::sin(static_cast<double>(spacings) * spacing_rad);
  };
  for (std::size_t first = 0; first < ray_count; ++first)
  {
    if (measured_[first] == 0.0)
    {
      continue;
    }
    std::size_t spacings = 1;
    while (spacings <= most_spacings &&
      measured_[(first + spacings) % ray_count] == 0.0)
    {
      ++spacings;
    }
    if (spacings > most_spacings)
    {
      continue;
    }
    const double before = scan_[first];
    const double after = scan_[(first + spacings) % ray_count];
    for (std::size_t i = 1; i < spacings; ++i)
    {
      const std::size_t ray = (first + i) % ray_count;
      scan_[ray] = before * after * sineOf(spacings) /
        (before * sineOf(i) + after * sineOf(spacings - i));
      bridged_[ray] = 1.0;
      has_bridges_ = true;
    }
  }
}

/**
 * @details The weights hold for the current pose and for the trials of the
 * step from it. A trial leaves out the rays that have no range there, on both
 * sides, so that the costs of a step are sums over the same rays.
 */
void SchedulePass::weighRays(bool with_bridges)
{
  std::ranges::transform(with_bridges ? bridged_ : measured_, known_,
    weights_.begin(), std::multiplies<>());
}

void SchedulePass::computeDifferences(std::span<const double> virtual_scan,
  std::span<const double> weights, std::span<std::complex<double>> harmonics)
{
  for (std::size_t i = 0; i < scan_.size(); ++i)
  {
    ray_values_[i] = weights[i] > 0.0 ?
      std::clamp(scan_[i] - virtual_scan[i], -limit_, limit_) : 0.0;
  }
  transform_.compute(ray_values_, harmonics);
}

/**
 * @details A far ray keeps its limited difference when the pose moves a little,
 * so it adds nothing to the Jacobian. While it counts, it pulls the pose
 * towards the wall that it meets. That helps where few rays fix a direction,
 * as in a corridor.
 */
void SchedulePass::linearise(bool without_far_rays)
{
  const std::vector<double>& virtual_scan = estimate_.scan;
  setSlopes();
  std::ranges::copy(weights_, ray_values_.begin());
  if (without_far_rays)
  {
    for (std::size_t i = 0; i < scan_.size(); ++i)
    {
      const bool is_far = std::abs(scan_[i] - virtual_scan[i]) > limit_;
      ray_values_[i] *= is_far ? 0.0 : 1.0;
    }
  }
  jacobian_ = rayJacobian(slopes_, estimate_.pose.heading, ray_values_,
    difference_harmonics_.size() - 1, transform_);
}

/** @details The limit is `limit_deviations` robust deviations of the range
 * differences. */
void SchedulePass::setLimit()
{
  limit_ = limitFor(median(
    absoluteDifferences(scan_, estimate_.scan, weights_, ray_values_)));
}

/**
 * @details The step moves the end of the walls that the reference knows over
 * the scan. A ray that passes that end has nothing to compare with at the
 * trial, so a charge for it would speak against a step that fits every other
 * ray better.
 */
StepCosts SchedulePass::costsOfTrial(double cost, std::size_t max_harmonic)
{
  const auto isCommon = [](double weight, double range)
  {
    return weight == 0.0 || std::isfinite(range);
  };
  if (std::ranges::equal(weights_, trial_scan_, isCommon))
  {
    computeDifferences(trial_scan_, weights_, trial_harmonics_);
    return {cost, costOf(trial_harmonics_, max_harmonic)};
  }
  std::vector<double> common_weights(weights_.size());
  std::ranges::transform(weights_, trial_scan_, common_weights.begin(),
    [&](double weight, double range)
    {
      return isCommon(weight, range) ? weight : 0.0;
    });
  computeDifferences(estimate_.scan, common_weights, trial_harmonics_);
  const double before = costOf(trial_harmonics_, max_harmonic);
  computeDifferences(trial_scan_, common_weights, trial_harmonics_);
  return {before, costOf(trial_harmonics_, max_harmonic)};
}

/** @details It is a damped Gauss-Newton step. */
bool SchedulePass::step(std::size_t max_harmonic, double& damping)
{
  const NormalEquations equations =
    normalEquations(jacobian_, difference_harmonics_, max_harmonic);
  double cost = costOf(difference_harmonics_, max_harmonic);
  const double no_least_damping = 0.0;
  return dampedStep(equations, parameters_.damping_tries, no_least_damping,
    damping, cost,
    [&](const Eigen::Vector3d& movement)
    {
      const double shift = std::hypot(movement.x(), movement.y());
      const double turn = std::abs(movement.z());
      return shift < parameters_.step_epsilon_xy_m &&
        turn < parameters_.step_epsilon_heading_rad;
    },
    [&](double before)
    {
      return costsOfTrial(before, max_harmonic);
    });
}

Pose SchedulePass::trialPose(const NormalEquations& equations,
  double damping) const
{
  Eigen::Matrix3d damped = equations.matrix;
  damped.diagonal() += damping * equations.matrix.diagonal();
  damped.diagonal().array() += parameters_.ridge;
  const Eigen::Vector3d step =
    damped.partialPivLu().solve(equations.right_side);
  const Pose& pose = estimate_.pose;
  return clampToBounds(
    {pose.x + step.x(), pose.y + step.y(),
      wrapAngle(pose.heading + step.z())},
    centre_, parameters_);
}

}  // namespace

JointEstimator::JointEstimator(Parameters parameters, std::size_t ray_count)
: parameters_(std::move(parameters)),
  transform_(ray_count)
{
  const std::size_t least_ray_count = samples_per_period *
    (std::ranges::max(parameters_.schedule) + 1);
  if (ray_count < least_ray_count)
  {
    throw std::invalid_argument(
      "The highest harmonic of the schedule needs more rays.");
  }
}

std::optional<Estimate> JointEstimator::match(std::span<const double> scan,
  const Reference& reference, const Pose& initial,
  std::optional<double> range_difference_m, const RestartSource& restarts)
{
  return match(scan, std::span(&reference, 1), initial, range_difference_m,
    restarts);
}

std::optional<Estimate> JointEstimator::match(std::span<const double> scan,
  std::span<const Reference> references, const Pose& initial,
  std::optional<double> range_difference_m, const RestartSource& restarts)
{
  if (!isAllowed(initial, references))
  {
    return std::nullopt;
  }
  const double no_margin_m = 0.0;
  SchedulePass first(parameters_, transform_, scan, references, initial,
    no_margin_m);
  Estimate best = first.run(first.turnToScan(initial));
  if (range_difference_m)
  {
    const double spread_limit =
      parameters_.acceptance_deviations * *range_difference_m +
      parameters_.acceptance_offset_m;
    while (!(best.spread <= spread_limit) &&
      best.restarts < parameters_.max_restarts)
    {
      Pose start = restarts();
      while (references.size() > 1 && !isAllowed(start, references))
      {
        start = restarts();
      }
      Estimate next =
        solve(scan, references, start, initial, first.margin());
      addRestart(best, next);
    }
  }
  if (std::isinf(best.spread))
  {
    return std::nullopt;
  }
  return best;
}

Estimate JointEstimator::solve(std::span<const double> scan,
  const Reference& reference, const Pose& start, const Pose& centre)
{
  const double no_margin_m = 0.0;
  return solve(scan, std::span(&reference, 1), start, centre, no_margin_m);
}

Estimate JointEstimator::solve(std::span<const double> scan,
  std::span<const Reference> references, const Pose& start, const Pose& centre,
  double margin_m)
{
  SchedulePass pass(parameters_, transform_, scan, references, centre,
    margin_m);
  return pass.run(start);
}

RestartSource uniformRestarts(const Pose& initial, const Reference& reference,
  const Parameters& parameters, std::mt19937_64& engine)
{
  const double bound_xy = parameters.bound_xy_m;
  const double bound_heading = parameters.bound_heading_rad;
  return [initial, bound_xy, bound_heading, &reference, &engine]()
  {
    std::uniform_real_distribution<double> shift(-bound_xy, bound_xy);
    std::uniform_real_distribution<double> turn(-bound_heading,
      bound_heading);
    Pose pose;
    do
    {
      pose = {initial.x + shift(engine), initial.y + shift(engine),
        wrapAngle(initial.heading + turn(engine))};
    } while (!isAllowed(pose, std::span(&reference, 1)));
    return pose;
  };
}

}  // namespace chord_localisation
