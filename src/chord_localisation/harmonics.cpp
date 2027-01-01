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

#include "chord_localisation/harmonics.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

#include <fftw3.h>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

namespace
{

using Complex = std::complex<double>;

/** @brief Held while a transform of any thread is made or destroyed. FFTW
 * allows only its transforms to run at the same time, and no other call. */
std::mutex fftw_mutex;

/** @brief Frees a buffer that FFTW allocated. */
struct BufferDeleter
{
  void operator()(void* buffer) const
  {
    fftw_free(buffer);
  }
};

/** @brief Destroys a plan of FFTW. */
struct PlanDeleter
{
  void operator()(fftw_plan plan) const
  {
    fftw_destroy_plan(plan);
  }
};

/** @brief Returns the unit vector of ray 0 in the world frame, as a complex
 * number. */
Complex firstRay(double heading)
{
  return -std::polar(1.0, heading);
}

/** @brief Returns harmonic k of real values, for any k from -1 on. */
Complex harmonicAt(std::span<const Complex> harmonics, std::ptrdiff_t k)
{
  return k < 0 ? std::conj(harmonics[static_cast<std::size_t>(-k)]) :
    harmonics[static_cast<std::size_t>(k)];
}

/** @brief Writes the derivatives of harmonic k by x and by y, from the terms
 * that harmonics k - 1 and k + 1 of a function of the ray give them. */
void setPositionDerivatives(HarmonicJacobian& jacobian, Eigen::Index k,
  const Complex& below, const Complex& above)
{
  const Complex sum = above + below;
  jacobian(k, 0) = above - below;
  jacobian(k, 1) = Complex(-sum.imag(), sum.real());
}

/** @brief The ranges of three neighbouring rays, of which the last has no
 * neighbour with a range beyond it. */
struct EndOfRun
{
  double second_before;
  double before;
  double last;
};

/** @brief The slope of a wall at one ray, as ScanSlopes has it. */
struct WallSlope
{
  double range;
  double relative;
};

/**
 * @brief Returns the slope at the last ray of a run of the straight wall
 * through the end-points of the two rays before it. It returns nothing when the
 * inverse of the range along the last ray to that wall differs from that of its
 * own range by more than the noise explains, or when the noise hides whether
 * the wall crosses that ray in front of the sensor at all.
 *
 * @details Along a straight wall the inverse of the range is a sine of the
 * bearing. So two rays give it and its derivative at the third. The spacing is
 * the angle from each ray to the next, and is negative when the bearing falls
 * towards the last ray. The limit is that on the difference of two ranges. The
 * difference from the wall has the noise of three. The noise of the inverse of
 * a range is that of the range divided by the square of the range, so the limit
 * does not grow with the distance to the wall. A wall that never crosses the
 * ray has an inverse range of 0 or less there. So the inverse has to lie above
 * 0 by more than the noise of the two rays that give it, or the slope, which
 * is divided by it, is not known.
 */
std::optional<WallSlope> slopeAtEndOfWall(const EndOfRun& ranges,
  double spacing_rad, double limit_m)
{
  const double inverse_last = 1.0 / ranges.last;
  const double inverse_before = 1.0 / ranges.before;
  const double inverse_second_before = 1.0 / ranges.second_before;
  const double inverse_at_wall =
    2.0 * std::cos(spacing_rad) * inverse_before - inverse_second_before;
  const double by_last = std::pow(inverse_last, 2);
  const double by_before =
    2.0 * std::cos(spacing_rad) * std::pow(inverse_before, 2);
  const double by_second_before = std::pow(inverse_second_before, 2);
  const double range_limit_m = limit_m / change_deviations;
  if (!(inverse_at_wall >
    range_limit_m * std::hypot(by_before, by_second_before)))
  {
    return std::nullopt;
  }
  const double inverse_limit =
    range_limit_m * std::hypot(by_last, by_before, by_second_before) +
    edge_tolerance * inverse_last;
  if (!(std::abs(inverse_last - inverse_at_wall) <= inverse_limit))
  {
    return std::nullopt;
  }
  const double wall_m = 1.0 / inverse_at_wall;
  const double inverse_slope =
    (inverse_at_wall * std::cos(spacing_rad) - inverse_before) /
    std::sin(spacing_rad);
  const double relative = -inverse_slope * wall_m;
  return WallSlope{relative * wall_m, relative};
}

/** @brief Adds the slopes of a scan to slopes that are 0, as `limitedSlopes`
 * describes them. With `all_known` no range may be infinite, and the loop then
 * asks no ray whether it is. */
template <bool all_known>
void addSlopes(std::span<const double> ranges, double limit_m,
  ScanSlopes& slopes)
{
  const std::size_t ray_count = ranges.size();
  const double two_spacings_rad =
    4.0 * std::numbers::pi / static_cast<double>(ray_count);
  const double spacing_rad = 0.5 * two_spacings_rad;
  const auto isKnown = [](double change)
  {
    return all_known || std::isfinite(change);
  };
  const auto sizeOf = [&](double change)
  {
    return isKnown(change) ? std::abs(change) : 0.0;
  };

  std::size_t ray_before = ray_count - 2;
  std::size_t ray = ray_count - 1;
  double before = ranges[ray] - ranges[ray_before];
  double change = ranges[0] - ranges[ray];
  for (std::size_t next = 0; next < ray_count; ++next)
  {
    const std::size_t after_next = next + 1 < ray_count ? next + 1 : 0;
    const double after = ranges[after_next] - ranges[next];
    if (isKnown(change))
    {
      const bool starts_run = !isKnown(before);
      const bool ends_run = !isKnown(after);
      const bool has_end_of_wall = starts_run != ends_run;
      const std::optional<WallSlope> wall = !has_end_of_wall ? std::nullopt :
        ends_run ?
        slopeAtEndOfWall({ranges[ray_before], ranges[ray], ranges[next]},
          spacing_rad, limit_m) :
        slopeAtEndOfWall({ranges[after_next], ranges[next], ranges[ray]},
          -spacing_rad, limit_m);
      const double most = std::max({limit_m, sizeOf(before), sizeOf(after)});
      const bool is_jump = !wall && std::abs(change) > most;
      const double kept = is_jump ? std::copysign(most, change) : change;
      const double relative = is_jump ?
        kept / std::min(ranges[ray], ranges[next]) :
        std::log(ranges[next] / ranges[ray]);
      for (const auto& [side, beside] :
        {std::pair(ray, before), std::pair(next, after)})
      {
        if (isKnown(beside))
        {
          slopes.range[side] += kept / two_spacings_rad;
          slopes.relative[side] += relative / two_spacings_rad;
          continue;
        }
        if (wall)
        {
          slopes.range[side] = wall->range;
          slopes.relative[side] = wall->relative;
        }
        else if (!is_jump)
        {
          slopes.range[side] = kept / spacing_rad;
          slopes.relative[side] = relative / spacing_rad;
        }
      }
    }
    before = change;
    change = after;
    ray_before = ray;
    ray = next;
  }
}

}  // namespace

/** @brief The plan and the buffers of a transform. */
struct HarmonicTransform::Impl
{
  explicit Impl(std::size_t count);

  std::unique_ptr<double[], BufferDeleter> values;
  std::unique_ptr<Complex[], BufferDeleter> harmonics;
  std::unique_ptr<std::remove_pointer_t<fftw_plan>, PlanDeleter> plan;
};

HarmonicTransform::Impl::Impl(std::size_t count)
: values(fftw_alloc_real(count)),
  harmonics(reinterpret_cast<Complex*>(fftw_alloc_complex(count / 2 + 1))),
  plan(fftw_plan_dft_r2c_1d(static_cast<int>(count), values.get(),
    reinterpret_cast<fftw_complex*>(harmonics.get()), FFTW_ESTIMATE))
{
}

HarmonicTransform::HarmonicTransform(std::size_t ray_count)
: ray_count_(ray_count)
{
  const std::lock_guard<std::mutex> lock(fftw_mutex);
  impl_ = std::make_unique<Impl>(ray_count);
}

HarmonicTransform::~HarmonicTransform()
{
  const std::lock_guard<std::mutex> lock(fftw_mutex);
  impl_.reset();
}

std::size_t HarmonicTransform::rayCount() const
{
  return ray_count_;
}

void HarmonicTransform::compute(std::span<const double> values,
  std::span<std::complex<double>> harmonics)
{
  std::ranges::copy(values, impl_->values.get());
  fftw_execute(impl_->plan.get());
  std::copy_n(impl_->harmonics.get(), harmonics.size(), harmonics.begin());
}

/**
 * @details Every change between two rays counts for one half at each of them.
 * The change to or from an infinite range is not finite, and is left out. The
 * logarithm of the ratio is the relative change on a wall, where it makes the
 * central difference exact to the second order.
 *
 * The range along a wall that is seen at a flat angle changes the most at its
 * last ray, which has no change beyond it to compare with. So the two rays
 * before that ray say whether it lies on their wall. When it does not, or when
 * the run has two rays only, the only change of a ray counts for the whole
 * there. It counts for nothing when it is cut, because no wall has the slope of
 * a jump.
 */
void limitedSlopes(std::span<const double> ranges, double limit_m,
  ScanSlopes& slopes)
{
  std::ranges::fill(slopes.range, 0.0);
  std::ranges::fill(slopes.relative, 0.0);
  const bool all_known = std::ranges::all_of(ranges,
    [](double range) { return std::isfinite(range); });
  if (all_known)
  {
    addSlopes<true>(ranges, limit_m, slopes);
    return;
  }
  addSlopes<false>(ranges, limit_m, slopes);
}

/**
 * @details The range of a ray of weight w and relative slope t changes by the
 * real part of `w * (-1 + j * t) * u` along x and by its imaginary part along
 * y, where u is the unit vector of the ray. A product with u shifts the
 * harmonics by one, so the harmonics of w and of `w * t` give both
 * derivatives without a sine or a cosine per ray.
 */
HarmonicJacobian rayJacobian(const ScanSlopes& slopes, double heading,
  std::span<const double> weights, std::size_t max_harmonic,
  HarmonicTransform& transform)
{
  const std::size_t neighbour_count = max_harmonic + 2;
  std::vector<double> values(weights.size());
  std::vector<Complex> weight_harmonics(neighbour_count);
  std::vector<Complex> slope_harmonics(neighbour_count);
  HarmonicJacobian jacobian(max_harmonic + 1, 3);

  transform.compute(weights, weight_harmonics);
  std::ranges::transform(weights, slopes.relative, values.begin(),
    std::multiplies<>());
  transform.compute(values, slope_harmonics);
  std::ranges::transform(weights, slopes.range, values.begin(),
    std::multiplies<>());
  transform.compute(values, {jacobian.col(2).data(), max_harmonic + 1});

  const Complex below_turn = 0.5 * firstRay(heading);
  const Complex above_turn = std::conj(below_turn);
  const Complex j(0.0, 1.0);
  for (Eigen::Index k = 0; k < jacobian.rows(); ++k)
  {
    const Complex below = harmonicAt(weight_harmonics, k - 1) -
      j * harmonicAt(slope_harmonics, k - 1);
    const Complex above = harmonicAt(weight_harmonics, k + 1) +
      j * harmonicAt(slope_harmonics, k + 1);
    setPositionDerivatives(jacobian, k, below_turn * below,
      -above_turn * above);
  }
  return jacobian;
}

}  // namespace chord_localisation
