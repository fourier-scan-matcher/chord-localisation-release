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
#include <span>
#include <type_traits>
#include <vector>

#include <fftw3.h>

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
 * The logarithm of the ratio is the relative change on a wall, where it makes
 * the central difference exact to the second order.
 */
void limitedSlopes(std::span<const double> ranges, double limit_m,
  ScanSlopes& slopes)
{
  const std::size_t ray_count = ranges.size();
  const double two_spacings_rad =
    4.0 * std::numbers::pi / static_cast<double>(ray_count);
  std::ranges::fill(slopes.range, 0.0);
  std::ranges::fill(slopes.relative, 0.0);

  double before = ranges[ray_count - 1] - ranges[ray_count - 2];
  double change = ranges[0] - ranges[ray_count - 1];
  std::size_t ray = ray_count - 1;
  for (std::size_t next = 0; next < ray_count; ++next)
  {
    const std::size_t after_next = next + 1 < ray_count ? next + 1 : 0;
    const double after = ranges[after_next] - ranges[next];
    const double most =
      std::max({limit_m, std::abs(before), std::abs(after)});
    const bool is_jump = std::abs(change) > most;
    const double kept = is_jump ? std::copysign(most, change) : change;
    const double relative = is_jump ?
      kept / std::min(ranges[ray], ranges[next]) :
      std::log(ranges[next] / ranges[ray]);
    for (const std::size_t side : {ray, next})
    {
      slopes.range[side] += kept / two_spacings_rad;
      slopes.relative[side] += relative / two_spacings_rad;
    }
    before = change;
    change = after;
    ray = next;
  }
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
