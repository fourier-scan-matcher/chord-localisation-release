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

#ifndef CHORD_LOCALISATION_HARMONICS_HPP
#define CHORD_LOCALISATION_HARMONICS_HPP

#include <complex>
#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include <Eigen/Core>

namespace chord_localisation
{

/**
 * @brief Harmonics 0 to K of a function of the ray, one row each, and one
 * column for each of x, y and heading.
 */
using HarmonicJacobian =
  Eigen::Matrix<std::complex<double>, Eigen::Dynamic, 3>;

/**
 * @brief The DFT of n real values, `sum of v_i * exp(-j * 2 * pi * k * i / n)`.
 *
 * It owns its transform plan and its buffers, so two threads need two objects.
 * Threads may make and destroy their objects at the same time. A program that
 * also calls FFTW itself has to keep its own calls apart from that. The plan
 * does not depend on timings, so a run repeats to the last bit.
 */
class HarmonicTransform
{
  public:

  explicit HarmonicTransform(std::size_t ray_count);
  ~HarmonicTransform();

  /** @brief Returns the number of values that the transform takes. */
  std::size_t rayCount() const;

  /**
   * @brief Computes the first harmonics of a scan.
   *
   * @param[in]  values    One value per ray.
   * @param[out] harmonics Harmonics 0 to K. Its size sets K + 1, which is at
   * most n / 2 + 1.
   */
  void compute(std::span<const double> values,
    std::span<std::complex<double>> harmonics);

  private:

  struct Impl;
  std::size_t ray_count_;
  std::unique_ptr<Impl> impl_;
};

/** @brief How fast a scan changes over the bearing at every ray. */
struct ScanSlopes
{
  /** @brief The change of the range, in metres per radian. */
  std::vector<double> range;
  /** @brief The change of the logarithm of the range, per radian. On a wall it
   * is the tangent of the angle between the ray and the normal of the wall. */
  std::vector<double> relative;
};

/**
 * @brief Computes the slopes of a scan by central differences, with the size of
 * a jump limited.
 *
 * Between two neighbouring rays the range changes by at most the limit, or by
 * the larger of the two changes beside it when that is more. So a steep wall
 * keeps its slope. A change that is cut is a jump from one wall to another. A
 * jump moves with the nearer wall, so its relative size is that of the nearer
 * range.
 *
 * Only a change between two finite ranges counts. A ray with one such change
 * beside it is the end of a run. It lies on the wall of the two rays before it
 * when the inverse of its range differs from that of the range to the straight
 * line through their end-points by no more than the noise explains, and when
 * the line crosses the ray by more than the noise explains. The limit gives
 * that noise. The ray then has the slopes of that line, and the change beside
 * it is not cut. Otherwise, and in a run of two rays, it takes its whole slope
 * from that change, or has the slopes 0 when the change is cut. A ray with no
 * such change, and a ray with no finite range, has the slopes 0.
 *
 * @param[in]  ranges  The scan. Every range is positive. A ray with no range is
 * infinite.
 * @param[in]  limit_m The limit on a range difference, in metres. It may be
 * infinite.
 * @param[out] slopes  The slopes. Its lists already have one entry per ray.
 */
void limitedSlopes(std::span<const double> ranges, double limit_m,
  ScanSlopes& slopes);

/**
 * @brief Returns the derivative of harmonics 0 to K of a scan by the pose of
 * the sensor, with every ray multiplied by its weight.
 *
 * @param[in] slopes       The slopes that limitedSlopes gives for the scan.
 * @param[in] heading      The heading at which the scan was taken.
 * @param[in] weights      One weight per ray.
 * @param[in] max_harmonic K, which is at most n / 2 - 1 for n rays.
 * @param[in] transform    A transform of as many values as the scan has rays.
 */
HarmonicJacobian rayJacobian(const ScanSlopes& slopes, double heading,
  std::span<const double> weights, std::size_t max_harmonic,
  HarmonicTransform& transform);

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_HARMONICS_HPP
