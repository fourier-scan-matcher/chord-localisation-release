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

#ifndef CHORD_LOCALISATION_SCAN_LAYOUT_HPP
#define CHORD_LOCALISATION_SCAN_LAYOUT_HPP

#include <cstddef>
#include <span>
#include <vector>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

/** @brief The most rays to a whole turn that the library matches. The cast of
 * a scan against a reference is right for no more. */
inline constexpr std::size_t most_rays_per_turn = 300000;

/** @brief A scan as a sensor reports it, with the angles of its rays. */
struct SensorScan
{
  /** @brief The angle of the first ray from the heading of the sensor,
   * counter-clockwise, in radians. */
  double first_angle_rad;
  /** @brief The angle from one ray to the next, in radians. It is negative when
   * the rays run clockwise, and it is not 0. */
  double spacing_rad;
  /** @brief The least and the greatest valid range, in metres. */
  double min_range_m;
  double max_range_m;
  std::vector<double> ranges;
};

/** @brief A scan as the matcher takes it, with rays at equal angles over a
 * whole turn. */
struct WholeTurnScan
{
  /** @brief The ranges, counter-clockwise. A missing one is infinite. */
  std::vector<double> ranges;
  /** @brief The angle by which ray 0 lies off the direction straight behind the
   * sensor, counter-clockwise, in radians. The matcher takes ray 0 as straight
   * behind, so it sees a sensor whose heading is that of the real one plus this
   * angle. `wholeTurnScan` gives at most half the angle between two rays, and a
   * caller may set any other angle. */
  double turn_rad;
  /** @brief How many of the laid-out rays lie in the field of view of the
   * sensor, which are those to which a ray of the scan goes, with a range or
   * without one. */
  std::size_t rays_in_view{0};
};

/**
 * @brief Lays the rays of a scan out over a whole turn, each by its own angle.
 *
 * The first ray of the scan falls on a laid-out ray exactly, and every other
 * one goes to the laid-out ray nearest to it. When several rays go to one
 * laid-out ray, the nearest one counts. A laid-out ray to which none goes is
 * missing, and so is one whose range is not finite or lies outside the valid
 * ranges.
 *
 * @param[in] scan      The scan. The angle of every ray, which is the first
 * angle plus a multiple of the spacing, is finite. An angle beyond a whole
 * turn counts by what is left of it after whole turns.
 * @param[in] ray_count The number of rays of the whole turn. It is not 0.
 */
WholeTurnScan layOutScan(const SensorScan& scan, std::size_t ray_count);

/**
 * @brief Returns the ranges of a whole turn along the rays of a scan, which
 * is the way back from `layOutScan`.
 *
 * Each ray of the scan gets the range of the laid-out ray nearest to it. The
 * two point the same way when a whole turn is a whole number of spacings of
 * the scan. Otherwise they lie up to half the angle between two laid-out rays
 * apart.
 *
 * @param[in] whole_turn The ranges to read, with the turn that `layOutScan`
 * gives for the scan at this number of rays. There is at least one range.
 * @param[in] scan       The scan whose rays are read along, with finite angles.
 * Its own ranges only give the number of rays.
 */
std::vector<double> rangesAlongRays(const WholeTurnScan& whole_turn,
  const SensorScan& scan);

/** @brief When the rays of a whole-turn scan were taken, counted from the
 * instant whose pose the scan is to have. */
struct RayTimes
{
  /** @brief The time of ray 0, in seconds. */
  double first_s;
  /** @brief The time from one ray to the next, counter-clockwise, in seconds.
   * It is negative for a scanner that turns clockwise. */
  double spacing_s;
};

/**
 * @brief Returns a whole-turn scan as a sensor that stands still would take it,
 * from a scan whose sensor moved while it turned.
 *
 * @param[in] ranges   The scan of the moving sensor.
 * @param[in] velocity The motion of the sensor in one second, in its own frame.
 * It holds during the whole scan.
 * @param[in] times    When the rays were taken.
 */
std::vector<double> scanFromOnePose(std::span<const double> ranges,
  const Pose& velocity, const RayTimes& times);

/** @brief Returns the number of rays that a whole turn has at an angle between
 * two rays, to the nearest whole number. When there are more than
 * `most_rays_per_turn`, or when the angle is 0 or not a number, it returns one
 * more than that. An angle of two turns or more gives 0. */
std::size_t raysPerTurn(double spacing_rad);

/** @brief Returns whether a scan has more rays than a whole turn and one ray.
 * Many sensors repeat the first ray of a turn at its end. */
bool spansMoreThanATurn(const SensorScan& scan);

/** @brief Returns whether the end-points of a whole-turn scan go around the
 * sensor. They do not when the scan misses about half a turn in one block. */
bool goesAroundSensor(std::span<const double> ranges);

/** @brief Returns whether the rays of a scan reach as far to the left of the
 * heading of the sensor as to the right, to within one ray. */
bool isCentred(const SensorScan& scan);

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_SCAN_LAYOUT_HPP
