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

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"

namespace chord_localisation::test
{
namespace
{

/**
 * @brief The share of the cases in which the poses have to agree.
 *
 * The library agrees in 240 of 240 cases, and in 61 of 240 without its last
 * stage.
 * The share allows for a case in which rounding sends the two down different
 * paths. A fault that changes few matches can pass: a heading search that
 * took its limit from the turns on one side only agreed in all 240.
 */
constexpr double least_agreeing_share = 0.99;
/** @brief The differences up to which two poses agree. */
constexpr double agreement_m = 1e-6;
constexpr double agreement_rad = 1e-6;

/** @brief One stored match, with the pose at which it ended. */
struct StoredCase
{
  std::size_t dataset_index;
  Pose initial;
  std::vector<double> scan;
  Reference reference;
  Pose result;
};

std::istream& operator>>(std::istream& stream, Pose& pose)
{
  return stream >> pose.x >> pose.y >> pose.heading;
}

/** @brief Reads one case of a data file. The file also holds the steps and
 * the scans cast of the stored match, which no test reads. */
StoredCase readCase(std::istream& stream)
{
  StoredCase stored{};
  std::size_t ray_count = 0;
  std::size_t vertex_count = 0;
  std::size_t stored_steps = 0;
  std::size_t stored_scans_cast = 0;
  stream >> stored.dataset_index >> ray_count >> vertex_count >>
    stored.initial;
  stored.scan.resize(ray_count);
  for (double& range : stored.scan)
  {
    stream >> range;
  }
  stored.reference.outline.resize(vertex_count);
  for (Point& vertex : stored.reference.outline)
  {
    stream >> vertex.x >> vertex.y;
  }
  stream >> stored.result >> stored_steps >> stored_scans_cast;
  return stored;
}

/** @brief Reads every case of a data file. */
std::vector<StoredCase> readCases(const std::filesystem::path& path)
{
  std::ifstream stream(path);
  std::size_t case_count = 0;
  stream >> case_count;
  std::vector<StoredCase> cases;
  for (std::size_t i = 0; i < case_count; ++i)
  {
    cases.push_back(readCase(stream));
  }
  EXPECT_TRUE(stream.good()) << path << " ends before its last case";
  return cases;
}

/** @brief Returns the data files in the order of their names. */
std::vector<std::filesystem::path> dataFiles()
{
  std::vector<std::filesystem::path> paths;
  for (const auto& entry :
    std::filesystem::directory_iterator(CHORD_LOCALISATION_TEST_DATA))
  {
    if (entry.path().extension() == ".txt")
    {
      paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  return paths;
}

/** @brief Runs the match of a case. */
Estimate matchCase(const StoredCase& stored)
{
  JointEstimator estimator(Parameters{}, stored.scan.size());
  return estimator.match(stored.scan, stored.reference, stored.initial,
    std::nullopt, {}).value();
}

/**
 * @brief At least 99 % of the matches of the data files end at the pose that
 * a Python implementation of the method wrote into the same file. The cases
 * are told no noise, so they have no acceptance test and no restart.
 */
TEST(ReferenceAgreement, EndsAtStoredPose)
{
  std::size_t case_count = 0;
  std::size_t agreeing_count = 0;
  std::cout << std::setprecision(3);
  for (const std::filesystem::path& path : dataFiles())
  {
    std::size_t agreeing_in_file = 0;
    const std::vector<StoredCase> cases = readCases(path);
    for (std::size_t i = 0; i < cases.size(); ++i)
    {
      const Pose& expected = cases[i].result;
      const Pose pose = matchCase(cases[i]).pose;
      const double apart_m = positionDifference(pose, expected);
      const double apart_rad = headingDifference(pose, expected);
      if (apart_m <= agreement_m && apart_rad <= agreement_rad)
      {
        ++agreeing_in_file;
        continue;
      }
      std::cout << path.filename().string() << " case " << i << ", scan " <<
        cases[i].dataset_index << ": apart by " << apart_m << " m and " <<
        apart_rad << " rad\n";
    }
    std::cout << path.filename().string() << ": " << agreeing_in_file <<
      " of " << cases.size() << " cases agree\n";
    case_count += cases.size();
    agreeing_count += agreeing_in_file;
  }

  ASSERT_GT(case_count, 0u) << "no cases in " << CHORD_LOCALISATION_TEST_DATA;
  EXPECT_GE(static_cast<double>(agreeing_count),
    least_agreeing_share * static_cast<double>(case_count));
}

}  // namespace
}  // namespace chord_localisation::test
