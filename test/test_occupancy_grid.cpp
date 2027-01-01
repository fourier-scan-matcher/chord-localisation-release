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
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"
#include "chord_localisation/occupancy_grid.hpp"

namespace chord_localisation::test
{
namespace
{

constexpr double infinity = std::numeric_limits<double>::infinity();

constexpr std::int8_t free_cell = 0;
constexpr std::int8_t occupied_cell = 100;
constexpr std::int8_t unknown_cell = -1;
constexpr std::int8_t occupied_from = 65;

/** @brief What rounding may add to a length of a few metres. */
constexpr double rounding_m = 1e-9;

/** @brief A position in cells along the rows and along the columns, with a
 * heading from the direction of a row. */
struct CellPose
{
  double column;
  double row;
  double heading;
};

/** @brief Returns the world pose of a pose in cells. */
Pose worldPose(const OccupancyGrid& grid, const CellPose& pose)
{
  const double cosine = std::cos(grid.origin.heading);
  const double sine = std::sin(grid.origin.heading);
  const double along = grid.resolution_m * pose.column;
  const double across = grid.resolution_m * pose.row;
  return {grid.origin.x + cosine * along - sine * across,
    grid.origin.y + sine * along + cosine * across,
    grid.origin.heading + pose.heading};
}

/** @brief Returns a cell of a grid, and an unknown one beyond its end. */
std::int8_t cellAt(const OccupancyGrid& grid, double column, double row)
{
  const bool is_in_grid = column >= 0.0 && row >= 0.0 &&
    column < static_cast<double>(grid.width) &&
    row < static_cast<double>(grid.height);
  return is_in_grid ? grid.cells[static_cast<std::size_t>(row) * grid.width +
    static_cast<std::size_t>(column)] : unknown_cell;
}

/** @brief Returns a random pose in cells, on the grid or up to one cell beside
 * it. */
CellPose randomPose(const OccupancyGrid& grid, std::mt19937_64& engine)
{
  std::uniform_real_distribution<double> column(-1.0,
    static_cast<double>(grid.width) + 1.0);
  std::uniform_real_distribution<double> row(-1.0,
    static_cast<double>(grid.height) + 1.0);
  std::uniform_real_distribution<double> heading(-std::numbers::pi,
    std::numbers::pi);
  return {column(engine), row(engine), heading(engine)};
}

/** @brief A block of cells with one occupancy, from one column and row up to
 * another column and row that it leaves out. */
struct Block
{
  std::size_t first_column;
  std::size_t first_row;
  std::size_t end_column;
  std::size_t end_row;
  std::int8_t occupancy;
};

/** @brief Returns a turned grid of 40 by 30 cells that are free apart from some
 * blocks. */
OccupancyGrid gridWithBlocks(const std::vector<Block>& blocks)
{
  const std::size_t width = 40;
  const std::size_t height = 30;
  OccupancyGrid grid{width, height, 0.05, {-3.0, 2.0, 0.7},
    std::vector<std::int8_t>(width * height, free_cell)};
  for (const Block& block : blocks)
  {
    for (std::size_t row = block.first_row; row < block.end_row; ++row)
    {
      std::fill_n(grid.cells.begin() +
          static_cast<std::ptrdiff_t>(row * width + block.first_column),
        block.end_column - block.first_column, block.occupancy);
    }
  }
  return grid;
}

/** @brief Returns the world corners of a rectangle given in cells. */
Polygon rectangleInCells(const OccupancyGrid& grid, double first_column,
  double first_row, double end_column, double end_row)
{
  Polygon corners;
  for (const CellPose& corner : {CellPose{first_column, first_row, 0.0},
      CellPose{end_column, first_row, 0.0}, CellPose{end_column, end_row, 0.0},
      CellPose{first_column, end_row, 0.0}})
  {
    const Pose pose = worldPose(grid, corner);
    corners.push_back({pose.x, pose.y});
  }
  return corners;
}

/** @brief Occupied frames and pillars, an unknown block, and a single cell. */
const std::vector<Block> furnished_room{
  {0, 0, 38, 2, occupied_cell}, {0, 28, 38, 30, occupied_cell},
  {0, 0, 1, 30, occupied_cell}, {8, 8, 12, 11, occupied_cell},
  {20, 15, 26, 16, occupied_cell}, {15, 22, 18, 25, unknown_cell},
  {30, 6, 31, 7, occupied_cell}};

/**
 * @brief A ray stops at the middle of the outer occupied cells, at the sides of
 * a single cell and at the sides of an unknown block. It is known where it
 * meets an occupied cell. The expected ranges are those of rectangles that are
 * drawn at these places. The right side of the room is open.
 */
TEST(GridToReference, StopsRaysInMiddleOfOccupiedCells)
{
  const std::size_t pose_count = 200;
  const std::size_t ray_count = 90;
  const OccupancyGrid grid = gridWithBlocks(furnished_room);
  const Polygon room = rectangleInCells(grid, 0.5, 1.5, 37.5, 28.5);
  const std::vector<Polygon> walls{
    {room[0], room[1]}, {room[2], room[3]}, {room[3], room[0]},
    rectangleInCells(grid, 8.5, 8.5, 11.5, 10.5),
    rectangleInCells(grid, 20.5, 15.5, 25.5, 15.5),
    rectangleInCells(grid, 30.0, 6.0, 31.0, 7.0)};
  const Polygon unknown = rectangleInCells(grid, 15.0, 22.0, 18.0, 25.0);
  const Reference reference = gridToReference(grid, occupied_from);
  std::mt19937_64 engine(1);
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);
  std::size_t cast_count = 0;
  for (std::size_t i = 0; i < pose_count; ++i)
  {
    const CellPose pose_in_cells = randomPose(grid, engine);
    if (cellAt(grid, std::floor(pose_in_cells.column),
      std::floor(pose_in_cells.row)) != free_cell ||
      pose_in_cells.column > 37.5)
    {
      continue;
    }
    ++cast_count;
    const Pose pose = worldPose(grid, pose_in_cells);
    std::vector<double> wall_ranges(ray_count, infinity);
    for (const Polygon& wall : walls)
    {
      std::ranges::transform(wall_ranges, scanAt(pose, wall, ray_count),
        wall_ranges.begin(), [](double a, double b) { return std::min(a, b); });
    }
    const std::vector<double> unknown_ranges =
      scanAt(pose, unknown, ray_count);

    castScan(pose, reference, ranges, known);

    for (std::size_t ray = 0; ray < ray_count; ++ray)
    {
      const double nearest = std::min(wall_ranges[ray], unknown_ranges[ray]);
      const bool is_known = wall_ranges[ray] < unknown_ranges[ray];
      EXPECT_EQ(known[ray], is_known ? 1.0 : 0.0) << "ray " << ray;
      if (nearest < infinity)
      {
        EXPECT_NEAR(ranges[ray], nearest, rounding_m) << "ray " << ray;
      }
    }
  }
  EXPECT_GT(cast_count, pose_count / 2);
}

/** @brief No ray passes between two occupied cells that touch at a corner. */
TEST(GridToReference, ClosesWallOfCellsThatTouchAtCorners)
{
  const std::size_t ray_count = 360;
  std::vector<Block> diagonal;
  for (std::size_t i = 0; i < 30; ++i)
  {
    diagonal.push_back({i + 5, i, i + 6, i + 1, occupied_cell});
  }
  const OccupancyGrid grid = gridWithBlocks(diagonal);
  const Pose left_of_wall = worldPose(grid, {5.5, 14.5, 0.0});
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);

  castScan(left_of_wall, gridToReference(grid, occupied_from), ranges, known);

  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const double bearing = rayBearing(ray, ray_count, 0.0);
    const double column =
      5.5 + ranges[ray] / grid.resolution_m * std::cos(bearing);
    const double row =
      14.5 + ranges[ray] / grid.resolution_m * std::sin(bearing);
    EXPECT_LE(column - row, 6.0) << "ray " << ray;
  }
}

/** @brief Positions in free cells lie inside the reference. Those in an unknown
 * cell, beyond the grid or behind the middle of an occupied cell do not. */
TEST(GridToReference, HasFreeCellsInside)
{
  const OccupancyGrid grid = gridWithBlocks(furnished_room);
  const Reference reference = gridToReference(grid, occupied_from);
  const auto isInsideAt = [&](double column, double row)
  {
    return isInside(worldPose(grid, {column, row, 0.0}), reference);
  };

  EXPECT_TRUE(isInsideAt(5.5, 5.5));
  EXPECT_TRUE(isInsideAt(19.5, 23.5));
  EXPECT_TRUE(isInsideAt(39.5, 0.5));
  EXPECT_FALSE(isInsideAt(10.0, 9.5));
  EXPECT_FALSE(isInsideAt(16.5, 23.5));
  EXPECT_FALSE(isInsideAt(30.5, 6.5));
  EXPECT_FALSE(isInsideAt(20.0, 0.5));
  EXPECT_FALSE(isInsideAt(41.0, 15.0));
}

/** @brief A cell counts as occupied from the given occupancy on. */
TEST(GridToReference, TakesCellsFromThresholdOnAsOccupied)
{
  const Pose first_cell{0.5, 0.5, 0.0};
  const std::size_t ray_plus_x = 2;
  std::vector<double> ranges(4);
  std::vector<double> known(4);
  const auto rangeAlongRow = [&](std::int8_t second_cell)
  {
    const OccupancyGrid grid{5, 1, 1.0, {0.0, 0.0, 0.0},
      {free_cell, second_cell, second_cell, occupied_cell, occupied_cell}};
    castScan(first_cell, gridToReference(grid, occupied_from), ranges, known);
    return ranges[ray_plus_x];
  };

  EXPECT_DOUBLE_EQ(rangeAlongRow(occupied_from), 1.0);
  EXPECT_DOUBLE_EQ(rangeAlongRow(occupied_from - 1), 3.0);
}

/** @brief Returns a grid on which the cells with their middle in the irregular
 * room are free and the others are occupied. */
OccupancyGrid gridOfRoom(double resolution_m)
{
  const Reference room{irregularRoom()};
  const double margin_m = 0.5;
  const double side_m = 7.0;
  const std::size_t side = static_cast<std::size_t>(side_m / resolution_m);
  OccupancyGrid grid{side, side, resolution_m, {-margin_m, -margin_m, 0.0},
    {}};
  for (std::size_t i = 0; i < side * side; ++i)
  {
    const Pose middle = worldPose(grid, {static_cast<double>(i % side) + 0.5,
      static_cast<double>(i / side) + 0.5, 0.0});
    grid.cells.push_back(
      isInside(middle, room) ? free_cell : occupied_cell);
  }
  return grid;
}

/** @brief A scan of a room matches the grid of that room at the true pose, to
 * within the side of a cell. */
TEST(GridToReference, LetsScanOfRoomMatchItsGrid)
{
  const std::size_t ray_count = 360;
  const double resolution_m = 0.05;
  const double room_size_m = 5.0;
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.75, 1.75, 0.1};

  const Estimate estimate = JointEstimator({}, ray_count).match(
    scanAt(truth, irregularRoom(), ray_count),
    gridToReference(gridOfRoom(resolution_m), occupied_from), initial,
    std::nullopt, {}).value();

  EXPECT_LE(positionDifference(estimate.pose, truth), resolution_m);
  EXPECT_LE(headingDifference(estimate.pose, truth),
    resolution_m / room_size_m);
}

}  // namespace
}  // namespace chord_localisation::test
