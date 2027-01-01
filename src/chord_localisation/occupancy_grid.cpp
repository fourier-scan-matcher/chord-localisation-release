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

#include "chord_localisation/occupancy_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace chord_localisation
{

namespace
{

/** @brief What a cell is to a ray. */
enum class Cell
{
  free,
  occupied,
  unknown
};

/** @brief A corner of a cell, counted in cells from the origin of the grid. */
struct Corner
{
  std::size_t column;
  std::size_t row;
};

/** @brief A straight part of a boundary. */
struct Run
{
  Corner start;
  std::size_t direction;
  /** @brief The cells to the right of the run, which are not free. */
  Cell side;
};

/** @brief The directions along the sides of the cells, counter-clockwise. */
constexpr std::size_t direction_count = 4;
/** @brief The step along each direction, in cells. */
constexpr std::array<int, direction_count> column_steps{1, 0, -1, 0};
constexpr std::array<int, direction_count> row_steps{0, 1, 0, -1};

/** @brief How far a wall lies behind the side of its cells, in cells. */
constexpr double wall_depth = 0.5;
/** @brief A turn to the right, as steps through the directions. */
constexpr std::size_t right_turn = direction_count - 1;
/** @brief The turns that a boundary may take at a corner, as steps through the
 * directions, the one to the left first. */
constexpr std::array<std::size_t, 3> turns{1, 0, right_turn};

/** @brief Follows the boundaries of the free cells of a grid. A side of a cell
 * runs from a corner in a direction, with a free cell to its left and a cell
 * that is not free to its right. */
class BoundaryTracer
{
  public:

  BoundaryTracer(const OccupancyGrid& grid, std::int8_t occupied_from)
  : grid_(grid),
    occupied_from_(occupied_from),
    is_traced_((grid.width + 1) * (grid.height + 1) * direction_count)
  {
  }

  /** @brief Returns every boundary as one ring. */
  Reference trace();

  private:

  /** @brief Returns what the cell to the right of a corner and a direction is,
   * and with a turn of 1 what the cell to the left is. */
  Cell cellBeside(const Corner& corner, std::size_t direction,
    std::size_t turn) const;

  /** @brief Returns whether a boundary runs from a corner in a direction. */
  bool isBoundary(const Corner& corner, std::size_t direction) const;

  /** @brief Follows one boundary round and adds it as a ring. */
  void traceRing(const Corner& first, std::size_t first_direction);

  /** @brief Adds the ring of a boundary, with its walls at a depth behind the
   * sides of the cells. */
  void addRing(const std::vector<Run>& runs, double depth);

  /** @brief Returns the world position of a point in cells. */
  Point position(double column, double row) const;

  std::size_t indexOf(const Corner& corner, std::size_t direction) const
  {
    return (corner.row * (grid_.width + 1) + corner.column) *
      direction_count + direction;
  }

  const OccupancyGrid& grid_;
  std::int8_t occupied_from_;
  std::vector<bool> is_traced_;
  Reference reference_;
};

/**
 * @details It goes over the corners row by row. The first corner of a boundary
 * that it meets lies in the lowest row of that boundary and is the first one
 * there. So the boundary turns at it, and its ring can start there.
 */
Reference BoundaryTracer::trace()
{
  for (Corner corner{0, 0}; corner.row <= grid_.height; ++corner.row)
  {
    for (corner.column = 0; corner.column <= grid_.width; ++corner.column)
    {
      for (std::size_t i = 0; i < direction_count; ++i)
      {
        if (isBoundary(corner, i) && !is_traced_[indexOf(corner, i)])
        {
          traceRing(corner, i);
        }
      }
    }
  }
  return std::move(reference_);
}

/** @details The four cells around a corner follow one another
 * counter-clockwise. The one between directions d - 1 and d lies to the right
 * of direction d. A cell beyond the end of the grid is unknown. */
Cell BoundaryTracer::cellBeside(const Corner& corner, std::size_t direction,
  std::size_t turn) const
{
  const std::size_t quarter = (direction + turn) % direction_count;
  const bool is_left = quarter == 2 || quarter == 3;
  const bool is_below = quarter == 0 || quarter == 3;
  if ((is_left && corner.column == 0) || (is_below && corner.row == 0))
  {
    return Cell::unknown;
  }
  const std::size_t column = corner.column - (is_left ? 1 : 0);
  const std::size_t row = corner.row - (is_below ? 1 : 0);
  if (column == grid_.width || row == grid_.height)
  {
    return Cell::unknown;
  }
  const std::int8_t occupancy = grid_.cells[row * grid_.width + column];
  if (occupancy < 0)
  {
    return Cell::unknown;
  }
  return occupancy < occupied_from_ ? Cell::free : Cell::occupied;
}

bool BoundaryTracer::isBoundary(const Corner& corner,
  std::size_t direction) const
{
  return cellBeside(corner, direction, 1) == Cell::free &&
    cellBeside(corner, direction, 0) != Cell::free;
}

/**
 * @details A run ends where the boundary turns, or where its other side changes
 * between occupied and unknown. Where two boundaries touch at a corner, it
 * turns left and so stays beside the same free cell. The two occupied cells
 * that touch there then belong to one wall. A boundary of four sides that
 * turns right goes around a single cell.
 */
void BoundaryTracer::traceRing(const Corner& first,
  std::size_t first_direction)
{
  std::vector<Run> runs;
  std::size_t side_count = 0;
  Corner corner = first;
  std::size_t direction = first_direction;
  while (!is_traced_[indexOf(corner, direction)])
  {
    is_traced_[indexOf(corner, direction)] = true;
    ++side_count;
    const Cell side = cellBeside(corner, direction, 0);
    if (runs.empty() || direction != runs.back().direction ||
      side != runs.back().side)
    {
      runs.push_back({corner, direction, side});
    }

    corner.column += column_steps[direction];
    corner.row += row_steps[direction];
    direction = (direction + *std::ranges::find_if(turns,
      [&](std::size_t turn)
      {
        return isBoundary(corner, (direction + turn) % direction_count);
      })) % direction_count;
  }
  const bool is_single_cell = side_count == direction_count &&
    runs[1].direction == (first_direction + right_turn) % direction_count;
  addRing(runs, is_single_cell ? 0.0 : wall_depth);
}

/**
 * @details The vertex between two runs moves to the right of each of them that
 * is a wall, and once only when both run in one direction.
 */
void BoundaryTracer::addRing(const std::vector<Run>& runs, double depth)
{
  const std::size_t first_vertex = reference_.outline.size();
  if (first_vertex > 0)
  {
    reference_.ring_starts.push_back(first_vertex);
  }
  for (std::size_t i = 0; i < runs.size(); ++i)
  {
    const Run& before = i > 0 ? runs[i - 1] : runs.back();
    const Run& after = runs[i];
    double column = static_cast<double>(after.start.column);
    double row = static_cast<double>(after.start.row);
    const auto moveBehind = [&](const Run& run)
    {
      column += depth * row_steps[run.direction];
      row -= depth * column_steps[run.direction];
    };
    if (after.side == Cell::occupied)
    {
      moveBehind(after);
    }
    if (before.side == Cell::occupied &&
      (after.side != Cell::occupied || after.direction != before.direction))
    {
      moveBehind(before);
    }

    if (before.side == Cell::unknown)
    {
      reference_.gaps.push_back(reference_.outline.size());
    }
    reference_.outline.push_back(position(column, row));
  }
}

Point BoundaryTracer::position(double column, double row) const
{
  const Pose& origin = grid_.origin;
  const double along = grid_.resolution_m * column;
  const double across = grid_.resolution_m * row;
  const double cosine = std::cos(origin.heading);
  const double sine = std::sin(origin.heading);
  return {origin.x + cosine * along - sine * across,
    origin.y + sine * along + cosine * across};
}

}  // namespace

Reference gridToReference(const OccupancyGrid& grid,
  std::int8_t occupied_from)
{
  return BoundaryTracer(grid, occupied_from).trace();
}

}  // namespace chord_localisation
