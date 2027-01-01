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

#ifndef CHORD_LOCALISATION_OCCUPANCY_GRID_HPP
#define CHORD_LOCALISATION_OCCUPANCY_GRID_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

/** @brief A map of square cells, laid out as ROS lays out its occupancy
 * grids. */
struct OccupancyGrid
{
  std::size_t width;
  std::size_t height;
  /** @brief The side of a cell, in metres. */
  double resolution_m;
  /** @brief The outer corner of the first cell, with the heading of a row. */
  Pose origin;
  /** @brief The occupancy of each cell in percent, row by row. A negative
   * value stands for a cell of which nothing is known. */
  std::vector<std::int8_t> cells;
};

/**
 * @brief Returns the boundary of the free cells of a grid as the reference of
 * a scan.
 *
 * Its edges run along the rows and the columns. An edge beside an occupied
 * cell is a wall. It runs through the middle of that cell, because the grid
 * does not say where in the cell the surface lies. A single occupied cell with
 * no occupied cell around it keeps its four sides. An edge beside an unknown
 * cell or beside the end of the grid is a gap.
 *
 * @param[in] grid The grid.
 * @param[in] occupied_from The least occupancy of an occupied cell, in percent.
 */
Reference gridToReference(const OccupancyGrid& grid,
  std::int8_t occupied_from);

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_OCCUPANCY_GRID_HPP
