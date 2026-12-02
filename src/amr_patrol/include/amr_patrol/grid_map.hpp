// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0
//
// Lightweight, ROS-independent view of a 2D occupancy grid plus the geometric
// queries the patrol and detection logic need. Keeping this free of ROS types
// lets the algorithms be unit tested without a running ROS graph.

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace amr_patrol
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

double distance(const Point2D & a, const Point2D & b);

struct Cell
{
  int x{0};
  int y{0};
};

/// Occupancy grid in the same convention as nav_msgs/OccupancyGrid:
/// row-major, origin at the lower-left corner of cell (0, 0),
/// values 0..100 = occupancy probability, -1 = unknown.
class GridMap
{
public:
  GridMap() = default;
  GridMap(
    int width, int height, double resolution, double origin_x, double origin_y,
    std::vector<int8_t> data, int8_t occupied_threshold = 50);

  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}
  bool empty() const {return data_.empty();}

  bool in_bounds(const Cell & c) const;
  std::optional<Cell> world_to_cell(const Point2D & p) const;
  Point2D cell_to_world(const Cell & c) const;  // cell center

  int8_t value(const Cell & c) const;
  bool is_unknown(const Cell & c) const;
  bool is_occupied(const Cell & c) const;
  bool is_free(const Cell & c) const;

  /// Exact Euclidean distance (metres) from every cell to the nearest
  /// occupied cell (and optionally unknown cell), computed with the
  /// Felzenszwalb-Huttenlocher separable distance transform in O(W*H).
  std::vector<float> distance_field(bool unknown_is_obstacle) const;

  /// True if the straight segment a->b crosses only free cells
  /// (Bresenham traversal). Endpoints outside the map return false.
  bool line_of_sight(const Point2D & a, const Point2D & b) const;

  std::size_t index(const Cell & c) const
  {
    return static_cast<std::size_t>(c.y) * width_ + c.x;
  }

private:
  int width_{0};
  int height_{0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  int8_t occupied_threshold_{50};
  std::vector<int8_t> data_;
};

}  // namespace amr_patrol
