// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cmath>
#include <vector>

#include "amr_patrol/grid_map.hpp"

namespace amr_patrol::test
{

/// Empty rectangular room: free interior bounded by one-cell walls.
inline GridMap make_room(int w, int h, double res = 0.1, double ox = 0.0, double oy = 0.0)
{
  std::vector<int8_t> data(static_cast<std::size_t>(w) * h, 0);
  for (int x = 0; x < w; ++x) {
    data[x] = 100;
    data[static_cast<std::size_t>(h - 1) * w + x] = 100;
  }
  for (int y = 0; y < h; ++y) {
    data[static_cast<std::size_t>(y) * w] = 100;
    data[static_cast<std::size_t>(y) * w + w - 1] = 100;
  }
  return GridMap(w, h, res, ox, oy, data);
}

/// Points on a circle, roughly what a LiDAR sees of a person's legs.
inline std::vector<Point2D> blob(const Point2D & c, double radius, int n)
{
  std::vector<Point2D> pts;
  for (int i = 0; i < n; ++i) {
    const double a = M_PI * i / n;  // the half facing the sensor
    pts.push_back({c.x + radius * std::cos(a), c.y + radius * std::sin(a)});
  }
  return pts;
}

}  // namespace amr_patrol::test
