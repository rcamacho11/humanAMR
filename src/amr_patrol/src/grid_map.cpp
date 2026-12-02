// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include "amr_patrol/grid_map.hpp"

#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <utility>

namespace amr_patrol
{

double distance(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

GridMap::GridMap(
  int width, int height, double resolution, double origin_x, double origin_y,
  std::vector<int8_t> data, int8_t occupied_threshold)
: width_(width),
  height_(height),
  resolution_(resolution),
  origin_x_(origin_x),
  origin_y_(origin_y),
  occupied_threshold_(occupied_threshold),
  data_(std::move(data))
{
  if (width_ < 0 || height_ < 0 || resolution_ <= 0.0) {
    throw std::invalid_argument("GridMap: invalid dimensions or resolution");
  }
  if (data_.size() != static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_)) {
    throw std::invalid_argument("GridMap: data size does not match width * height");
  }
}

bool GridMap::in_bounds(const Cell & c) const
{
  return c.x >= 0 && c.y >= 0 && c.x < width_ && c.y < height_;
}

std::optional<Cell> GridMap::world_to_cell(const Point2D & p) const
{
  const Cell c{
    static_cast<int>(std::floor((p.x - origin_x_) / resolution_)),
    static_cast<int>(std::floor((p.y - origin_y_) / resolution_))};
  if (!in_bounds(c)) {
    return std::nullopt;
  }
  return c;
}

Point2D GridMap::cell_to_world(const Cell & c) const
{
  return {origin_x_ + (c.x + 0.5) * resolution_, origin_y_ + (c.y + 0.5) * resolution_};
}

int8_t GridMap::value(const Cell & c) const {return data_[index(c)];}
bool GridMap::is_unknown(const Cell & c) const {return value(c) < 0;}
bool GridMap::is_occupied(const Cell & c) const {return value(c) >= occupied_threshold_;}
bool GridMap::is_free(const Cell & c) const
{
  const int8_t v = value(c);
  return v >= 0 && v < occupied_threshold_;
}

namespace
{

// 1D squared Euclidean distance transform of a sampled function
// (Felzenszwalb & Huttenlocher, "Distance Transforms of Sampled Functions", 2012).
void edt_1d(const std::vector<double> & f, std::vector<double> & d)
{
  const int n = static_cast<int>(f.size());
  std::vector<int> v(n);
  std::vector<double> z(n + 1);
  int k = 0;
  v[0] = 0;
  z[0] = -std::numeric_limits<double>::infinity();
  z[1] = std::numeric_limits<double>::infinity();
  for (int q = 1; q < n; ++q) {
    double s = 0.0;
    while (true) {
      const int p = v[k];
      s = ((f[q] + q * q) - (f[p] + p * p)) / (2.0 * q - 2.0 * p);
      if (s > z[k]) {  // z[0] = -inf, so this always holds once k == 0
        break;
      }
      --k;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<double>::infinity();
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {
      ++k;
    }
    const int p = v[k];
    d[q] = (q - p) * (q - p) + f[p];
  }
}

}  // namespace

std::vector<float> GridMap::distance_field(bool unknown_is_obstacle) const
{
  // Large finite stand-in for "infinitely far" that survives the arithmetic
  // in edt_1d without overflowing.
  const double kFar = 1e12;
  const std::size_t n = data_.size();
  if (n == 0) {
    return {};
  }
  std::vector<double> grid(n);
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const Cell c{x, y};
      const bool obstacle = is_occupied(c) || (unknown_is_obstacle && is_unknown(c));
      grid[index(c)] = obstacle ? 0.0 : kFar;
    }
  }

  // Pass 1: along columns.
  std::vector<double> f(height_), d(height_);
  for (int x = 0; x < width_; ++x) {
    for (int y = 0; y < height_; ++y) {f[y] = grid[index({x, y})];}
    edt_1d(f, d);
    for (int y = 0; y < height_; ++y) {grid[index({x, y})] = d[y];}
  }

  // Pass 2: along rows.
  f.assign(width_, 0.0);
  d.assign(width_, 0.0);
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {f[x] = grid[index({x, y})];}
    edt_1d(f, d);
    for (int x = 0; x < width_; ++x) {grid[index({x, y})] = d[x];}
  }

  std::vector<float> out(n);
  for (std::size_t i = 0; i < n; ++i) {
    out[i] = grid[i] >= kFar ?
      std::numeric_limits<float>::infinity() :
      static_cast<float>(std::sqrt(grid[i]) * resolution_);
  }
  return out;
}

bool GridMap::line_of_sight(const Point2D & a, const Point2D & b) const
{
  const auto ca = world_to_cell(a);
  const auto cb = world_to_cell(b);
  if (!ca || !cb) {
    return false;
  }

  int x0 = ca->x, y0 = ca->y;
  const int x1 = cb->x, y1 = cb->y;
  const int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  const int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;

  while (true) {
    if (!is_free({x0, y0})) {
      return false;
    }
    if (x0 == x1 && y0 == y1) {
      return true;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {err += dy; x0 += sx;}
    if (e2 <= dx) {err += dx; y0 += sy;}
  }
}

}  // namespace amr_patrol
