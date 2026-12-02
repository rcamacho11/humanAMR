// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include "amr_patrol/map_change_detector.hpp"

#include <algorithm>
#include <limits>
#include <numeric>

namespace amr_patrol
{

MapChangeDetector::MapChangeDetector(const Params & params)
: params_(params) {}

void MapChangeDetector::set_map(const GridMap & map)
{
  map_ = map;
  // Unknown space is NOT treated as an obstacle here: a return from unknown
  // space is ignored entirely (see process()), not "explained".
  obstacle_distance_ = map_.distance_field(/*unknown_is_obstacle=*/false);
}

MapChangeDetector::Result MapChangeDetector::process(const std::vector<Point2D> & points) const
{
  Result result;
  if (map_.empty()) {
    return result;
  }

  std::size_t in_map = 0;
  for (const auto & p : points) {
    const auto cell = map_.world_to_cell(p);
    if (!cell || map_.is_unknown(*cell)) {
      continue;  // nothing to compare against
    }
    ++in_map;
    if (obstacle_distance_[map_.index(*cell)] > params_.map_tolerance) {
      result.unexplained_points.push_back(p);
    }
  }

  if (in_map > 0 &&
    static_cast<double>(result.unexplained_points.size()) / in_map > params_.max_unexplained_ratio)
  {
    result.rejected_as_mislocalised = true;
    return result;
  }

  for (const auto & group : euclidean_clusters(result.unexplained_points,
    params_.cluster_tolerance))
  {
    if (group.size() < params_.min_cluster_points) {
      continue;
    }
    double min_x = std::numeric_limits<double>::max(), max_x = -min_x;
    double min_y = min_x, max_y = -min_x;
    Point2D sum;
    for (const auto & p : group) {
      min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
      min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
      sum.x += p.x; sum.y += p.y;
    }
    Cluster c;
    c.num_points = group.size();
    c.centroid = {sum.x / group.size(), sum.y / group.size()};
    c.width = distance({min_x, min_y}, {max_x, max_y});
    if (c.width >= params_.min_cluster_width && c.width <= params_.max_cluster_width) {
      result.clusters.push_back(c);
    }
  }
  return result;
}

std::vector<std::vector<Point2D>> MapChangeDetector::euclidean_clusters(
  const std::vector<Point2D> & points, double tolerance)
{
  // Union-find over all pairs. The input is the (small) set of unexplained
  // points from one scan, so O(n^2) is cheaper than building a k-d tree.
  const std::size_t n = points.size();
  std::vector<std::size_t> parent(n);
  std::iota(parent.begin(), parent.end(), 0);
  auto find = [&parent](std::size_t i) {
      while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
      }
      return i;
    };

  const double tol2 = tolerance * tolerance;
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      const double dx = points[i].x - points[j].x;
      const double dy = points[i].y - points[j].y;
      if (dx * dx + dy * dy <= tol2) {
        parent[find(i)] = find(j);
      }
    }
  }

  std::vector<std::vector<Point2D>> clusters;
  std::vector<long> slot(n, -1);
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t root = find(i);
    if (slot[root] < 0) {
      slot[root] = static_cast<long>(clusters.size());
      clusters.emplace_back();
    }
    clusters[slot[root]].push_back(points[i]);
  }
  return clusters;
}

}  // namespace amr_patrol
