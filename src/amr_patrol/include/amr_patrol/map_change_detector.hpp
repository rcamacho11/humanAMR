// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0
//
// Detects objects that are present in a live LiDAR scan but absent from the
// static map ("map differencing"), and groups them into person-sized clusters.

#pragma once

#include <vector>

#include "amr_patrol/grid_map.hpp"

namespace amr_patrol
{

struct Cluster
{
  Point2D centroid;
  double width{0.0};       // bounding-box diagonal, metres
  std::size_t num_points{0};
};

class MapChangeDetector
{
public:
  struct Params
  {
    // A scan point closer than this to a mapped obstacle is "explained" by the
    // map. Absorbs localisation error and map discretisation.
    double map_tolerance{0.30};
    // Points closer than this are joined into the same cluster. Large enough
    // to merge the two legs of a person into one object.
    double cluster_tolerance{0.40};
    std::size_t min_cluster_points{4};
    double min_cluster_width{0.10};
    double max_cluster_width{1.00};
    // If more than this fraction of in-map points are unexplained, the robot
    // is probably mislocalised and the scan is rejected instead of producing
    // a burst of false detections.
    double max_unexplained_ratio{0.35};
  };

  struct Result
  {
    std::vector<Point2D> unexplained_points;
    std::vector<Cluster> clusters;   // only clusters that pass the size gate
    bool rejected_as_mislocalised{false};
  };

  MapChangeDetector() = default;
  explicit MapChangeDetector(const Params & params);

  void set_map(const GridMap & map);
  bool has_map() const {return !map_.empty();}
  const Params & params() const {return params_;}

  /// @param points scan endpoints already transformed into the map frame.
  Result process(const std::vector<Point2D> & points) const;

  /// Single-linkage Euclidean clustering (exposed for testing).
  static std::vector<std::vector<Point2D>> euclidean_clusters(
    const std::vector<Point2D> & points, double tolerance);

private:
  Params params_;
  GridMap map_;
  std::vector<float> obstacle_distance_;  // metres to nearest occupied cell
};

}  // namespace amr_patrol
