// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0
//
// Sensor-coverage planner for searching a known map.
//
// 1. Sample a lattice of candidate viewpoints over free space, keeping only
//    cells with enough clearance that Nav2 can actually reach them.
// 2. As the robot drives, mark every viewpoint it could see (within sensor
//    range AND with line of sight on the static map) as observed. Shelving
//    therefore correctly blocks coverage of the next aisle.
// 3. Always head to the nearest unobserved viewpoint (greedy next-best-view).
//
// Nav2 does the actual path planning (global planner + controller); this class
// only decides *where* to go next.

#pragma once

#include <optional>
#include <vector>

#include "amr_patrol/grid_map.hpp"

namespace amr_patrol
{

class CoveragePlanner
{
public:
  struct Params
  {
    double waypoint_spacing{1.5};   // lattice pitch, metres
    double min_clearance{0.45};     // metres from nearest obstacle/unknown
    double sensing_radius{4.0};     // a viewpoint within this range and in view is "observed"
  };

  enum class State { kPending, kObserved, kUnreachable };

  struct Waypoint
  {
    Point2D position;
    State state{State::kPending};
  };

  CoveragePlanner() = default;
  explicit CoveragePlanner(const Params & params);

  /// Build the viewpoint lattice. Returns the number of viewpoints.
  std::size_t set_map(const GridMap & map);

  /// Mark all pending viewpoints visible from @p robot as observed.
  /// @return number of viewpoints newly observed.
  std::size_t observe_from(const Point2D & robot);

  void mark_unreachable(std::size_t index);

  /// Index of the closest pending viewpoint, if any remain.
  std::optional<std::size_t> next(const Point2D & robot) const;

  const std::vector<Waypoint> & waypoints() const {return waypoints_;}
  std::size_t count(State s) const;
  bool complete() const {return count(State::kPending) == 0;}

private:
  Params params_;
  GridMap map_;
  std::vector<Waypoint> waypoints_;
};

}  // namespace amr_patrol
