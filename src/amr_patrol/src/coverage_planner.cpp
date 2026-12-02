// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include "amr_patrol/coverage_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace amr_patrol
{

CoveragePlanner::CoveragePlanner(const Params & params)
: params_(params) {}

std::size_t CoveragePlanner::set_map(const GridMap & map)
{
  map_ = map;
  waypoints_.clear();
  if (map_.empty()) {
    return 0;
  }

  // Unknown space counts as an obstacle for clearance: we never want to send
  // the robot to the edge of the mapped area.
  const auto clearance = map_.distance_field(/*unknown_is_obstacle=*/true);
  const int step = std::max(1, static_cast<int>(std::lround(params_.waypoint_spacing /
    map_.resolution())));

  for (int y = step / 2; y < map_.height(); y += step) {
    for (int x = step / 2; x < map_.width(); x += step) {
      const Cell c{x, y};
      if (map_.is_free(c) && clearance[map_.index(c)] >= params_.min_clearance) {
        waypoints_.push_back({map_.cell_to_world(c), State::kPending});
      }
    }
  }
  return waypoints_.size();
}

std::size_t CoveragePlanner::observe_from(const Point2D & robot)
{
  std::size_t newly = 0;
  for (auto & wp : waypoints_) {
    if (wp.state != State::kPending) {
      continue;
    }
    if (distance(wp.position, robot) <= params_.sensing_radius &&
      map_.line_of_sight(robot, wp.position))
    {
      wp.state = State::kObserved;
      ++newly;
    }
  }
  return newly;
}

void CoveragePlanner::mark_unreachable(std::size_t index)
{
  if (index < waypoints_.size() && waypoints_[index].state == State::kPending) {
    waypoints_[index].state = State::kUnreachable;
  }
}

std::optional<std::size_t> CoveragePlanner::next(const Point2D & robot) const
{
  std::optional<std::size_t> best;
  double best_dist = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < waypoints_.size(); ++i) {
    if (waypoints_[i].state != State::kPending) {
      continue;
    }
    const double d = distance(waypoints_[i].position, robot);
    if (d < best_dist) {
      best_dist = d;
      best = i;
    }
  }
  return best;
}

std::size_t CoveragePlanner::count(State s) const
{
  return static_cast<std::size_t>(std::count_if(
           waypoints_.begin(), waypoints_.end(),
           [s](const Waypoint & w) {return w.state == s;}));
}

}  // namespace amr_patrol
