// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cmath>
#include <string>

#include "amr_patrol/grid_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace amr_patrol
{

/// Convert a nav_msgs/OccupancyGrid. Assumes the map origin is not rotated,
/// which holds for maps produced by map_server and slam_toolbox.
inline GridMap from_msg(const nav_msgs::msg::OccupancyGrid & msg)
{
  return GridMap(
    static_cast<int>(msg.info.width), static_cast<int>(msg.info.height),
    msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y,
    msg.data);
}

/// True if the map origin has a non-trivial yaw (unsupported).
inline bool has_rotated_origin(const nav_msgs::msg::OccupancyGrid & msg)
{
  const auto & q = msg.info.origin.orientation;
  return std::abs(q.z) > 1e-3 || std::abs(q.x) > 1e-3 || std::abs(q.y) > 1e-3;
}

}  // namespace amr_patrol
