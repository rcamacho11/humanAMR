// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "amr_patrol/coverage_planner.hpp"
#include "test_helpers.hpp"

using amr_patrol::CoveragePlanner;
using amr_patrol::GridMap;
using amr_patrol::Point2D;
using State = CoveragePlanner::State;

namespace
{

// 20 m x 10 m, split into two rooms by a wall at x = 10 m with a doorway
// at the top (y in [8, 9] m).
GridMap two_rooms()
{
  const auto room = amr_patrol::test::make_room(200, 100);
  std::vector<int8_t> data(200 * 100);
  for (int y = 0; y < 100; ++y) {
    for (int x = 0; x < 200; ++x) {
      data[room.index({x, y})] = room.value({x, y});
      if (x == 100 && !(y >= 80 && y < 90)) {
        data[room.index({x, y})] = 100;
      }
    }
  }
  return GridMap(200, 100, 0.1, 0, 0, data);
}

CoveragePlanner make_planner()
{
  CoveragePlanner::Params p;
  p.waypoint_spacing = 1.0;
  p.min_clearance = 0.45;
  p.sensing_radius = 4.0;
  CoveragePlanner planner(p);
  planner.set_map(two_rooms());
  return planner;
}

}  // namespace

TEST(CoveragePlanner, WaypointsRespectClearance)
{
  const auto planner = make_planner();
  ASSERT_FALSE(planner.waypoints().empty());
  for (const auto & wp : planner.waypoints()) {
    EXPECT_GE(wp.position.x, 0.5);
    EXPECT_LE(wp.position.x, 19.5);
    EXPECT_GE(wp.position.y, 0.5);
    EXPECT_LE(wp.position.y, 9.5);
    EXPECT_GE(std::abs(wp.position.x - 10.05), 0.45);  // not hugging the dividing wall
  }
}

TEST(CoveragePlanner, WallsBlockObservation)
{
  auto planner = make_planner();
  const Point2D robot{8.0, 3.0};  // left room, near the dividing wall
  EXPECT_GT(planner.observe_from(robot), 0u);
  for (const auto & wp : planner.waypoints()) {
    if (wp.position.x > 10.0) {
      // Within 4 m of the robot but on the other side of the wall.
      EXPECT_EQ(wp.state, State::kPending) << wp.position.x << ", " << wp.position.y;
    }
  }
}

TEST(CoveragePlanner, NextIsNearestPendingAndCoverageCompletes)
{
  auto planner = make_planner();
  const Point2D robot{2.0, 2.0};
  const auto first = planner.next(robot);
  ASSERT_TRUE(first.has_value());
  EXPECT_LT(amr_patrol::distance(planner.waypoints()[*first].position, robot), 0.8);

  // Visiting every viewpoint (or giving up on it) must terminate.
  std::size_t steps = 0;
  Point2D pos = robot;
  while (const auto next = planner.next(pos)) {
    pos = planner.waypoints()[*next].position;
    planner.observe_from(pos);
    ASSERT_LT(++steps, planner.waypoints().size());
  }
  EXPECT_TRUE(planner.complete());
  EXPECT_EQ(planner.count(State::kObserved), planner.waypoints().size());
}

TEST(CoveragePlanner, UnreachableWaypointsAreSkipped)
{
  auto planner = make_planner();
  const Point2D robot{2.0, 2.0};
  const auto first = *planner.next(robot);
  planner.mark_unreachable(first);
  const auto second = planner.next(robot);
  ASSERT_TRUE(second.has_value());
  EXPECT_NE(*second, first);
  EXPECT_EQ(planner.count(State::kUnreachable), 1u);
}
