// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "amr_patrol/grid_map.hpp"
#include "test_helpers.hpp"

using amr_patrol::Cell;
using amr_patrol::GridMap;
using amr_patrol::Point2D;

TEST(GridMap, RejectsMismatchedData)
{
  EXPECT_THROW(GridMap(3, 3, 0.1, 0, 0, std::vector<int8_t>(8, 0)), std::invalid_argument);
}

TEST(GridMap, WorldCellRoundTripWithOffsetOrigin)
{
  const GridMap map(20, 10, 0.5, -3.0, 2.0, std::vector<int8_t>(200, 0));
  const auto c = map.world_to_cell({-0.7, 4.3});
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->x, 4);
  EXPECT_EQ(c->y, 4);
  const auto p = map.cell_to_world(*c);
  EXPECT_DOUBLE_EQ(p.x, -0.75);
  EXPECT_DOUBLE_EQ(p.y, 4.25);
  EXPECT_FALSE(map.world_to_cell({-3.1, 2.5}).has_value());
  EXPECT_FALSE(map.world_to_cell({0.0, 7.0}).has_value());
}

TEST(GridMap, OccupancyClassification)
{
  const GridMap map(3, 1, 1.0, 0, 0, {-1, 10, 90});
  EXPECT_TRUE(map.is_unknown({0, 0}));
  EXPECT_TRUE(map.is_free({1, 0}));
  EXPECT_TRUE(map.is_occupied({2, 0}));
  EXPECT_FALSE(map.is_free({0, 0}));
}

TEST(GridMap, DistanceFieldIsExactEuclidean)
{
  std::vector<int8_t> data(10 * 10, 0);
  data[0] = 100;  // single obstacle at cell (0, 0)
  const GridMap map(10, 10, 0.1, 0, 0, data);
  const auto d = map.distance_field(false);
  EXPECT_FLOAT_EQ(d[map.index({0, 0})], 0.0f);
  EXPECT_NEAR(d[map.index({5, 0})], 0.5, 1e-6);
  EXPECT_NEAR(d[map.index({3, 4})], 0.5, 1e-6);  // 3-4-5 triangle
  EXPECT_NEAR(d[map.index({9, 9})], 0.9 * std::sqrt(2.0), 1e-6);
}

TEST(GridMap, DistanceFieldUnknownHandling)
{
  const GridMap map(5, 1, 1.0, 0, 0, {-1, 0, 0, 0, 0});
  EXPECT_TRUE(std::isinf(map.distance_field(false)[4]));
  EXPECT_FLOAT_EQ(map.distance_field(true)[4], 4.0f);
}

TEST(GridMap, LineOfSightBlockedByWall)
{
  auto map = amr_patrol::test::make_room(50, 50);
  // Interior wall at x = 2.5 m spanning most of the height.
  std::vector<int8_t> data(50 * 50);
  for (int y = 0; y < 50; ++y) {
    for (int x = 0; x < 50; ++x) {
      const Cell c{x, y};
      data[map.index(c)] = map.value(c);
      if (x == 25 && y < 40) {data[map.index(c)] = 100;}
    }
  }
  map = GridMap(50, 50, 0.1, 0, 0, data);
  EXPECT_TRUE(map.line_of_sight({1.0, 1.0}, {2.0, 3.0}));
  EXPECT_FALSE(map.line_of_sight({1.0, 1.0}, {4.0, 1.0}));
  EXPECT_TRUE(map.line_of_sight({1.0, 4.5}, {4.0, 4.5}));   // over the top of the wall
  EXPECT_FALSE(map.line_of_sight({1.0, 1.0}, {9.0, 1.0}));  // outside the map
}
