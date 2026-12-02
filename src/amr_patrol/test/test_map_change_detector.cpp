// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <vector>

#include "amr_patrol/map_change_detector.hpp"
#include "test_helpers.hpp"

using amr_patrol::MapChangeDetector;
using amr_patrol::Point2D;
using amr_patrol::test::blob;
using amr_patrol::test::make_room;

namespace
{

// A scan of the bare room: points along the inside of each wall.
std::vector<Point2D> wall_points()
{
  std::vector<Point2D> pts;
  for (double t = 0.5; t < 9.5; t += 0.1) {
    pts.push_back({t, 0.05});
    pts.push_back({t, 9.95});
    pts.push_back({0.05, t});
    pts.push_back({9.95, t});
  }
  return pts;
}

MapChangeDetector make_detector()
{
  MapChangeDetector d;
  d.set_map(make_room(100, 100));  // 10 m x 10 m
  return d;
}

}  // namespace

TEST(MapChangeDetector, EmptyRoomProducesNothing)
{
  const auto result = make_detector().process(wall_points());
  EXPECT_TRUE(result.unexplained_points.empty());
  EXPECT_TRUE(result.clusters.empty());
  EXPECT_FALSE(result.rejected_as_mislocalised);
}

TEST(MapChangeDetector, FindsPersonSizedObject)
{
  auto pts = wall_points();
  const auto person = blob({5.0, 5.0}, 0.2, 8);
  pts.insert(pts.end(), person.begin(), person.end());

  const auto result = make_detector().process(pts);
  ASSERT_EQ(result.clusters.size(), 1u);
  EXPECT_NEAR(result.clusters[0].centroid.x, 5.0, 0.1);
  EXPECT_NEAR(result.clusters[0].centroid.y, 5.1, 0.1);
  EXPECT_EQ(result.clusters[0].num_points, 8u);
}

TEST(MapChangeDetector, MergesTwoLegsIntoOnePerson)
{
  auto pts = wall_points();
  for (const auto & leg : {blob({5.0, 5.0}, 0.06, 5), blob({5.3, 5.0}, 0.06, 5)}) {
    pts.insert(pts.end(), leg.begin(), leg.end());
  }
  EXPECT_EQ(make_detector().process(pts).clusters.size(), 1u);
}

TEST(MapChangeDetector, IgnoresPointsNearMappedWalls)
{
  auto pts = wall_points();
  pts.push_back({0.25, 5.0});  // 0.15 m off the wall: within map_tolerance
  EXPECT_TRUE(make_detector().process(pts).unexplained_points.empty());
}

TEST(MapChangeDetector, RejectsObjectsThatAreTooLargeOrTooSparse)
{
  auto pts = wall_points();
  for (double x = 3.0; x <= 5.0; x += 0.1) {
    pts.push_back({x, 5.0});  // 2 m long: a cart or pallet, not a person
  }
  pts.push_back({7.0, 7.0});  // lone noise return
  const auto result = make_detector().process(pts);
  EXPECT_FALSE(result.unexplained_points.empty());
  EXPECT_TRUE(result.clusters.empty());
}

TEST(MapChangeDetector, RejectsScanWhenMislocalised)
{
  auto pts = wall_points();
  for (auto & p : pts) {
    p.x += 1.0;  // whole scan shifted 1 m diagonally: localisation has failed
    p.y += 1.0;
  }
  const auto result = make_detector().process(pts);
  EXPECT_TRUE(result.rejected_as_mislocalised);
  EXPECT_TRUE(result.clusters.empty());
}

TEST(MapChangeDetector, IgnoresUnknownSpaceAndOutOfMap)
{
  std::vector<int8_t> data(100 * 100, -1);
  MapChangeDetector d;
  d.set_map(amr_patrol::GridMap(100, 100, 0.1, 0, 0, data));
  auto pts = blob({5.0, 5.0}, 0.2, 8);
  pts.push_back({50.0, 50.0});
  EXPECT_TRUE(d.process(pts).unexplained_points.empty());
}

TEST(MapChangeDetector, EuclideanClustersAreTransitive)
{
  // a-b and b-c are within tolerance, a-c is not: single linkage joins all three.
  const auto clusters = MapChangeDetector::euclidean_clusters(
    {{0, 0}, {0.3, 0}, {0.6, 0}, {5, 5}}, 0.35);
  ASSERT_EQ(clusters.size(), 2u);
  EXPECT_EQ(clusters[0].size() + clusters[1].size(), 4u);
}
