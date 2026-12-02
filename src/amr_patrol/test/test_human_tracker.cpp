// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <vector>

#include "amr_patrol/human_tracker.hpp"

using amr_patrol::Cluster;
using amr_patrol::HumanTracker;

namespace
{
Cluster at(double x, double y) {return Cluster{{x, y}, 0.4, 8};}
}  // namespace

TEST(HumanTracker, ConfirmsOnlyAfterRepeatedObservations)
{
  HumanTracker tracker;  // min_hits = 5
  for (int i = 0; i < 4; ++i) {
    EXPECT_TRUE(tracker.update({at(3.0 + 0.02 * i, 4.0)}, 0.1 * i).empty());
  }
  const auto confirmed = tracker.update({at(3.0, 4.0)}, 0.4);
  ASSERT_EQ(confirmed.size(), 1u);
  EXPECT_NEAR(confirmed[0].x, 3.03, 0.02);
  EXPECT_NEAR(confirmed[0].y, 4.0, 1e-9);
}

TEST(HumanTracker, DoesNotReportSamePersonTwice)
{
  HumanTracker tracker;
  int reports = 0;
  for (int i = 0; i < 50; ++i) {
    // Re-observed from a slightly different angle each pass.
    reports += static_cast<int>(tracker.update({at(3.0 + 0.3 * (i % 3), 4.0)}, 0.1 * i).size());
  }
  EXPECT_EQ(reports, 1);
  EXPECT_EQ(tracker.confirmed().size(), 1u);
}

TEST(HumanTracker, TracksMultiplePeopleIndependently)
{
  HumanTracker tracker;
  std::size_t total = 0;
  for (int i = 0; i < 5; ++i) {
    total += tracker.update({at(1.0, 1.0), at(6.0, 6.0)}, 0.1 * i).size();
  }
  EXPECT_EQ(total, 2u);
}

TEST(HumanTracker, IgnoresTransientNoise)
{
  HumanTracker tracker;
  for (int i = 0; i < 40; ++i) {
    // A different spurious blob every scan never accumulates evidence.
    tracker.update({at(i * 1.0, 0.0)}, 0.1 * i);
  }
  EXPECT_TRUE(tracker.confirmed().empty());
}

TEST(HumanTracker, CandidatesExpire)
{
  HumanTracker tracker;  // candidate_timeout = 2 s
  for (int i = 0; i < 4; ++i) {
    tracker.update({at(2.0, 2.0)}, 0.1 * i);
  }
  tracker.update({}, 5.0);
  EXPECT_TRUE(tracker.candidates().empty());
  // Evidence starts over, so one more sighting is not enough.
  EXPECT_TRUE(tracker.update({at(2.0, 2.0)}, 5.1).empty());
}
