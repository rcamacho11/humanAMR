// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0

#include "amr_patrol/human_tracker.hpp"

#include <algorithm>
#include <limits>

namespace amr_patrol
{

HumanTracker::HumanTracker(const Params & params)
: params_(params) {}

bool HumanTracker::near_confirmed(const Point2D & p) const
{
  return std::any_of(
    confirmed_.begin(), confirmed_.end(),
    [&](const Point2D & h) {return distance(h, p) < params_.duplicate_radius;});
}

std::vector<Point2D> HumanTracker::update(
  const std::vector<Cluster> & clusters, double stamp_sec)
{
  // Expire stale candidates.
  candidates_.erase(
    std::remove_if(
      candidates_.begin(), candidates_.end(),
      [&](const Candidate & c) {return stamp_sec - c.last_seen > params_.candidate_timeout;}),
    candidates_.end());

  // Greedy nearest-neighbour association; each candidate takes at most one
  // cluster per scan so one object cannot be counted twice in a frame.
  std::vector<bool> taken(candidates_.size(), false);
  for (const auto & cluster : clusters) {
    if (near_confirmed(cluster.centroid)) {
      continue;  // already reported, don't spawn a new candidate
    }

    std::size_t best = candidates_.size();
    double best_dist = params_.association_radius;
    for (std::size_t i = 0; i < candidates_.size(); ++i) {
      const double d = distance(candidates_[i].position, cluster.centroid);
      if (!taken[i] && d < best_dist) {
        best = i;
        best_dist = d;
      }
    }

    if (best == candidates_.size()) {
      candidates_.push_back({cluster.centroid, 1, stamp_sec});
      taken.push_back(true);
      continue;
    }

    auto & c = candidates_[best];
    ++c.hits;
    c.position.x += (cluster.centroid.x - c.position.x) / c.hits;
    c.position.y += (cluster.centroid.y - c.position.y) / c.hits;
    c.last_seen = stamp_sec;
    taken[best] = true;
  }

  // Promote mature candidates.
  std::vector<Point2D> newly_confirmed;
  for (auto it = candidates_.begin(); it != candidates_.end(); ) {
    if (it->hits >= params_.min_hits && !near_confirmed(it->position)) {
      confirmed_.push_back(it->position);
      newly_confirmed.push_back(it->position);
      it = candidates_.erase(it);
    } else {
      ++it;
    }
  }
  return newly_confirmed;
}

}  // namespace amr_patrol
