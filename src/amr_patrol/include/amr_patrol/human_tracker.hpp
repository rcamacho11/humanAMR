// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0
//
// Temporal filter that turns per-scan clusters into confirmed detections.
// A single scan is never trusted: a candidate must be re-observed in roughly
// the same place several times before it is reported, which suppresses
// one-off artefacts from localisation jitter, dynamic shadows and sensor noise.

#pragma once

#include <vector>

#include "amr_patrol/map_change_detector.hpp"

namespace amr_patrol
{

class HumanTracker
{
public:
  struct Params
  {
    double association_radius{0.50};  // cluster -> candidate gating distance
    int min_hits{5};                  // observations needed to confirm
    double candidate_timeout{2.0};    // seconds without an observation
    double duplicate_radius{1.50};    // a new confirmation this close to an old one is the same person
  };

  struct Candidate
  {
    Point2D position;   // running mean of associated centroids
    int hits{0};
    double last_seen{0.0};
  };

  HumanTracker() = default;
  explicit HumanTracker(const Params & params);

  /// Feed the clusters from one scan taken at time @p stamp_sec.
  /// @return humans confirmed by this update (usually empty).
  std::vector<Point2D> update(const std::vector<Cluster> & clusters, double stamp_sec);

  const std::vector<Candidate> & candidates() const {return candidates_;}
  const std::vector<Point2D> & confirmed() const {return confirmed_;}

private:
  bool near_confirmed(const Point2D & p) const;

  Params params_;
  std::vector<Candidate> candidates_;
  std::vector<Point2D> confirmed_;
};

}  // namespace amr_patrol
