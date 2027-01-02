// Copyright 2026 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef OBSTACLE_ENCOUNTER_HPP_
#define OBSTACLE_ENCOUNTER_HPP_

#include "autoware/planning_evaluator/obstacle_metrics_calculator.hpp"

#include <optional>
#include <vector>

namespace planning_diagnostics::obstacle
{

using EgoPath = std::vector<EgoTrajectoryPoint>;
using Samples = std::vector<ObstacleTrajectoryPoint>;
using Parameters = ObstacleMetricsCalculator::Parameters;
using Box = bg::model::box<Point2d>;

struct Prediction
{
  explicit Prediction(const PredictedObject & target);
  Pose operator()(double t) const;
  bool can_reach(
    const Box & ego_bounds, double contact_radius, const EgoPath & ego, double max_distance) const;
  void sample(const EgoPath & ego, Samples & samples, const Polygon2d & measured) const;

  const Pose & initial;
  const autoware_perception_msgs::msg::PredictedPath * path = nullptr;
  double dt = 0.0;
  double speed;
  double yaw;
};

struct Contact
{
  size_t ego_end;
  size_t object_end;
  double separated_time;
  double overlapping_time;
  double ttc;
};

struct FootprintRadii
{
  double ego;
  double object;

  double sum() const { return ego + object; }
};

// Shared geometry and prediction for one object. The sample buffer is reused
// between objects and may gain a contact point before evaluating braking.
struct Encounter
{
  const VehicleInfo & vehicle;
  const Shape & shape;
  const Parameters & params;
  const Prediction & predict;
  FootprintRadii radii;
  double inner_radius;
  Samples & samples;

  std::optional<Contact> first_contact(const EgoPath & ego) const;
  EgoPath extra_stations(const EgoPath & path, const std::optional<Contact> & contact) const;
  void find_overlaps(const EgoPath & ego, ObstacleTrajectoryPoint & point) const;
  bool ignore_rear_contact(
    const EgoPath & path, const EgoPath & ego, const Contact & contact) const;
  bool has_motion() const;
  double calculate_pet(const EgoPath & ego) const;
  double calculate_drac(const EgoPath & path) const;
};

// Refine a bracketed transition between a separated and an overlapping footprint.
// Interpolation preserves the orientation of each pose, including in reverse.
template <typename Intersects>
double contact_fraction(Intersects intersects)
{
  double lo = 0.0;
  double hi = 1.0;
  constexpr int refinement_steps = 16;
  for (int i = 0; i < refinement_steps; ++i) {
    const double mid = (lo + hi) * 0.5;
    if (intersects(mid)) {
      hi = mid;
    } else {
      lo = mid;
    }
  }
  return hi;
}
struct Projection
{
  double min;
  double max;
};

Projection project(const Polygon2d & polygon, const Point2d & axis);
EgoTrajectoryPoint interpolate_ego(
  const EgoTrajectoryPoint & a, const EgoTrajectoryPoint & b, double t);
bool is_rear_impact(
  const EgoTrajectoryPoint & ego, const ObstacleTrajectoryPoint & previous,
  const ObstacleTrajectoryPoint & current);
}  // namespace planning_diagnostics::obstacle

#endif  // OBSTACLE_ENCOUNTER_HPP_
