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

#include "autoware/planning_evaluator/metrics/metrics_utils.hpp"
#include "obstacle_encounter.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace planning_diagnostics::obstacle
{
namespace
{
double ego_contact_fraction(
  const EgoTrajectoryPoint & outside, const EgoTrajectoryPoint & inside, const Polygon2d & obstacle,
  const Encounter & encounter)
{
  // Reuse the local footprint and apply one rotation per trial pose. Building
  // the full vehicle polygon at every bisection step dominates dense sampling.
  const auto local = encounter.vehicle.createFootprint(encounter.params.collision_thr_m);
  Polygon2d polygon;
  polygon.outer().resize(local.size());
  return contact_fraction([&](double ratio) {
    const auto pose =
      autoware_utils::calc_interpolated_pose(outside.pose, inside.pose, ratio, false);
    const auto & q = pose.orientation;
    const auto r = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    for (size_t i = 0; i < local.size(); ++i) {
      polygon.outer()[i].x() = pose.position.x + r(0, 0) * local[i].x() + r(0, 1) * local[i].y();
      polygon.outer()[i].y() = pose.position.y + r(1, 0) * local[i].x() + r(1, 1) * local[i].y();
    }
    return metrics::utils::polygon_intersects(polygon, obstacle);
  });
}

// For fixed t, distance is monotone in braking magnitude, including after stopping.
// Invert s = vt - bt²/2 before stopping and s = v²/(2b) afterwards.
double braking_at_distance(double v, double t, double s)
{
  if (s <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  if (s < 0.5 * v * t) {
    return v * v / (2.0 * s);
  }
  return std::max(0.0, 2.0 * (v * t - s) / (t * t));
}

// The shared timeline already includes the prediction knots and contact sample.
std::vector<double> braking_sample_times(const std::vector<ObstacleTrajectoryPoint> & obstacle)
{
  constexpr double target_step_s = 0.02;
  constexpr double max_subdivisions = 64.0;  // Bound work on long, slow ego segments.
  std::vector<double> times;
  for (size_t i = 1; i < obstacle.size(); ++i) {
    const double start = obstacle[i - 1].time_from_start_s;
    const double end = obstacle[i].time_from_start_s;
    const auto n =
      static_cast<size_t>(std::min(max_subdivisions, std::ceil((end - start) / target_step_s)));
    for (size_t k = 1; k < n; ++k) {
      times.push_back(start + (end - start) * k / n);
    }
    times.push_back(end);
  }
  return times;
}

// A moving obstacle can leave the first contact position and still occupy the
// road between two distant waypoints. Keep adjacent braking footprints within
// one vehicle width, without changing the timing of the planned encounter.
std::vector<EgoTrajectoryPoint> refine_braking_path(
  const std::vector<EgoTrajectoryPoint> & path, const VehicleInfo & vehicle, double margin)
{
  std::vector<EgoTrajectoryPoint> refined;
  for (size_t i = 1; i < path.size() && std::isfinite(path[i].time_from_start_s); ++i) {
    const auto & a = path[i - 1];
    const auto & b = path[i];
    const double dt = b.time_from_start_s - a.time_from_start_s;
    const double travel = dt * std::max(std::abs(a.velocity_mps), std::abs(b.velocity_mps));
    if (travel > vehicle.vehicle_width_m) {
      if (refined.empty()) {
        refined.insert(refined.end(), path.begin(), path.begin() + i);
      }
      const auto count =
        static_cast<size_t>(std::min(256.0, std::ceil(travel / vehicle.vehicle_width_m)));
      for (size_t k = 1; k < count; ++k) {
        auto p = interpolate_ego(a, b, a.time_from_start_s + dt * k / count);
        p.setPolygon(vehicle, margin);
        refined.push_back(std::move(p));
      }
    }
    if (!refined.empty()) {
      refined.push_back(b);
    }
  }
  return refined;
}

struct BrakingConstraints
{
  const EgoPath & ego;
  const Encounter & encounter;
  double v = std::abs(ego.front().velocity_mps);
  double required = 0.0;
  std::vector<std::pair<double, double>> forbidden{};

  double boundary(size_t outside, size_t inside, const Polygon2d & polygon) const
  {
    const double fraction = ego_contact_fraction(ego[outside], ego[inside], polygon, encounter);
    return ego[outside].distance_from_start_m +
           fraction * (ego[inside].distance_from_start_m - ego[outside].distance_from_start_m);
  }

  double reachable_distance(double t) const
  {
    const double moving_time = required > 0.0 ? std::min(t, v / required) : t;
    return moving_time * (v - 0.5 * required * moving_time);
  }

  double entry_distance(size_t first, const Polygon2d & polygon) const
  {
    return first == 0 ? 0.0 : boundary(first - 1, first, polygon);
  }

  // Each occupied stretch forbids a range of braking magnitudes.
  void add_interval(double t, size_t first, size_t last, const Polygon2d & polygon)
  {
    const double reachable = reachable_distance(t);
    if (first > 0 && ego[first - 1].distance_from_start_m >= reachable) {
      return;
    }
    const double entry = entry_distance(first, polygon);
    if (entry >= reachable) {
      return;
    }
    // Do not infer an escape past an occupied trajectory endpoint.
    double exit = v * t;
    if (ego[last].distance_from_start_m < reachable && has_station(last + 1)) {
      exit = boundary(last + 1, last, polygon);
    }
    const double hi = braking_at_distance(v, t, entry);
    if (exit >= reachable) {
      required = std::max(required, hi);
    } else {
      forbidden.emplace_back(braking_at_distance(v, t, exit), hi);
    }
  }

  bool has_station(size_t index) const
  {
    return index < ego.size() && std::isfinite(ego[index].time_from_start_s);
  }

  bool overlaps(size_t index, const ObstacleTrajectoryPoint & point) const
  {
    const double radius = encounter.radii.sum();
    return autoware_utils::calc_squared_distance2d(ego[index].pose, point.pose) <=
             radius * radius &&
           metrics::utils::polygon_intersects(*ego[index].polygon, *point.polygon);
  }

  // The instant a particular stretch clears can be the binding constraint.
  void add_clearance(
    const ObstacleTrajectoryPoint & point, const ObstacleTrajectoryPoint & later, size_t first,
    size_t last)
  {
    if (metrics::utils::polygon_intersects(*ego[first].polygon, *later.polygon)) {
      return;
    }
    // Refine clearance at the first occupied station. A later station can
    // still touch after this one clears, shifting the inferred entry forward.
    const double ratio = contact_fraction([&](double f) {
      const auto pose = autoware_utils::calc_interpolated_pose(later.pose, point.pose, f, false);
      return metrics::utils::polygon_intersects(
        *ego[first].polygon, autoware_utils::to_polygon2d(pose, encounter.shape));
    });
    const double t =
      later.time_from_start_s - ratio * (later.time_from_start_s - point.time_from_start_s);
    const auto pose = autoware_utils::calc_interpolated_pose(later.pose, point.pose, ratio, false);
    const auto polygon = autoware_utils::to_polygon2d(pose, encounter.shape);
    for (size_t k = first; k <= last; ++k) {
      if (!metrics::utils::polygon_intersects(*ego[k].polygon, polygon)) {
        continue;
      }
      const size_t begin = k;
      while (k < last && metrics::utils::polygon_intersects(*ego[k + 1].polygon, polygon)) {
        ++k;
      }
      add_interval(t, begin, k, polygon);
      if (!std::isfinite(required)) {
        return;
      }
    }
  }

  size_t last_occupied(size_t first, const ObstacleTrajectoryPoint & point) const
  {
    size_t last = first;
    while (has_station(last + 1) && overlaps(last + 1, point)) {
      ++last;
    }
    return last;
  }

  bool beyond_reach(size_t j, double limit) const
  {
    // Retain the station just past the limit to bracket the contact boundary.
    return j > 0 && ego[j - 1].distance_from_start_m > limit;
  }

  void add_sample(
    const ObstacleTrajectoryPoint & point, const std::optional<ObstacleTrajectoryPoint> & later)
  {
    // One footprint can cover both legs of a U-turn. Keep the two intervals separate.
    const double limit = v * (later ? later->time_from_start_s : point.time_from_start_s);
    for (size_t j = 0; has_station(j); ++j) {
      if (beyond_reach(j, limit)) {
        break;
      }
      if (!overlaps(j, point)) {
        continue;
      }
      const size_t first = j;
      j = last_occupied(first, point);
      add_interval(point.time_from_start_s, first, j, *point.polygon);
      if (!std::isfinite(required)) {
        return;
      }
      if (later) {
        add_clearance(point, *later, first, j);
      }
    }
  }

  // A stronger brake can cause a new conflict elsewhere. Merge only
  // intervals connected to the braking demand already established.
  double minimum_braking()
  {
    std::sort(forbidden.begin(), forbidden.end());
    for (const auto & interval : forbidden) {
      if (interval.first > required) {
        break;
      }
      required = std::max(required, interval.second);
    }
    return required;
  }
};
}  // namespace

double Encounter::calculate_drac(const EgoPath & path) const
{
  const auto refined = refine_braking_path(path, vehicle, params.collision_thr_m);
  BrakingConstraints constraints{refined.empty() ? path : refined, *this};
  // Start at the horizon so a binding endpoint can prune earlier samples.
  const auto times = braking_sample_times(samples);
  std::optional<ObstacleTrajectoryPoint> later;
  for (auto it = times.rbegin(); it != times.rend(); ++it) {
    ObstacleTrajectoryPoint point(predict(*it), *it);
    point.setPolygon(shape);
    constraints.add_sample(point, later);
    if (!std::isfinite(constraints.required)) {
      return constraints.required;
    }
    later = std::move(point);
  }
  return constraints.minimum_braking();
}
}  // namespace planning_diagnostics::obstacle
