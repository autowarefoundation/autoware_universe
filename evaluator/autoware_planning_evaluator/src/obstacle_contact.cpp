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
// Integrate the same segment acceleration used to build the ego timeline.
EgoTrajectoryPoint interpolate_ego(
  const EgoTrajectoryPoint & a, const EgoTrajectoryPoint & b, double t)
{
  const double u = (t - a.time_from_start_s) / (b.time_from_start_s - a.time_from_start_s);
  const double velocity = a.velocity_mps + u * (b.velocity_mps - a.velocity_mps);
  const double ratio = u * (a.velocity_mps + velocity) / (a.velocity_mps + b.velocity_mps);
  const auto pose = autoware_utils::calc_interpolated_pose(a.pose, b.pose, ratio, false);
  const double s =
    a.distance_from_start_m + ratio * (b.distance_from_start_m - a.distance_from_start_m);
  return EgoTrajectoryPoint(pose, velocity, t, s);
}

bool is_rear_impact(
  const EgoTrajectoryPoint & ego, const ObstacleTrajectoryPoint & previous,
  const ObstacleTrajectoryPoint & current)
{
  const double yaw = tf2::getYaw(ego.pose.orientation);
  const double direction = ego.velocity_mps < 0.0 ? -1.0 : 1.0;
  const double ux = direction * std::cos(yaw);
  const double uy = direction * std::sin(yaw);
  const double dx = current.pose.position.x - previous.pose.position.x;
  const double dy = current.pose.position.y - previous.pose.position.y;
  if (dx * ux + dy * uy <= std::abs(dx * uy - dy * ux)) {
    return false;  // Transverse or opposing motion.
  }
  const auto behind = [&](double x, double y) {
    return project(*previous.polygon, {x, y}).max <= project(*ego.polygon, {x, y}).min;
  };
  if (behind(ux, uy)) {
    return true;
  }
  // On a bend the two cars have different headings. Just before rear contact,
  // only the following car's longitudinal axis may still separate the boxes.
  const double other_yaw = tf2::getYaw(previous.pose.orientation);
  const double ox = std::cos(other_yaw);
  const double oy = std::sin(other_yaw);
  return ox * ux + oy * uy > std::abs(ox * uy - oy * ux) && behind(ox, oy);
}

namespace
{
struct Step
{
  const EgoTrajectoryPoint & u;
  const EgoTrajectoryPoint & v;
  const ObstacleTrajectoryPoint & a;
  const ObstacleTrajectoryPoint & b;
};

// Roll and pitch also move the projected corners. Use the shortest rotation
// between the two poses, matching the spherical interpolation of the path.
double rotation_travel(const Pose & p, const Pose & q, double radius)
{
  const auto & a = p.orientation;
  const auto & b = q.orientation;
  const Eigen::Quaterniond from(a.w, a.x, a.y, a.z);
  const Eigen::Quaterniond to(b.w, b.x, b.y, b.z);
  return radius * from.angularDistance(to);
}

template <typename T>
Projection swept_projection(const T & from, const T & to, double nx, double ny)
{
  const auto bounds = project(*from.polygon, {nx, ny});
  const double delta = nx * (to.pose.position.x - from.pose.position.x) +
                       ny * (to.pose.position.y - from.pose.position.y);
  return {bounds.min + std::min(0.0, delta), bounds.max + std::max(0.0, delta)};
}

// Each center stays on its segment, even under acceleration. Project both
// swept intervals on the ego axes before constructing intermediate footprints.

bool separated_during_segment(const Step & step, FootprintRadii radii)
{
  const auto & u = step.u;
  const auto & v = step.v;
  const auto & a = step.a;
  const auto & b = step.b;
  const double turn =
    rotation_travel(u.pose, v.pose, radii.ego) + rotation_travel(a.pose, b.pose, radii.object);
  const auto separate = [&](double nx, double ny) {
    const auto host = swept_projection(u, v, nx, ny);
    const auto target = swept_projection(a, b, nx, ny);
    constexpr double tolerance_m = 1e-6;
    return host.min - target.max > turn + tolerance_m || target.min - host.max > turn + tolerance_m;
  };
  const double yaw = tf2::getYaw(u.pose.orientation);
  const double x = std::cos(yaw);
  const double y = std::sin(yaw);
  return separate(-y, x) || separate(x, y);
}

size_t contact_subdivisions(const Step & step, FootprintRadii radii, double max_step)
{
  const auto & [u, v, first, last] = step;
  const auto & start = first.pose;
  const auto & end = last.pose;
  const auto a = interpolate_ego(u, v, first.time_from_start_s);
  const auto b = interpolate_ego(u, v, last.time_from_start_s);
  const double dx = (b.pose.position.x - a.pose.position.x) - (end.position.x - start.position.x);
  const double dy = (b.pose.position.y - a.pose.position.y) - (end.position.y - start.position.y);
  const double dt = b.time_from_start_s - a.time_from_start_s;
  const double travel = std::hypot(dx, dy) + 0.5 * std::abs(b.velocity_mps - a.velocity_mps) * dt +
                        rotation_travel(a.pose, b.pose, radii.ego) +
                        rotation_travel(start, end, radii.object);
  // Even a small change in relative speed can close and reopen a narrow gap.
  // Retain the 10 ms time check and bound work on very long intervals.
  constexpr double time_step_s = 0.01;
  constexpr double max_subdivisions = 256.0;
  const double n = std::max(dt / time_step_s, travel / max_step);
  return static_cast<size_t>(std::clamp(std::ceil(n), 1.0, max_subdivisions));
}

bool outside_bounds(const Step & step, double radius)
{
  const auto & u = step.u;
  const auto & v = step.v;
  const auto & a = step.a;
  const auto & b = step.b;
  // Both centers stay inside their segment bounds, even under acceleration.
  const auto separated = [radius](double x0, double x1, double y0, double y1) {
    return std::min(x0, x1) > std::max(y0, y1) + radius ||
           std::min(y0, y1) > std::max(x0, x1) + radius;
  };
  return separated(u.pose.position.x, v.pose.position.x, a.pose.position.x, b.pose.position.x) ||
         separated(u.pose.position.y, v.pose.position.y, a.pose.position.y, b.pose.position.y);
}

bool contact_at(const Step & step, const Encounter & encounter, double t)
{
  auto host = interpolate_ego(step.u, step.v, t);
  const auto pose = encounter.predict(t);
  if (calc_distance2d(host.pose, pose) > encounter.radii.sum()) {
    return false;
  }
  host.setPolygon(encounter.vehicle, encounter.params.collision_thr_m);
  return metrics::utils::polygon_intersects(
    *host.polygon, autoware_utils::to_polygon2d(pose, encounter.shape));
}

std::optional<Contact> search_step(
  const Step & step, const Encounter & encounter, size_t j, size_t i)
{
  const double start = step.a.time_from_start_s;
  const double end = step.b.time_from_start_s;
  const auto n =
    contact_subdivisions(step, encounter.radii, encounter.params.max_relative_displacement_m);
  const auto intersects = [&](double t) { return contact_at(step, encounter, t); };
  double previous = start;
  for (size_t k = 1; k <= n; ++k) {
    const double t = k == n ? end : start + (end - start) * k / n;
    if (intersects(t)) {
      const double fraction =
        contact_fraction([&](double f) { return intersects(previous + f * (t - previous)); });
      return Contact{j, i, previous, t, previous + fraction * (t - previous)};
    }
    previous = t;
  }

  return std::nullopt;
}
}  // namespace

std::optional<Contact> Encounter::first_contact(const EgoPath & ego) const
{
  size_t j = 1;
  for (size_t i = 1; i < samples.size(); ++i) {
    auto & a = samples[i - 1];
    const auto & b = samples[i];
    while (ego[j].time_from_start_s < b.time_from_start_s) {
      ++j;
    }
    const Step step{ego[j - 1], ego[j], a, b};
    if (outside_bounds(step, radii.sum())) {
      continue;
    }
    a.setPolygon(shape);
    if (separated_during_segment(step, radii)) {
      continue;
    }
    if (auto contact = search_step(step, *this, j, i)) {
      return contact;
    }
  }
  return std::nullopt;
}

EgoPath Encounter::extra_stations(
  const EgoPath & path, const std::optional<Contact> & contact) const
{
  // The first overlap and the end of the prediction can both constrain
  // braking, even when they lie between the same two ego waypoints.
  std::vector<EgoTrajectoryPoint> extended;
  const auto add_station = [&](double t) {
    const auto at = std::lower_bound(path.begin(), path.end(), t, [](const auto & p, double time) {
      return p.time_from_start_s < time;
    });
    if (at == path.end() || at->time_from_start_s <= t) {
      return;
    }
    auto station = interpolate_ego(*std::prev(at), *at, t);
    if (!contact && calc_distance2d(station.pose, samples.back().pose) > radii.sum()) {
      return;
    }
    if (extended.empty()) {
      extended = path;
    }
    station.setPolygon(vehicle, params.collision_thr_m);
    extended.insert(extended.begin() + (at - path.begin()), std::move(station));
  };
  // Insert in reverse order to keep the original indices valid.
  const double horizon = samples.back().time_from_start_s;
  add_station(horizon);
  if (contact && contact->overlapping_time < horizon) {
    add_station(contact->overlapping_time);
  }

  return extended;
}

void Encounter::find_overlaps(const EgoPath & ego, ObstacleTrajectoryPoint & point) const
{
  for (size_t j = 0; j < ego.size(); ++j) {
    const auto & ego_trajectory_point = ego[j];

    if (!std::isfinite(ego_trajectory_point.time_from_start_s)) {
      break;
    }

    const double dist_sq =
      autoware_utils::calc_squared_distance2d(ego_trajectory_point.pose, point.pose);
    if (dist_sq > radii.sum() * radii.sum()) {
      continue;
    }
    bool is_overlapping = dist_sq <= inner_radius * inner_radius;
    if (!is_overlapping) {
      point.setPolygon(shape);
      is_overlapping = metrics::utils::polygon_intersects(
        ego_trajectory_point.polygon.value(), point.polygon.value());
    }

    if (is_overlapping) {
      point.is_overlapping_with_ego_trajectory = true;
      point.first_overlapping_ego_trajectory_index =
        std::min(point.first_overlapping_ego_trajectory_index, j);
      point.last_overlapping_ego_trajectory_index =
        std::max(point.last_overlapping_ego_trajectory_index, j);
    }
  }
}
}  // namespace planning_diagnostics::obstacle
