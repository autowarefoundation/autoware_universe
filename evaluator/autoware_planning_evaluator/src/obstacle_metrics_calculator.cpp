// Copyright 2025 Tier IV, Inc.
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

#include "autoware/planning_evaluator/obstacle_metrics_calculator.hpp"

#include "autoware/planning_evaluator/metrics/metrics_utils.hpp"
#include "obstacle_encounter.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <vector>

namespace planning_diagnostics
{
namespace obstacle
{
namespace
{
// Keep each change of object motion, even inside an ego segment.
void add_prediction_knots(
  std::vector<ObstacleTrajectoryPoint> & samples,
  const autoware_perception_msgs::msg::PredictedPath & path, double dt)
{
  const double end = samples.back().time_from_start_s;
  const size_t count = samples.size();
  size_t next = 1;
  constexpr double time_epsilon_s = 1e-9;
  for (size_t k = 1; k < path.path.size() && k * dt < end - time_epsilon_s; ++k) {
    const double t = k * dt;
    while (samples[next].time_from_start_s < t - time_epsilon_s) {
      ++next;
    }
    if (samples[next].time_from_start_s > t + time_epsilon_s) {
      samples.emplace_back(path.path[k], t);
    }
  }
  if (samples.size() > count) {
    std::inplace_merge(
      samples.begin(), samples.begin() + count, samples.end(),
      [](const auto & a, const auto & b) { return a.time_from_start_s < b.time_from_start_s; });
  }
}

}  // namespace

Prediction::Prediction(const PredictedObject & target)
: initial(target.kinematics.initial_pose_with_covariance.pose)
{
  const auto & twist = target.kinematics.initial_twist_with_covariance.twist.linear;
  speed = std::hypot(twist.x, twist.y);
  yaw = tf2::getYaw(initial.orientation) + std::atan2(twist.y, twist.x);
  const auto & paths = target.kinematics.predicted_paths;
  const auto best = std::max_element(
    paths.begin(), paths.end(),
    [](const auto & a, const auto & b) { return a.confidence < b.confidence; });
  if (best != paths.end() && best->path.size() >= 2) {
    dt = best->time_step.sec + 1e-9 * best->time_step.nanosec;
    if (dt > 0.0) {
      path = &*best;
    }
  }
}

Pose Prediction::operator()(double t) const
{
  if (!path) {
    auto pose = initial;
    pose.position.x += t * speed * std::cos(yaw);
    pose.position.y += t * speed * std::sin(yaw);
    return pose;
  }
  const double index = t / dt;
  const size_t k = std::min(static_cast<size_t>(index), path->path.size() - 2);
  return autoware_utils::calc_interpolated_pose(
    path->path[k], path->path[k + 1], std::min(1.0, index - k), false);
}

bool Prediction::can_reach(
  const Box & ego_bounds, double contact_radius, const EgoPath & ego, double max_distance) const
{
  if (path) {
    const Point2d center{initial.position.x, initial.position.y};
    Box bounds(center, center);
    for (const auto & pose : path->path) {
      bg::expand(bounds, Point2d{pose.position.x, pose.position.y});
    }
    return bg::distance(ego_bounds, bounds) <= contact_radius;
  }
  const double reach = speed > 0.0 ? speed * ego.back().time_from_start_s : 0.0;
  return calc_distance2d(ego.front().pose, initial) <= reach + max_distance + contact_radius;
}

void Prediction::sample(const EgoPath & ego, Samples & samples, const Polygon2d & measured) const
{
  samples.clear();
  samples.emplace_back(path ? path->path.front() : initial, 0.0);
  // The first predicted pose need not coincide with the measurement.
  if (samples.front().pose == initial) {
    samples.front().polygon = measured;
  }
  for (size_t i = 1; i < ego.size(); ++i) {
    const double t = ego[i].time_from_start_s;
    if (!std::isfinite(t)) {
      break;
    }
    if (path && t > dt * (path->path.size() - 1)) {
      const double end = dt * (path->path.size() - 1);
      if (end - samples.back().time_from_start_s > 1e-9) {
        samples.emplace_back(path->path.back(), end);
      }
      break;
    }
    samples.emplace_back((*this)(t), t);
  }

  if (path && samples.size() > 1) {
    add_prediction_knots(samples, *path, dt);
  }
}
}  // namespace obstacle

void ObstacleMetricsCalculator::setVehicleInfo(const VehicleInfo & vehicle_info)
{
  vehicle_info_ = vehicle_info;
}

void ObstacleMetricsCalculator::setPredictedObjects(const PredictedObjects & objects)
{
  predicted_objects_ = objects;
}

void ObstacleMetricsCalculator::setEgoPose(const nav_msgs::msg::Odometry & ego_odometry)
{
  ego_odometry_ = ego_odometry;
}

void ObstacleMetricsCalculator::setTrajectory(const Trajectory & traj)
{
  trajectory_ = traj;
}

void ObstacleMetricsCalculator::clearData()
{
  predicted_objects_.reset();
  ego_odometry_.reset();
  trajectory_.reset();

  for (auto & entry : obstacle_metrics_) {
    entry.second.clear();
  }
}

std::vector<std::pair<std::string, Accumulator<double>>> ObstacleMetricsCalculator::getMetric(
  const Metric metric) const
{
  const auto it = obstacle_metrics_.find(metric);
  if (it != obstacle_metrics_.end()) {
    return it->second;
  }
  return {};
}

void ObstacleMetricsCalculator::setMetricNeed(const Metric metric, bool need)
{
  // Only allow setting for obstacle metrics
  for (const auto obstacle_metric : obstacle_metric_types) {
    if (obstacle_metric == metric) {
      metrics_need_[metric] = need;
      return;
    }
  }
}

bool ObstacleMetricsCalculator::isDataReady() const
{
  return trajectory_.has_value() && !trajectory_->points.empty() &&
         predicted_objects_.has_value() && ego_odometry_.has_value() && vehicle_info_.has_value();
}

void ObstacleMetricsCalculator::PreprocessEgoTrajectory()
{
  ego_trajectory_points_.clear();
  ego_max_reachable_distance_ = 0.0;
  double vel_curr = ego_odometry_->twist.twist.linear.x;

  // Find closest point to ego pose and trim past trajectory
  size_t p0_index = 0;
  double last_dist_to_ego =
    calc_distance2d(ego_odometry_->pose.pose, trajectory_->points.front().pose);

  for (size_t i = 1; i < trajectory_->points.size(); ++i) {
    const double dist_to_ego =
      calc_distance2d(ego_odometry_->pose.pose, trajectory_->points.at(i).pose);
    if (dist_to_ego > last_dist_to_ego) {
      break;
    }
    last_dist_to_ego = dist_to_ego;
    p0_index = i;
  }

  // Insert first point at ego pose
  ego_trajectory_points_.emplace_back(ego_odometry_->pose.pose, vel_curr, 0.0, 0.0);

  // Process trajectory points
  double time_from_start_s = 0.0;
  double distance_from_start_m = 0.0;

  for (size_t i = p0_index + 1; i < trajectory_->points.size(); ++i) {
    const auto & p_curr = trajectory_->points.at(i);
    const auto & trajectory_point_prev = ego_trajectory_points_.back();

    // Skip if segment distance is too small
    const double segment_dist = calc_distance2d(trajectory_point_prev.pose, p_curr.pose);
    if (segment_dist < parameters.min_spatial_interval_m) {
      continue;
    }

    if (parameters.use_ego_traj_vel) {
      vel_curr = p_curr.longitudinal_velocity_mps;
      const double vel_lower_bound = std::sqrt(
        std::max(
          0.0, trajectory_point_prev.velocity_mps * trajectory_point_prev.velocity_mps +
                 2.0 * parameters.limit_min_accel * segment_dist));
      vel_curr = std::copysign(
        std::max(std::abs(vel_curr), vel_lower_bound),
        vel_curr == 0.0 ? trajectory_point_prev.velocity_mps : vel_curr);
    }
    // Keep geometry beyond the first stop for obstacle_distance only.
    const double average_speed = 0.5 * std::abs(vel_curr + trajectory_point_prev.velocity_mps);
    const bool stopped =
      std::abs(trajectory_point_prev.velocity_mps) <= parameters.stop_velocity_mps;
    const double segment_time = !stopped && average_speed > 0.0
                                  ? segment_dist / average_speed
                                  : std::numeric_limits<double>::infinity();
    if (segment_time < parameters.min_time_interval_s) {
      continue;
    }
    time_from_start_s += segment_time;
    distance_from_start_m += segment_dist;
    ego_trajectory_points_.emplace_back(
      p_curr.pose, vel_curr, time_from_start_s, distance_from_start_m);

    // update max reachable distance if the ego trajectory point is before the first stop point.
    if (std::isfinite(time_from_start_s)) {
      const double dist_from_ego = calc_distance2d(ego_odometry_->pose.pose, p_curr.pose);
      ego_max_reachable_distance_ = std::max(ego_max_reachable_distance_, dist_from_ego);
    }
  }

  // set polygon for all ego trajectory points
  for (auto & ego_trajectory_point : ego_trajectory_points_) {
    ego_trajectory_point.setPolygon(*vehicle_info_, parameters.collision_thr_m);
  }
}

void ObstacleMetricsCalculator::record(Metric metric, const std::string & id, double value)
{
  Accumulator<double> result;
  result.add(value);
  obstacle_metrics_[metric].emplace_back(id, result);
}

namespace
{
struct Frame
{
  const std::vector<EgoTrajectoryPoint> & ego;
  const VehicleInfo & vehicle;
  const ObstacleMetricsCalculator::Parameters & parameters;
  double max_distance;
  obstacle::Box bounds;
  double radius = 0;
  double inner_radius = 0;

  obstacle::FootprintRadii footprint_radii(const Shape & shape, double measured_radius) const
  {
    // A tilted bounding box can expand as it levels out during prediction.
    const auto & dimensions = shape.dimensions;
    const double object_radius = shape.type == Shape::BOUNDING_BOX
                                   ? 0.5 * std::hypot(dimensions.x, dimensions.y)
                                   : measured_radius;
    return {radius, object_radius};
  }

  bool reachable(const obstacle::Prediction & prediction, double contact_radius) const
  {
    return std::abs(ego.front().velocity_mps) > parameters.stop_velocity_mps &&
           prediction.can_reach(bounds, contact_radius, ego, max_distance);
  }

  void prepare()
  {
    inner_radius = metrics::utils::calculate_point_to_polygon_boundary_distances(
                     ego.front().pose, *ego.front().polygon)
                     .first;
    for (const auto & p : vehicle.createFootprint(parameters.collision_thr_m)) {
      radius = std::max(radius, std::hypot(p.x(), p.y()));
    }
    bg::assign_inverse(bounds);
    for (const auto & p : ego) {
      if (!std::isfinite(p.time_from_start_s)) {
        break;
      }
      bg::expand(bounds, Point2d{p.pose.position.x, p.pose.position.y});
    }
  }

  double distance(const Pose & pose) const
  {
    double nearest = std::numeric_limits<double>::max();
    for (const auto & point : ego) {
      nearest = std::min(nearest, calc_distance2d(point.pose, pose));
    }
    return nearest;
  }
};
}  // namespace

void ObstacleMetricsCalculator::ProcessObstaclesTrajectory()
{
  if (ego_trajectory_points_.empty()) {
    return;
  }
  Frame frame{ego_trajectory_points_, *vehicle_info_, parameters, ego_max_reachable_distance_, {}};
  frame.prepare();
  size_t count = 0;
  for (const auto & object : predicted_objects_->objects) {
    const obstacle::Prediction prediction(object);
    const auto uuid = metrics::utils::uuid_to_string(object.object_id);
    if (metrics_need_[Metric::obstacle_distance]) {
      record(Metric::obstacle_distance, uuid, frame.distance(prediction.initial));
    }
    const auto polygon = autoware_utils::to_polygon2d(prediction.initial, object.shape);
    const auto [inner, outer] =
      metrics::utils::calculate_point_to_polygon_boundary_distances(prediction.initial, polygon);
    const auto radii = frame.footprint_radii(object.shape, outer);
    const auto & current = frame.ego.front();
    if (
      calc_distance2d(current.pose, prediction.initial) <= radii.sum() &&
      metrics::utils::polygon_intersects(*current.polygon, polygon)) {
      ++count;
      continue;
    }
    if (!frame.reachable(prediction, radii.sum())) {
      continue;
    }
    prediction.sample(frame.ego, obstacle_trajectory_points_, polygon);
    if (obstacle_trajectory_points_.size() < 2) {
      continue;
    }
    evaluateEncounter(
      uuid, {frame.vehicle, object.shape, parameters, prediction, radii, frame.inner_radius + inner,
             obstacle_trajectory_points_});
  }
  if (metrics_need_[Metric::obstacle_overlap_count]) {
    record(Metric::obstacle_overlap_count, "worst", count);
  }
}

void ObstacleMetricsCalculator::evaluateEncounter(
  const std::string & uuid, const obstacle::Encounter & encounter)
{
  const auto contact = encounter.first_contact(ego_trajectory_points_);
  const auto extended = encounter.extra_stations(ego_trajectory_points_, contact);
  const auto & ego = extended.empty() ? ego_trajectory_points_ : extended;
  if (!contact) {
    if (metrics_need_[Metric::obstacle_pet]) {
      const double pet = encounter.calculate_pet(ego);
      if (std::isfinite(pet)) {
        record(Metric::obstacle_pet, uuid, pet);
      }
    }
    return;
  }
  if (encounter.ignore_rear_contact(ego_trajectory_points_, ego, *contact)) {
    return;
  }
  if (metrics_need_[Metric::obstacle_ttc]) {
    record(Metric::obstacle_ttc, uuid, contact->ttc);
  }
  if (metrics_need_[Metric::obstacle_drac]) {
    const double drac = encounter.calculate_drac(ego);
    // Keep +inf when no finite braking magnitude avoids the encounter.
    if (drac > 0.0) {
      record(Metric::obstacle_drac, uuid, drac);
    }
  }
}

void ObstacleMetricsCalculator::CollectWorstMetrics()
{
  for (const auto & [metric, is_needed] : metrics_need_) {
    if (!is_needed || metric == Metric::obstacle_overlap_count) {
      continue;
    }

    const auto & metric_values = obstacle_metrics_[metric];
    if (metric_values.empty()) {
      continue;
    }

    const bool find_min = metric != Metric::obstacle_drac;
    double worst_value =
      find_min ? std::numeric_limits<double>::max() : std::numeric_limits<double>::lowest();

    for (const auto & value : metric_values) {
      const auto & accumulator = value.second;
      if (accumulator.count() == 0) {
        continue;
      }

      if (find_min) {
        worst_value = std::min(worst_value, accumulator.min());
      } else {  // Metric::obstacle_drac
        worst_value = std::max(worst_value, accumulator.max());
      }
    }

    if (parameters.worst_only) {
      obstacle_metrics_[metric].clear();
    }
    record(metric, "worst", worst_value);
  }
}

void ObstacleMetricsCalculator::calculateMetrics()
{
  // Step 0. Check if data ready and pre-process trajectory
  if (!isDataReady()) {
    return;
  }
  PreprocessEgoTrajectory();
  ProcessObstaclesTrajectory();

  CollectWorstMetrics();
}
}  // namespace planning_diagnostics
