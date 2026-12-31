// Copyright 2021 Tier IV, Inc.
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

#include "autoware/motion_utils/trajectory/trajectory.hpp"

#include <boost/geometry.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

namespace planning_diagnostics
{
namespace metrics
{
namespace utils
{
using autoware_utils::Point2d;
using autoware_utils::Polygon2d;
using autoware_utils::Segment2d;
namespace bg = boost::geometry;

size_t get_index_after_distance(
  const Trajectory & traj, const size_t curr_id, const double distance)
{
  // Get Current Trajectory Point
  const TrajectoryPoint & curr_p = traj.points.at(curr_id);

  size_t target_id = curr_id;
  for (size_t traj_id = curr_id + 1; traj_id < traj.points.size(); ++traj_id) {
    double current_distance = autoware_utils::calc_distance2d(traj.points.at(traj_id), curr_p);
    if (current_distance >= distance) {
      target_id = traj_id;
      break;
    }
  }

  return target_id;
}

Trajectory get_lookahead_trajectory(
  const Trajectory & traj, const Pose & ego_pose, const double max_dist_m, const double max_time_s)
{
  if (traj.points.empty()) {
    return traj;
  }

  const auto ego_index =
    autoware::motion_utils::findNearestSegmentIndex(traj.points, ego_pose.position);
  Trajectory lookahead_traj;
  lookahead_traj.header = traj.header;
  double dist = 0.0;
  double time = 0.0;
  auto curr_point_it = std::next(traj.points.begin(), ego_index);
  auto prev_point_it = curr_point_it;
  while (curr_point_it != traj.points.end() && dist <= max_dist_m && time <= max_time_s) {
    lookahead_traj.points.push_back(*curr_point_it);
    const auto d =
      autoware_utils::calc_distance2d(prev_point_it->pose.position, curr_point_it->pose.position);
    dist += d;
    if (prev_point_it->longitudinal_velocity_mps != 0.0) {
      time += d / std::abs(prev_point_it->longitudinal_velocity_mps);
    }
    prev_point_it = curr_point_it;
    ++curr_point_it;
  }
  return lookahead_traj;
}

double calc_lookahead_trajectory_distance(const Trajectory & traj, const Pose & ego_pose)
{
  if (traj.points.empty()) {
    return 0.0;
  }

  const auto ego_index =
    autoware::motion_utils::findNearestSegmentIndex(traj.points, ego_pose.position);
  double dist = 0.0;
  auto curr_point_it = std::next(traj.points.begin(), ego_index);
  auto prev_point_it = curr_point_it;
  while (curr_point_it != traj.points.end()) {
    const auto d =
      autoware_utils::calc_distance2d(prev_point_it->pose.position, curr_point_it->pose.position);
    dist += d;
    prev_point_it = curr_point_it;
    ++curr_point_it;
  }

  return dist;
}

namespace
{
bool closed_ring(const autoware_utils::LinearRing2d & ring)
{
  return ring.front().x() == ring.back().x() && ring.front().y() == ring.back().y();
}

double turn_cross_product(const Point2d & prev, const Point2d & a, const Point2d & b)
{
  return (a.x() - prev.x()) * (b.y() - a.y()) - (a.y() - prev.y()) * (b.x() - a.x());
}
}  // namespace

// Small rings are cheaper to scan. For larger closed rings, require strictly
// clockwise turns and a single sweep of edge directions. This excludes stars.
bool is_large_convex_ring(const Polygon2d & polygon)
{
  const auto & ring = polygon.outer();
  constexpr size_t direct_scan_vertices = 16;
  if (ring.size() <= direct_scan_vertices + 1) {
    return false;
  }
  if (!closed_ring(ring)) {
    return false;
  }
  size_t wraps = 0;
  const auto * prev = &ring[ring.size() - 2];
  for (size_t i = 0; i + 1 < ring.size(); ++i) {
    const auto & a = ring[i];
    const auto & b = ring[i + 1];
    const double cross = turn_cross_product(*prev, a, b);
    if (!(cross < 0.0)) {
      return false;
    }
    // Each full turn crosses from an upward to a non-upward edge once.
    if (prev->y() < a.y() && b.y() <= a.y()) {
      ++wraps;
    }
    prev = &a;
  }
  return wraps == 1;
}

namespace
{
using autoware_utils::LinearRing2d;

std::pair<double, double> projection_bounds(const LinearRing2d & ring, double nx, double ny)
{
  double lo = std::numeric_limits<double>::infinity();
  double hi = -lo;
  for (const auto & p : ring) {
    const double d = p.x() * nx + p.y() * ny;
    lo = std::min(lo, d);
    hi = std::max(hi, d);
  }
  return {lo, hi};
}

bool projections_overlap(const LinearRing2d & a, const LinearRing2d & b, double nx, double ny)
{
  const auto first = projection_bounds(a, nx, ny);
  const auto second = projection_bounds(b, nx, ny);
  return first.first <= second.second && second.first <= first.second;
}

// Separating Axis Theorem: test perpendicular axes of both polygon edges.
bool test_axes(const LinearRing2d & poly_outer, const LinearRing2d & other_outer)
{
  const size_t n = poly_outer.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & p1 = poly_outer[i];
    const auto & p2 = poly_outer[(i + 1) % n];

    const double edge_x = p2.x() - p1.x();
    const double edge_y = p2.y() - p1.y();
    // Even a short edge can supply the only separating axis.
    if (edge_x == 0.0 && edge_y == 0.0) {
      continue;
    }

    if (!projections_overlap(poly_outer, other_outer, -edge_y, edge_x)) {
      return false;  // Found separating axis
    }
  }
  return true;
}

bool inside_supporting_lines(const LinearRing2d & outer1, const LinearRing2d & outer2)
{
  // For a clockwise convex obstacle each edge is already a supporting line.
  // Check only the other footprint against its outward normal. Projecting the
  // entire obstacle onto each of its own short edges would be quadratic.
  for (size_t i = 1; i < outer2.size(); ++i) {
    const auto & a = outer2[i - 1];
    const auto & b = outer2[i];
    const double nx = a.y() - b.y();
    const double ny = b.x() - a.x();
    if (std::all_of(outer1.begin(), outer1.end(), [&](const auto & p) {
          return nx * (p.x() - a.x()) + ny * (p.y() - a.y()) > 0.0;
        })) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool polygon_intersects(const Polygon2d & poly1, const Polygon2d & poly2)
{
  const auto & outer1 = poly1.outer();
  const auto & outer2 = poly2.outer();

  if (!test_axes(outer1, outer2)) {
    return false;
  }
  return is_large_convex_ring(poly2) ? inside_supporting_lines(outer1, outer2)
                                     : test_axes(outer2, outer1);
}

std::pair<double, double> calculate_point_to_polygon_boundary_distances(
  const Pose & pose, const Polygon2d & polygon)
{
  const Point2d point(pose.position.x, pose.position.y);
  const auto & outer = polygon.outer();

  // Calculate max distance: distance to farthest vertex
  double max_dist = 0.0;
  for (const auto & vertex : outer) {
    const double dist = bg::distance(point, vertex);
    max_dist = std::max(max_dist, dist);
  }

  // Calculate min distance: distance to nearest edge segment
  double min_dist = std::numeric_limits<double>::max();
  const size_t num_vertices = outer.size();
  for (size_t i = 0; i < num_vertices; ++i) {
    const auto & p1 = outer[i];
    const auto & p2 = outer[(i + 1) % num_vertices];

    // Use boost::geometry segment to calculate distance from point to line segment
    Segment2d segment(p1, p2);
    const double dist = bg::distance(point, segment);
    min_dist = std::min(min_dist, dist);
  }

  return {min_dist, max_dist};
}

}  // namespace utils
}  // namespace metrics
}  // namespace planning_diagnostics
