// Copyright 2026 TIER IV, Inc.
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

#include "path_planner.hpp"

#include <autoware/motion_utils/resample/resample.hpp>
#include <autoware/motion_utils/trajectory/conversion.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware/trajectory/interpolator/linear.hpp>
#include <autoware/trajectory/path_point_with_lane_id.hpp>
#include <autoware/trajectory/utils/closest.hpp>
#include <autoware/trajectory/utils/crop.hpp>
#include <autoware/trajectory/utils/find_intervals.hpp>
#include <autoware/trajectory/utils/pretty_build.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <tf2/utils.hpp>

#include <lanelet2_core/geometry/Lanelet.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace autoware::in_lane_mrm_planner
{

// ===========================================================================
// PathPlanner class implementation
// ===========================================================================

PathPlanner::PathPlanner(
  const rclcpp::Logger & logger, rclcpp::Clock::SharedPtr clock,
  std::shared_ptr<autoware_utils_debug::TimeKeeper> time_keeper, const Params & params,
  const VehicleInfo & vehicle_info)
: logger_(logger),
  clock_(std::move(clock)),
  time_keeper_(std::move(time_keeper)),
  params_(params),
  vehicle_info_(vehicle_info)
{
}

void PathPlanner::set_planner_data(
  const LaneletMapBin::ConstSharedPtr & lanelet_map_bin_ptr,
  const LaneletRoute::ConstSharedPtr & route_ptr)
{
  autoware_utils_debug::ScopedTimeTrack st(__func__, *time_keeper_);
  if (lanelet_map_bin_ptr && !route_context_.lanelet_map_ptr) {
    route_context_.lanelet_map_ptr = std::make_shared<lanelet::LaneletMap>();
    lanelet::utils::conversion::fromBinMsg(
      *lanelet_map_bin_ptr, route_context_.lanelet_map_ptr, &route_context_.traffic_rules_ptr,
      &route_context_.routing_graph_ptr);
  }

  if (route_ptr && route_context_.lanelet_map_ptr) {
    set_route(route_ptr);
  }
}

void PathPlanner::set_route(const LaneletRoute::ConstSharedPtr & route_ptr)
{
  autoware_utils_debug::ScopedTimeTrack st(__func__, *time_keeper_);
  route_context_.route_frame_id = route_ptr->header.frame_id;
  route_context_.goal_pose = route_ptr->goal_pose;

  route_context_.route_lanelets.clear();
  route_context_.preferred_lanelets.clear();
  route_context_.start_lanelets.clear();
  route_context_.goal_lanelets.clear();

  size_t primitives_num = 0;
  for (const auto & route_section : route_ptr->segments) {
    primitives_num += route_section.primitives.size();
  }
  route_context_.route_lanelets.reserve(primitives_num);

  for (const auto & route_section : route_ptr->segments) {
    for (const auto & primitive : route_section.primitives) {
      const auto id = primitive.id;
      const auto & lanelet = route_context_.lanelet_map_ptr->laneletLayer.get(id);
      route_context_.route_lanelets.push_back(lanelet);
      if (id == route_section.preferred_primitive.id) {
        route_context_.preferred_lanelets.push_back(lanelet);
      }
    }
  }

  const auto set_lanelets_from_segment =
    [&](
      const autoware_planning_msgs::msg::LaneletSegment & segment,
      lanelet::ConstLanelets & lanelets) {
      lanelets.reserve(segment.primitives.size());
      for (const auto & primitive : segment.primitives) {
        const auto & lanelet = route_context_.lanelet_map_ptr->laneletLayer.get(primitive.id);
        lanelets.push_back(lanelet);
      }
    };
  set_lanelets_from_segment(route_ptr->segments.front(), route_context_.start_lanelets);
  set_lanelets_from_segment(route_ptr->segments.back(), route_context_.goal_lanelets);
}

void PathPlanner::set_route_context(const RouteContext & route_context)
{
  route_context_ = route_context;
}

RouteContext & PathPlanner::route_context()
{
  return route_context_;
}

const RouteContext & PathPlanner::route_context() const
{
  return route_context_;
}

void PathPlanner::update_params(const Params & params)
{
  params_ = params;
}

Trajectory PathPlanner::convert_path_to_trajectory(
  const PathWithLaneId & path, double resample_interval)
{
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> traj_points;
  traj_points.reserve(path.points.size());
  for (const auto & path_point : path.points) {
    autoware_planning_msgs::msg::TrajectoryPoint traj_point;
    traj_point.pose = path_point.point.pose;
    traj_point.longitudinal_velocity_mps = path_point.point.longitudinal_velocity_mps;
    traj_point.lateral_velocity_mps = path_point.point.lateral_velocity_mps;
    traj_point.heading_rate_rps = path_point.point.heading_rate_rps;
    traj_points.push_back(traj_point);
  }

  const auto traj_msg = autoware::motion_utils::convertToTrajectory(traj_points, path.header);
  return autoware::motion_utils::resampleTrajectory(
    traj_msg, resample_interval, false, true, true, true);
}

// ===========================================================================
// Utility functions
// ===========================================================================
namespace utils
{
namespace
{
template <typename T>
bool exists(const std::vector<T> & vec, const T & item)
{
  return std::find(vec.begin(), vec.end(), item) != vec.end();
}

template <typename const_iterator>
std::vector<geometry_msgs::msg::Point> to_geometry_msgs_points(
  const const_iterator begin, const const_iterator end)
{
  std::vector<geometry_msgs::msg::Point> geometry_msgs_points{};
  geometry_msgs_points.reserve(std::distance(begin, end));
  std::transform(begin, end, std::back_inserter(geometry_msgs_points), [](const auto & point) {
    return lanelet::utils::conversion::toGeomMsgPt(point);
  });
  return geometry_msgs_points;
}

lanelet::BasicPoints3d to_lanelet_points(
  const std::vector<geometry_msgs::msg::Point> & geometry_msgs_points)
{
  lanelet::BasicPoints3d lanelet_points{};
  lanelet_points.reserve(geometry_msgs_points.size());
  std::transform(
    geometry_msgs_points.begin(), geometry_msgs_points.end(), std::back_inserter(lanelet_points),
    [](const auto & point) { return lanelet::utils::conversion::toLaneletPoint(point); });
  return lanelet_points;
}
}  // namespace

std::optional<lanelet::ConstLanelets> get_lanelets_within_route_up_to(
  const lanelet::ConstLanelet & lanelet, const RouteContext & planner_data, const double distance)
{
  if (!exists(planner_data.route_lanelets, lanelet)) {
    return std::nullopt;
  }

  lanelet::ConstLanelets lanelets{};
  auto current_lanelet = lanelet;
  auto length = 0.;

  while (length < distance) {
    const auto prev_lanelet = get_previous_lanelet_within_route(current_lanelet, planner_data);
    if (!prev_lanelet) {
      break;
    }

    lanelets.push_back(*prev_lanelet);
    current_lanelet = *prev_lanelet;
    length += lanelet::utils::getLaneletLength2d(*prev_lanelet);
  }

  std::reverse(lanelets.begin(), lanelets.end());
  return lanelets;
}

std::optional<lanelet::ConstLanelets> get_lanelets_within_route_after(
  const lanelet::ConstLanelet & lanelet, const RouteContext & planner_data, const double distance)
{
  if (!exists(planner_data.route_lanelets, lanelet)) {
    return std::nullopt;
  }

  lanelet::ConstLanelets lanelets{};
  auto current_lanelet = lanelet;
  auto length = 0.;

  while (length < distance) {
    const auto next_lanelet = get_next_lanelet_within_route(current_lanelet, planner_data);
    if (!next_lanelet) {
      break;
    }

    lanelets.push_back(*next_lanelet);
    current_lanelet = *next_lanelet;
    length += lanelet::utils::getLaneletLength2d(*next_lanelet);
  }

  return lanelets;
}

std::optional<lanelet::ConstLanelet> get_previous_lanelet_within_route(
  const lanelet::ConstLanelet & lanelet, const RouteContext & planner_data)
{
  if (exists(planner_data.start_lanelets, lanelet)) {
    return std::nullopt;
  }

  const auto prev_lanelets = planner_data.routing_graph_ptr->previous(lanelet);
  if (prev_lanelets.empty()) {
    return std::nullopt;
  }

  const auto prev_lanelet_itr = std::find_if(
    prev_lanelets.cbegin(), prev_lanelets.cend(),
    [&](const lanelet::ConstLanelet & l) { return exists(planner_data.route_lanelets, l); });
  if (prev_lanelet_itr == prev_lanelets.cend()) {
    return std::nullopt;
  }
  return *prev_lanelet_itr;
}

std::optional<lanelet::ConstLanelet> get_next_lanelet_within_route(
  const lanelet::ConstLanelet & lanelet, const RouteContext & planner_data)
{
  if (planner_data.preferred_lanelets.empty()) {
    return std::nullopt;
  }

  if (exists(planner_data.goal_lanelets, lanelet)) {
    return std::nullopt;
  }

  const auto next_lanelets = planner_data.routing_graph_ptr->following(lanelet);
  if (
    next_lanelets.empty() ||
    next_lanelets.front().id() == planner_data.preferred_lanelets.front().id()) {
    return std::nullopt;
  }

  // Fallback: any route lanelet
  const auto next_lanelet_itr = std::find_if(
    next_lanelets.cbegin(), next_lanelets.cend(),
    [&](const lanelet::ConstLanelet & l) { return exists(planner_data.route_lanelets, l); });
  if (next_lanelet_itr == next_lanelets.cend()) {
    return std::nullopt;
  }
  return *next_lanelet_itr;
}

std::vector<WaypointGroup> get_waypoint_groups(
  const lanelet::LaneletSequence & lanelet_sequence, const lanelet::LaneletMap & lanelet_map,
  const double group_separation_threshold, const double interval_margin_ratio)
{
  std::vector<WaypointGroup> waypoint_groups{};

  const auto get_interval_bound =
    [&](const lanelet::ConstPoint3d & point, const double lateral_distance_factor) {
      const auto arc_coordinates = lanelet::geometry::toArcCoordinates(
        lanelet_sequence.centerline2d(), lanelet::utils::to2D(point));
      return arc_coordinates.length + lateral_distance_factor * std::abs(arc_coordinates.distance);
    };

  for (const auto & lanelet : lanelet_sequence) {
    if (!lanelet.hasAttribute("waypoints")) {
      continue;
    }

    const auto waypoints_id = lanelet.attribute("waypoints").asId().value();
    const auto & waypoints = lanelet_map.lineStringLayer.get(waypoints_id);

    if (
      waypoint_groups.empty() || lanelet::geometry::distance2d(
                                   waypoint_groups.back().waypoints.back().point,
                                   waypoints.front()) > group_separation_threshold) {
      waypoint_groups.emplace_back().interval.start =
        get_interval_bound(waypoints.front(), -interval_margin_ratio);
    }
    waypoint_groups.back().interval.end =
      get_interval_bound(waypoints.back(), interval_margin_ratio);

    std::transform(
      waypoints.begin(), waypoints.end(), std::back_inserter(waypoint_groups.back().waypoints),
      [&](const lanelet::ConstPoint3d & waypoint) {
        return WaypointGroup::Waypoint{waypoint, lanelet.id()};
      });
  }

  return waypoint_groups;
}

std::optional<double> get_first_intersection_arc_length(
  const lanelet::LaneletSequence & lanelet_sequence, const double s_start, const double s_end,
  const double vehicle_length)
{
  if (lanelet_sequence.empty()) {
    return std::nullopt;
  }

  std::optional<double> s_intersection;

  const auto s_start_on_bounds = get_arc_length_on_bounds(lanelet_sequence, s_start);
  const auto s_end_on_bounds = get_arc_length_on_bounds(lanelet_sequence, s_end);

  const auto crop_and_convert = [](const auto & line, double s0, double s1) {
    return lanelet::utils::to2D(to_lanelet_points(
      crop_line_string(to_geometry_msgs_points(line.begin(), line.end()), s0, s1)));
  };

  const auto cropped_centerline = crop_and_convert(lanelet_sequence.centerline2d(), s_start, s_end);
  const auto cropped_left_bound =
    crop_and_convert(lanelet_sequence.leftBound2d(), s_start_on_bounds.left, s_end_on_bounds.left);
  const auto cropped_right_bound = crop_and_convert(
    lanelet_sequence.rightBound2d(), s_start_on_bounds.right, s_end_on_bounds.right);

  if (cropped_centerline.empty() || cropped_left_bound.empty() || cropped_right_bound.empty()) {
    return std::nullopt;
  }

  const lanelet::BasicLineString2d start_edge{
    cropped_left_bound.front(), cropped_right_bound.front()};

  // Helper: offset an optional arc length by a base value
  auto offset_optional = [](std::optional<double> s, double base) -> std::optional<double> {
    if (s) *s += base;
    return s;
  };

  // Self intersection of bounds
  {
    const auto s_left_bound = offset_optional(
      get_first_self_intersection_arc_length(cropped_left_bound), s_start_on_bounds.left);
    const auto s_right_bound = offset_optional(
      get_first_self_intersection_arc_length(cropped_right_bound), s_start_on_bounds.right);

    const auto [s_left, s_right] =
      get_arc_length_on_centerline(lanelet_sequence, s_left_bound, s_right_bound);

    if (s_left && s_right) {
      s_intersection = std::min(s_left, s_right);
    } else {
      s_intersection = s_left ? s_left : s_right;
    }
  }

  // intersection between left and right bounds
  {
    lanelet::BasicPoints2d intersections;
    boost::geometry::intersection(cropped_left_bound, cropped_right_bound, intersections);
    for (const auto & intersection : intersections) {
      const auto s_on_centerline = get_arc_length_on_centerline(
        lanelet_sequence,
        s_start_on_bounds.left +
          lanelet::geometry::toArcCoordinates(cropped_left_bound, intersection).length,
        s_start_on_bounds.right +
          lanelet::geometry::toArcCoordinates(cropped_right_bound, intersection).length);
      const auto s_mutual = [&]() -> std::optional<double> {
        if (s_on_centerline.left && s_on_centerline.right) {
          return std::max(s_on_centerline.left, s_on_centerline.right);
        }
        return s_on_centerline.left ? s_on_centerline.left : s_on_centerline.right;
      }();
      if (s_intersection && s_mutual) {
        s_intersection = std::min(s_intersection, s_mutual);
      } else if (s_mutual) {
        s_intersection = s_mutual;
      }
    }
  }

  // intersection between start edge of drivable area and left / right bound
  {
    const auto get_start_edge_intersection_arc_length =
      [&](const lanelet::BasicLineString2d & bound) {
        std::optional<double> s_start_edge = std::nullopt;
        if (bound.size() <= 2) {
          return s_start_edge;
        }
        lanelet::BasicPoints2d start_edge_intersections;
        boost::geometry::intersection(start_edge, bound, start_edge_intersections);
        for (const auto & intersection : start_edge_intersections) {
          if (boost::geometry::equals(intersection, bound.front())) {
            continue;
          }
          const auto s = lanelet::geometry::toArcCoordinates(bound, intersection).length;
          s_start_edge = s_start_edge ? std::min(*s_start_edge, s) : s;
        }
        return s_start_edge;
      };
    const auto s_left_bound = [&]() {
      auto s = get_start_edge_intersection_arc_length(cropped_left_bound);
      if (s) {
        *s += s_start_on_bounds.left;
      }
      return s;
    }();
    const auto s_right_bound = [&]() {
      auto s = get_start_edge_intersection_arc_length(cropped_right_bound);
      if (s) {
        *s += s_start_on_bounds.right;
      }
      return s;
    }();

    const auto s_on_centerline =
      get_arc_length_on_centerline(lanelet_sequence, s_left_bound, s_right_bound);

    const auto s_start_edge = [&]() {
      if (s_on_centerline.left && s_on_centerline.right) {
        return std::min(s_on_centerline.left, s_on_centerline.right);
      }
      return s_on_centerline.left ? s_on_centerline.left : s_on_centerline.right;
    }();
    if (s_intersection && s_start_edge) {
      s_intersection = std::min(s_intersection, s_start_edge);
    } else if (s_start_edge) {
      s_intersection = s_start_edge;
    }
  }

  // intersection between start edge of drivable area and center line
  {
    std::optional<double> s_start_edge;
    lanelet::BasicPoints2d start_edge_intersections;
    boost::geometry::intersection(start_edge, cropped_centerline, start_edge_intersections);
    for (const auto & intersection : start_edge_intersections) {
      auto s = lanelet::geometry::toArcCoordinates(cropped_centerline, intersection).length;
      // Ignore intersections near the beginning of the centerline.
      // It is impossible to make a turn shorter than the vehicle_length, so use it as a threshold.
      if (s < vehicle_length) continue;
      s += s_start;
      s_start_edge = s_start_edge ? std::min(*s_start_edge, s) : s;
    }
    if (s_intersection && s_start_edge) {
      s_intersection = std::min(s_intersection, s_start_edge);
    } else if (s_start_edge) {
      s_intersection = s_start_edge;
    }
  }

  return s_intersection;
}

std::optional<double> get_first_self_intersection_arc_length(
  const lanelet::BasicLineString2d & line_string)
{
  if (line_string.size() < 3) {
    return std::nullopt;
  }

  std::optional<size_t> first_self_intersection_index;
  std::optional<double> intersection_arc_length_on_latter_segment;
  double s = 0.;

  for (size_t i = 0; i < line_string.size() - 1; ++i) {
    if (
      first_self_intersection_index && i == first_self_intersection_index &&
      intersection_arc_length_on_latter_segment) {
      return s + *intersection_arc_length_on_latter_segment;
    }

    const auto current_segment = lanelet::BasicSegment2d{line_string.at(i), line_string.at(i + 1)};
    s += lanelet::geometry::length(current_segment);

    lanelet::BasicPoints2d self_intersections{};
    for (size_t j = i + 1; j < line_string.size() - 1; ++j) {
      const auto segment = lanelet::BasicSegment2d{line_string.at(j), line_string.at(j + 1)};
      if (
        segment.first == current_segment.second || segment.second == current_segment.first ||
        segment.first == current_segment.first) {
        continue;
      }
      boost::geometry::intersection(current_segment, segment, self_intersections);
      if (self_intersections.empty()) {
        continue;
      }
      first_self_intersection_index = j;
      intersection_arc_length_on_latter_segment =
        (self_intersections.front() - segment.first).norm();
      break;
    }
  }

  return std::nullopt;
}

double get_arc_length_on_path(
  const lanelet::LaneletSequence & lanelet_sequence, const std::vector<PathPointWithLaneId> & path,
  const double s_centerline)
{
  std::optional<lanelet::Id> target_lanelet_id;
  std::optional<lanelet::BasicPoint2d> point_on_centerline;

  if (lanelet_sequence.empty() || path.empty()) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Input lanelet sequence or path is empty, returning 0.");
    return 0.;
  }

  if (s_centerline < 0.) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Input arc length is negative, returning 0.");
    return 0.;
  }

  for (auto [it, s] = std::make_tuple(lanelet_sequence.begin(), 0.); it != lanelet_sequence.end();
       ++it) {
    const double centerline_length = lanelet::geometry::length(it->centerline2d());
    if (s + centerline_length < s_centerline) {
      s += centerline_length;
      continue;
    }

    target_lanelet_id = it->id();
    point_on_centerline =
      lanelet::geometry::interpolatedPointAtDistance(it->centerline2d(), s_centerline - s);
    break;
  }

  if (!target_lanelet_id || !point_on_centerline) {
    // lanelet_sequence is too short, thus we return input arc length as is.
    return s_centerline;
  }

  auto s_path = 0.;
  lanelet::BasicLineString2d target_path_segment;

  for (auto it = path.begin(); it != path.end(); ++it) {
    if (
      std::find(it->lane_ids.begin(), it->lane_ids.end(), *target_lanelet_id) ==
      it->lane_ids.end()) {
      if (target_path_segment.empty() && it != std::prev(path.end())) {
        s_path += autoware_utils::calc_distance2d(*it, *std::next(it));
        continue;
      }
      break;
    }
    target_path_segment.push_back(
      lanelet::utils::conversion::toLaneletPoint(it->point.pose.position).basicPoint2d());
  }

  // guard: toArcCoordinates requires at least 2 points in the line string,
  // otherwise closestSegment() dereferences a null pointer.
  if (target_path_segment.size() < 2) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "target_path_segment has insufficient points (%zu), "
      "falling back to closest point search on path",
      target_path_segment.size());
    // fallback: find the closest point on the entire path to point_on_centerline
    double min_dist_sq = std::numeric_limits<double>::max();
    double s_closest = 0.;
    double s_acc = 0.;
    for (size_t i = 0; i < path.size(); ++i) {
      const auto & pos = path[i].point.pose.position;
      const double dx = pos.x - point_on_centerline->x();
      const double dy = pos.y - point_on_centerline->y();
      const double dist_sq = dx * dx + dy * dy;
      if (dist_sq < min_dist_sq) {
        min_dist_sq = dist_sq;
        s_closest = s_acc;
      }
      if (i + 1 < path.size()) {
        s_acc += autoware_utils::calc_distance2d(path[i], path[i + 1]);
      }
    }
    return s_closest;
  }

  s_path += lanelet::geometry::toArcCoordinates(target_path_segment, *point_on_centerline).length;

  return s_path;
}

PathRange<std::vector<geometry_msgs::msg::Point>> get_path_bounds(
  const lanelet::LaneletSequence & lanelet_sequence, const double s_start, const double s_end)
{
  if (lanelet_sequence.empty()) {
    return {};
  }

  const auto [s_left_start, s_right_start] = get_arc_length_on_bounds(lanelet_sequence, s_start);
  const auto [s_left_end, s_right_end] = get_arc_length_on_bounds(lanelet_sequence, s_end);

  return {
    crop_line_string(
      to_geometry_msgs_points(
        lanelet_sequence.leftBound().begin(), lanelet_sequence.leftBound().end()),
      s_left_start, s_left_end),
    crop_line_string(
      to_geometry_msgs_points(
        lanelet_sequence.rightBound().begin(), lanelet_sequence.rightBound().end()),
      s_right_start, s_right_end)};
}

std::vector<geometry_msgs::msg::Point> crop_line_string(
  const std::vector<geometry_msgs::msg::Point> & line_string, const double s_start,
  const double s_end)
{
  if (s_start < 0.) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Start of crop range is negative, returning input as is");
    return line_string;
  }

  if (s_start > s_end) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Start of crop range is larger than end, returning input as is");
    return line_string;
  }

  auto trajectory =
    autoware::experimental::trajectory::Trajectory<geometry_msgs::msg::Point>::Builder()
      .set_xy_interpolator<autoware::experimental::trajectory::interpolator::Linear>()
      .build(line_string);
  if (!trajectory) {
    return {};
  }

  trajectory->crop(s_start, s_end - s_start);
  if (trajectory->length() < 1e-6) {
    return {};
  }
  return trajectory->restore();
}

PathRange<double> get_arc_length_on_bounds(
  const lanelet::LaneletSequence & lanelet_sequence, const double s_centerline)
{
  if (s_centerline < 0.) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Input arc length is negative, returning 0.");
    return {0., 0.};
  }

  auto s = 0.;
  auto s_left = 0.;
  auto s_right = 0.;

  for (auto it = lanelet_sequence.begin(); it != lanelet_sequence.end(); ++it) {
    const double centerline_length = lanelet::geometry::length(it->centerline2d());
    const double left_bound_length = lanelet::geometry::length(it->leftBound2d());
    const double right_bound_length = lanelet::geometry::length(it->rightBound2d());

    if (s + centerline_length < s_centerline) {
      s += centerline_length;
      s_left += left_bound_length;
      s_right += right_bound_length;
      continue;
    }

    const auto point_on_centerline =
      lanelet::geometry::interpolatedPointAtDistance(it->centerline2d(), s_centerline - s);
    s_left += lanelet::geometry::toArcCoordinates(it->leftBound2d(), point_on_centerline).length;
    s_right += lanelet::geometry::toArcCoordinates(it->rightBound2d(), point_on_centerline).length;

    return {s_left, s_right};
  }

  // If the loop ends without returning, it means that the lanelet_sequence is too short.
  // In this case, we return the original arc length on the centerline.
  return {s_centerline, s_centerline};
}

PathRange<std::optional<double>> get_arc_length_on_centerline(
  const lanelet::LaneletSequence & lanelet_sequence, const std::optional<double> & s_left_bound,
  const std::optional<double> & s_right_bound)
{
  std::optional<double> s_left_centerline;
  std::optional<double> s_right_centerline;

  if (s_left_bound && *s_left_bound < 0.) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Input left arc length is negative, returning 0.");
    s_left_centerline = 0.;
  }
  if (s_right_bound && *s_right_bound < 0.) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("utils").get_child(__func__),
      "Input right arc length is negative, returning 0.");
    s_right_centerline = 0.;
  }

  auto s = 0.;
  auto s_left = 0.;
  auto s_right = 0.;

  for (auto it = lanelet_sequence.begin(); it != lanelet_sequence.end(); ++it) {
    const auto is_left_done = !s_left_bound || s_left_centerline;
    const auto is_right_done = !s_right_bound || s_right_centerline;
    if (is_left_done && is_right_done) {
      break;
    }

    const double centerline_length = lanelet::utils::getLaneletLength2d(*it);
    const double left_bound_length = lanelet::geometry::length(it->leftBound2d());
    const double right_bound_length = lanelet::geometry::length(it->rightBound2d());

    if (!is_left_done && s_left + left_bound_length > s_left_bound) {
      s_left_centerline = s + lanelet::geometry::toArcCoordinates(
                                it->centerline2d(), lanelet::geometry::interpolatedPointAtDistance(
                                                      it->leftBound2d(), *s_left_bound - s_left))
                                .length;
    }
    if (!is_right_done && s_right + right_bound_length > s_right_bound) {
      s_right_centerline =
        s + lanelet::geometry::toArcCoordinates(
              it->centerline2d(), lanelet::geometry::interpolatedPointAtDistance(
                                    it->rightBound2d(), *s_right_bound - s_right))
              .length;
    }

    s += centerline_length;
    s_left += left_bound_length;
    s_right += right_bound_length;
  }

  return {
    s_left_centerline ? s_left_centerline : s_left_bound,
    s_right_centerline ? s_right_centerline : s_right_bound};
}

PathPointTrajectory refine_path_for_goal(
  const PathPointTrajectory & input, const geometry_msgs::msg::Pose & goal_pose,
  const lanelet::Id goal_lane_id, const double search_radius_range, const double pre_goal_offset)
{
  auto contain_goal_lane_id = [&](const PathPointWithLaneId & point) {
    const auto & ids = point.lane_ids;
    return std::find(ids.begin(), ids.end(), goal_lane_id) != ids.end();
  };

  auto outside_circle = [&](const PathPointWithLaneId & point) {
    return autoware_utils::calc_distance2d(point.point.pose, goal_pose) > search_radius_range;
  };

  auto closest_to_goal = autoware::experimental::trajectory::closest_with_constraint(
    input, goal_pose, contain_goal_lane_id);

  // If no point with the goal lane ID exists in the trajectory (e.g. goal is on an adjacent lane),
  // fall back to the geometrically closest point so the goal connection still applies.
  if (!closest_to_goal) {
    closest_to_goal = autoware::experimental::trajectory::closest(input, goal_pose);
  }

  auto cropped_path = autoware::experimental::trajectory::crop(input, 0, *closest_to_goal);

  auto intervals =
    autoware::experimental::trajectory::find_intervals(cropped_path, outside_circle, 10);

  std::vector<PathPointWithLaneId> goal_connected_trajectory_points;

  if (!intervals.empty()) {
    auto cropped = autoware::experimental::trajectory::crop(cropped_path, 0, intervals.back().end);
    goal_connected_trajectory_points = cropped.restore();
  } else if (cropped_path.length() > pre_goal_offset) {
    // If distance from start to goal is smaller than refine_goal_search_radius_range and start is
    // farther from goal than pre_goal, we just connect start, pre_goal, and goal.
    goal_connected_trajectory_points = {cropped_path.compute(0)};
  }

  auto goal = input.compute(autoware::experimental::trajectory::closest(input, goal_pose));
  goal.point.pose = goal_pose;
  goal.point.longitudinal_velocity_mps = 0.0;

  const auto pre_goal_pose =
    autoware_utils::calc_offset_pose(goal_pose, -pre_goal_offset, 0.0, 0.0);
  auto pre_goal = input.compute(autoware::experimental::trajectory::closest(input, pre_goal_pose));
  pre_goal.point.pose = pre_goal_pose;

  goal_connected_trajectory_points.push_back(pre_goal);
  goal_connected_trajectory_points.push_back(goal);

  if (
    const auto output =
      autoware::experimental::trajectory::pretty_build(goal_connected_trajectory_points)) {
    return *output;
  }
  return input;
}

lanelet::ConstLanelets extract_lanelets_from_trajectory(
  const PathPointTrajectory & trajectory, const RouteContext & planner_data)
{
  lanelet::ConstLanelets lanelets{};
  const auto lane_ids = trajectory.get_contained_lane_ids();
  const auto lane_ids_set = std::set(lane_ids.begin(), lane_ids.end());
  for (const auto & lane_id : lane_ids_set) {
    const auto lanelet = planner_data.lanelet_map_ptr->laneletLayer.get(lane_id);
    lanelets.push_back(lanelet);
  }
  return lanelets;
}

bool is_in_lanelets(const geometry_msgs::msg::Pose & pose, const lanelet::ConstLanelets & lanes)
{
  return std::any_of(lanes.begin(), lanes.end(), [&](const auto & lane) {
    return lanelet::utils::isInLanelet(pose, lane);
  });
}

bool is_trajectory_inside_lanelets(
  const PathPointTrajectory & refined_path, const lanelet::ConstLanelets & lanelets)
{
  const auto points = refined_path.restore();
  return std::none_of(points.begin(), points.end(), [&](const auto & point) {
    return !is_in_lanelets(point.point.pose, lanelets);
  });
}

std::optional<PathPointTrajectory> modify_path_for_smooth_goal_connection(
  const PathPointTrajectory & trajectory, const RouteContext & planner_data,
  const double search_radius_range, const double pre_goal_offset)
{
  if (planner_data.preferred_lanelets.empty()) {
    return std::nullopt;
  }
  // Build the set of lanelets valid for the refined path.
  // Include goal lanelets so that a path connecting to an adjacent goal lane passes validation.
  auto lanelets = extract_lanelets_from_trajectory(trajectory, planner_data);
  for (const auto & goal_ll : planner_data.goal_lanelets) {
    if (std::find(lanelets.begin(), lanelets.end(), goal_ll) == lanelets.end()) {
      lanelets.push_back(goal_ll);
    }
  }

  // Include lanelets that contain the goal pose (e.g., shoulder lanelets) so that
  // the trajectory connecting to an off-lane goal passes the inside-lanelets check.
  const auto goal_point_2d =
    lanelet::BasicPoint2d(planner_data.goal_pose.position.x, planner_data.goal_pose.position.y);
  const auto nearest_lanelets =
    lanelet::geometry::findNearest(planner_data.lanelet_map_ptr->laneletLayer, goal_point_2d, 5);
  for (const auto & [dist, ll] : nearest_lanelets) {
    if (
      lanelet::geometry::inside(ll, goal_point_2d) &&
      std::find(lanelets.begin(), lanelets.end(), ll) == lanelets.end()) {
      lanelets.push_back(ll);
    }
  }

  // This process is to fit the trajectory inside the lanelets. By reducing
  // refine_goal_search_radius_range, we can fit the trajectory inside lanelets even if the
  // trajectory has a high curvature.
  for (double s = search_radius_range; s > 0; s -= 0.1) {
    const auto refined_trajectory = refine_path_for_goal(
      trajectory, planner_data.goal_pose, planner_data.preferred_lanelets.back().id(), s,
      pre_goal_offset);
    if (is_trajectory_inside_lanelets(refined_trajectory, lanelets)) {
      return refined_trajectory;
    }
  }
  return std::nullopt;
}

}  // namespace utils

// ===========================================================================
// File-local helpers
// ===========================================================================

namespace
{
// Peak curvature multiplier of the symmetric quintic shift: kappa_max = quintic_kappa_coeff*|d|/L^2
constexpr double quintic_kappa_coeff = 5.773502691896258;  // 10*sqrt(3)/3
constexpr double yaw_diff_clamp_rad = M_PI / 4.0;
constexpr double lane_end_match_tolerance_sq = 4.0;  // [m^2] 2m tolerance squared
constexpr double yaw_step = 0.1;  // [m] finite-difference step for centerline yaw

struct QuinticShiftCoeffs
{
  double a0, a1, a2, a3, a4, a5;
};

// Closed-form coefficients of y(s) = a0 + a1 s + a2 s^2 + a3 s^3 + a4 s^4 + a5 s^5
// solved from 6 boundary conditions:
//   s=0: y=d, y'=q, y''=kappa0   ->   a0 = d, a1 = q, a2 = kappa0/2
//   s=L: y=0, y'=0, y''=0        ->   solve the 3x3 system for (a3, a4, a5),
//                                     yielding linear combinations of d, qL, kappa0 L^2.
QuinticShiftCoeffs compute_quintic_shift_coeffs(
  const double d, const double yaw_diff, const double kappa0, const double L)
{
  // Initial slope y'(0) for the quintic shift polynomial.
  const double q = std::tan(std::clamp(yaw_diff, -yaw_diff_clamp_rad, yaw_diff_clamp_rad));
  const double L2 = L * L;
  const double L3 = L2 * L;
  return {
    d,
    q,
    kappa0 / 2.0,
    -(20.0 * d + 12.0 * q * L + 3.0 * kappa0 * L2) / (2.0 * L3),
    (30.0 * d + 16.0 * q * L + 3.0 * kappa0 * L2) / (2.0 * L3 * L),
    -(12.0 * d + 6.0 * q * L + kappa0 * L2) / (2.0 * L3 * L2),
  };
}

double evaluate_quintic(const QuinticShiftCoeffs & c, const double s)
{
  const double s2 = s * s;
  const double s3 = s2 * s;
  return c.a0 + c.a1 * s + c.a2 * s2 + c.a3 * s3 + c.a4 * s3 * s + c.a5 * s3 * s2;
}

double evaluate_quintic_derivative(const QuinticShiftCoeffs & c, const double s)
{
  const double s2 = s * s;
  const double s3 = s2 * s;
  return c.a1 + 2.0 * c.a2 * s + 3.0 * c.a3 * s2 + 4.0 * c.a4 * s3 + 5.0 * c.a5 * s3 * s;
}

double compute_shift_length_from_lateral_accel(
  const double abs_d, const double velocity, const double lateral_accel_limit,
  const double min_length)
{
  return std::max(
    min_length, velocity * std::sqrt(quintic_kappa_coeff * abs_d / lateral_accel_limit));
}

double signed_curvature_3pt(
  const lanelet::BasicPoint2d & p0, const lanelet::BasicPoint2d & p1,
  const lanelet::BasicPoint2d & p2)
{
  const double v1x = p1.x() - p0.x();
  const double v1y = p1.y() - p0.y();
  const double v2x = p2.x() - p1.x();
  const double v2y = p2.y() - p1.y();
  const double cross = v1x * v2y - v1y * v2x;
  const double l1 = std::hypot(v1x, v1y);
  const double l2 = std::hypot(v2x, v2y);
  const double l3 = std::hypot(p2.x() - p0.x(), p2.y() - p0.y());
  const double denom = l1 * l2 * l3;
  if (denom < 1e-9) {
    return 0.0;
  }
  return 2.0 * cross / denom;
}

lanelet::ConstLanelet select_route_preferred_lanelet(
  const lanelet::ConstLanelets & candidates, const RouteContext & route_context)
{
  const auto it =
    std::find_if(candidates.begin(), candidates.end(), [&](const lanelet::ConstLanelet & ll) {
      return std::any_of(
        route_context.route_lanelets.begin(), route_context.route_lanelets.end(),
        [&](const auto & rl) { return rl.id() == ll.id(); });
    });
  return it != candidates.end() ? *it : candidates.front();
}

// ---------------------------------------------------------------------------
// Lane-change interpolation helpers
// ---------------------------------------------------------------------------

struct LaneChangeBoundaryInfo
{
  double lateral_offset;
  double abs_lateral_offset;
  double yaw_diff;
  double start_curvature;
  double s_projection;
  double next_centerline_length;
  geometry_msgs::msg::Point prev_end_geom;
};

std::optional<size_t> find_lane_change_boundary(
  const lanelet::ConstLanelets & lanelets, const double min_shift_length)
{
  for (size_t li = 0; li + 1 < lanelets.size(); ++li) {
    const auto & prev_centerline = lanelets[li].centerline();
    const auto & next_centerline = lanelets[li + 1].centerline();
    if (prev_centerline.size() < 2 || next_centerline.size() < 2) {
      continue;
    }
    const double gap = lanelet::geometry::distance2d(
      lanelet::utils::to2D(prev_centerline.back()), lanelet::utils::to2D(next_centerline.front()));
    if (gap >= min_shift_length) {
      return li;
    }
  }
  return std::nullopt;
}

LaneChangeBoundaryInfo compute_lane_change_boundary_info(
  const lanelet::ConstLanelet & lanelet_prev, const lanelet::ConstLanelet & lanelet_next)
{
  const auto & prev_centerline = lanelet_prev.centerline();
  const auto & prev_end_pt = prev_centerline.back();

  const auto arc_on_next = lanelet::geometry::toArcCoordinates(
    lanelet_next.centerline2d(), lanelet::utils::to2D(prev_end_pt));

  const auto & next_centerline = lanelet_next.centerline();
  const double prev_yaw = std::atan2(
    prev_end_pt.y() - (prev_centerline.end() - 2)->y(),
    prev_end_pt.x() - (prev_centerline.end() - 2)->x());
  const double next_yaw = std::atan2(
    (next_centerline.begin() + 1)->y() - next_centerline.front().y(),
    (next_centerline.begin() + 1)->x() - next_centerline.front().x());

  const double kappa0 = [&]() {
    if (prev_centerline.size() < 3) {
      return 0.0;
    }
    const auto & p0 = *(prev_centerline.end() - 3);
    const auto & p1 = *(prev_centerline.end() - 2);
    const auto & p2 = *(prev_centerline.end() - 1);
    return signed_curvature_3pt(
      lanelet::utils::to2D(p0).basicPoint(), lanelet::utils::to2D(p1).basicPoint(),
      lanelet::utils::to2D(p2).basicPoint());
  }();

  return {
    arc_on_next.distance,
    std::abs(arc_on_next.distance),
    autoware_utils::normalize_radian(prev_yaw - next_yaw),
    kappa0,
    std::max(0.0, arc_on_next.length),
    static_cast<double>(lanelet::geometry::length(lanelet_next.centerline2d())),
    lanelet::utils::conversion::toGeomMsgPt(prev_end_pt),
  };
}

std::optional<size_t> find_closest_path_index(
  const std::vector<PathPointWithLaneId> & path_points, const lanelet::Id lanelet_id,
  const geometry_msgs::msg::Point & target_point)
{
  std::optional<size_t> closest_idx;
  double min_dist_sq = std::numeric_limits<double>::max();
  for (size_t pi = 0; pi < path_points.size(); ++pi) {
    const auto & ids = path_points[pi].lane_ids;
    if (std::find(ids.begin(), ids.end(), lanelet_id) == ids.end()) {
      continue;
    }
    const auto & pp = path_points[pi].point.pose.position;
    const double dx = pp.x - target_point.x;
    const double dy = pp.y - target_point.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < min_dist_sq) {
      min_dist_sq = d2;
      closest_idx = pi;
    }
  }
  if (!closest_idx || min_dist_sq > lane_end_match_tolerance_sq) {
    return std::nullopt;
  }
  return closest_idx;
}

std::vector<PathPointWithLaneId> generate_shift_points(
  const LaneChangeBoundaryInfo & info, const QuinticShiftCoeffs & coeffs, const double L,
  const double delta_arc_length, const double speed_limit,
  const lanelet::ConstLanelet & lanelet_next, const lanelet::Id lanelet_prev_id)
{
  std::vector<PathPointWithLaneId> interp_points;
  for (double s = 0.0; s <= L + 1e-6; s += delta_arc_length) {
    const double sc = std::min(s, L);
    const double y_s = evaluate_quintic(coeffs, sc);
    const double yp_s = evaluate_quintic_derivative(coeffs, sc);

    const double s_on_next = info.s_projection + sc;
    if (s_on_next > info.next_centerline_length) {
      break;
    }

    const auto base_2d =
      lanelet::geometry::interpolatedPointAtDistance(lanelet_next.centerline2d(), s_on_next);
    const auto base_3d =
      lanelet::geometry::interpolatedPointAtDistance(lanelet_next.centerline(), s_on_next);

    const double ds = std::min(yaw_step, info.next_centerline_length - s_on_next);
    double base_yaw;
    if (ds > 1e-6) {
      const auto fwd =
        lanelet::geometry::interpolatedPointAtDistance(lanelet_next.centerline2d(), s_on_next + ds);
      base_yaw = std::atan2(fwd.y() - base_2d.y(), fwd.x() - base_2d.x());
    } else {
      const auto bwd = lanelet::geometry::interpolatedPointAtDistance(
        lanelet_next.centerline2d(), std::max(0.0, s_on_next - yaw_step));
      base_yaw = std::atan2(base_2d.y() - bwd.y(), base_2d.x() - bwd.x());
    }

    PathPointWithLaneId pp;
    pp.point.pose.position.x = base_2d.x() + y_s * (-std::sin(base_yaw));
    pp.point.pose.position.y = base_2d.y() + y_s * std::cos(base_yaw);
    pp.point.pose.position.z = base_3d.z();
    pp.point.pose.orientation =
      autoware_utils::create_quaternion_from_yaw(base_yaw + std::atan2(yp_s, 1.0));
    pp.point.longitudinal_velocity_mps = speed_limit;
    pp.lane_ids = {lanelet_next.id()};
    if (sc < L / 2.0) {
      pp.lane_ids.push_back(lanelet_prev_id);
    }
    interp_points.push_back(pp);
  }
  return interp_points;
}

void splice_shift_points(
  std::vector<PathPointWithLaneId> & path_points, const size_t prev_end_idx,
  const std::vector<PathPointWithLaneId> & interp_points,
  const lanelet::ConstLanelet & lanelet_next, const double merge_s_on_next)
{
  size_t merge_idx = path_points.size();
  std::optional<size_t> last_next_idx;
  for (size_t pi = prev_end_idx + 1; pi < path_points.size(); ++pi) {
    const auto & ids = path_points[pi].lane_ids;
    if (std::find(ids.begin(), ids.end(), lanelet_next.id()) == ids.end()) {
      continue;
    }
    last_next_idx = pi;
    const auto pp_2d = lanelet::BasicPoint2d(
      path_points[pi].point.pose.position.x, path_points[pi].point.pose.position.y);
    const auto pp_arc = lanelet::geometry::toArcCoordinates(lanelet_next.centerline2d(), pp_2d);
    if (pp_arc.length >= merge_s_on_next) {
      merge_idx = pi;
      break;
    }
  }
  if (merge_idx == path_points.size() && last_next_idx) {
    merge_idx = *last_next_idx + 1;
  }

  const size_t erase_begin = prev_end_idx;
  const size_t erase_end = std::min(merge_idx, path_points.size());
  path_points.erase(path_points.begin() + erase_begin, path_points.begin() + erase_end);
  path_points.insert(path_points.begin() + erase_begin, interp_points.begin(), interp_points.end());
}

}  // namespace

// ===========================================================================
// PathPlanner member functions
// ===========================================================================

bool PathPlanner::update_current_lanelet(const geometry_msgs::msg::Pose & current_pose)
{
  if (!current_lanelet_) {
    lanelet::ConstLanelet closest;
    if (
      lanelet::utils::query::getClosestLanelet(
        route_context_.route_lanelets, current_pose, &closest)) {
      current_lanelet_ = closest;
      return true;
    }
    return false;
  }

  lanelet::ConstLanelets candidates;
  if (
    const auto previous_lanelet =
      utils::get_previous_lanelet_within_route(*current_lanelet_, route_context_)) {
    candidates.push_back(*previous_lanelet);
  }
  candidates.push_back(*current_lanelet_);
  if (
    const auto next_lanelet =
      utils::get_next_lanelet_within_route(*current_lanelet_, route_context_)) {
    candidates.push_back(*next_lanelet);
  }

  // Include adjacent route lanelets so that ego transitions to the correct lane
  // during lane changes (e.g., 2->4) instead of being picked up by a longitudinally
  // adjacent lanelet on the wrong lane (e.g., 3)
  for (const auto & beside : route_context_.routing_graph_ptr->besides(*current_lanelet_)) {
    if (
      beside.id() != current_lanelet_->id() &&
      std::any_of(
        route_context_.route_lanelets.begin(), route_context_.route_lanelets.end(),
        [&](const auto & rl) { return rl.id() == beside.id(); })) {
      candidates.push_back(beside);
    }
  }

  if (
    lanelet::utils::query::getClosestLaneletWithConstrains(
      candidates, current_pose, &*current_lanelet_,
      params_.path_planning.ego_nearest_lanelet.dist_threshold,
      params_.path_planning.ego_nearest_lanelet.yaw_threshold)) {
    return true;
  }

  if (
    lanelet::utils::query::getClosestLanelet(
      route_context_.route_lanelets, current_pose, &*current_lanelet_)) {
    return true;
  }

  return false;
}

std::optional<PathWithLaneId> PathPlanner::plan_path(
  const geometry_msgs::msg::Pose & current_pose, const double ego_velocity)
{
  last_failure_code_ = PlanFailureCode::NONE;
  const auto path_length_backward = params_.path_planning.path_length.backward;
  const auto path_length_forward = params_.path_planning.path_length.forward;

  if (!update_current_lanelet(current_pose)) {
    last_failure_code_ = PlanFailureCode::UPDATE_CURRENT_LANELET_FAILED;
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 5000, "Failed to update current lanelet");
    return std::nullopt;
  }

  // No transition needed: use existing logic with closest preferred lanelet
  const auto & base_lanelet = [&]() -> const lanelet::ConstLanelet & {
    if (route_context_.preferred_lanelets.empty()) {
      return *current_lanelet_;
    }
    lanelet::ConstLanelet closest;
    if (
      lanelet::utils::query::getClosestLanelet(
        route_context_.preferred_lanelets, current_pose, &closest)) {
      route_context_.closest_preferred_lanelet = closest;
      return *route_context_.closest_preferred_lanelet;
    }
    return *current_lanelet_;
  }();

  lanelet::ConstLanelets lanelets{base_lanelet};
  const auto s_on_current_lanelet =
    lanelet::utils::getArcCoordinates({base_lanelet}, current_pose).length;

  const auto backward_length = std::max(
    0., path_length_backward + vehicle_info_.max_longitudinal_offset_m - s_on_current_lanelet);
  const auto backward_lanelets_within_route =
    utils::get_lanelets_within_route_up_to(base_lanelet, route_context_, backward_length);
  if (!backward_lanelets_within_route) {
    last_failure_code_ = PlanFailureCode::BACKWARD_LANELETS_FAILED;
    RCLCPP_ERROR(
      logger_, "Failed to get backward lanelets within route for current lanelet (id: %ld)",
      base_lanelet.id());
    return std::nullopt;
  }
  lanelets.insert(
    lanelets.begin(), backward_lanelets_within_route->begin(),
    backward_lanelets_within_route->end());

  //  Extend lanelets by backward_length even outside planned route to ensure
  //  ego footprint is inside lanelets if ego is at the beginning of start lane
  auto backward_lanelets_length =
    lanelet::utils::getLaneletLength2d(*backward_lanelets_within_route);
  while (backward_lanelets_length < backward_length) {
    const auto prev_lanelets = route_context_.routing_graph_ptr->previous(lanelets.front());
    if (prev_lanelets.empty()) {
      break;
    }
    // Prefer a lanelet that is in the route at branch points
    const auto selected = select_route_preferred_lanelet(prev_lanelets, route_context_);
    lanelets.insert(lanelets.begin(), selected);
    backward_lanelets_length += lanelet::geometry::length2d(selected);
  }

  const auto forward_length = std::max(
    0., path_length_forward + vehicle_info_.max_longitudinal_offset_m -
          (lanelet::geometry::length2d(base_lanelet) - s_on_current_lanelet));
  const auto forward_lanelets_within_route =
    utils::get_lanelets_within_route_after(base_lanelet, route_context_, forward_length);
  if (!forward_lanelets_within_route) {
    last_failure_code_ = PlanFailureCode::FORWARD_LANELETS_FAILED;
    RCLCPP_ERROR(
      logger_, "Failed to get forward lanelets within route for current lanelet (id: %ld)",
      base_lanelet.id());
    return std::nullopt;
  }
  lanelets.insert(
    lanelets.end(), forward_lanelets_within_route->begin(), forward_lanelets_within_route->end());

  // If the next preferred lanelet is a lateral neighbor of the last one we collected, extend
  // across the lane change. `s_before_lc` holds the arc length at the discontinuity within
  // `lanelets` and serves as the intersection-check cutoff for that case.
  std::optional<double> s_before_lc = [&]() -> std::optional<double> {
    const auto & preferred = route_context_.preferred_lanelets;
    auto pref_it = preferred.end();
    for (auto it = lanelets.rbegin(); it != lanelets.rend(); ++it) {
      pref_it = std::find_if(
        preferred.begin(), preferred.end(), [&](const auto & ll) { return ll.id() == it->id(); });
      if (pref_it != preferred.end()) {
        break;
      }
    }
    if (pref_it == preferred.end() || std::next(pref_it) == preferred.end()) {
      return std::nullopt;
    }
    const auto & next_preferred = *std::next(pref_it);
    const auto following = route_context_.routing_graph_ptr->following(*pref_it);
    const bool is_longitudinal_successor = std::any_of(
      following.begin(), following.end(),
      [&](const auto & ll) { return ll.id() == next_preferred.id(); });
    if (is_longitudinal_successor) {
      return std::nullopt;
    }

    while (lanelets.back().id() != pref_it->id()) {
      lanelets.pop_back();
    }
    const double s_boundary = lanelet::utils::getLaneletLength2d(lanelets);
    lanelets.push_back(next_preferred);
    const auto forward_from_next =
      utils::get_lanelets_within_route_after(next_preferred, route_context_, forward_length);
    if (forward_from_next) {
      lanelets.insert(lanelets.end(), forward_from_next->begin(), forward_from_next->end());
    }
    return s_boundary;
  }();

  if (!s_before_lc) {
    auto forward_lanelets_length =
      lanelet::utils::getLaneletLength2d(*forward_lanelets_within_route);
    while (forward_lanelets_length < forward_length) {
      const auto next_lanelets = route_context_.routing_graph_ptr->following(lanelets.back());
      if (next_lanelets.empty()) {
        break;
      }
      // Prefer a lanelet that is in the route at branch points
      const auto selected = select_route_preferred_lanelet(next_lanelets, route_context_);
      lanelets.insert(lanelets.end(), selected);
      forward_lanelets_length += lanelet::geometry::length2d(selected);
    }
  }

  const auto s = s_on_current_lanelet + backward_lanelets_length;
  const auto s_start = std::max(0., s - path_length_backward);
  const auto s_end = [&]() {
    auto s_end_val = s + path_length_forward;

    if (!utils::get_next_lanelet_within_route(lanelets.back(), route_context_)) {
      s_end_val = std::min(s_end_val, lanelet::utils::getLaneletLength2d(lanelets));
    }

    auto is_goal_lanelet = [&](const lanelet::ConstLanelet & ll) {
      return std::any_of(
        route_context_.goal_lanelets.begin(), route_context_.goal_lanelets.end(),
        [&](const auto & goal_ll) { return ll.id() == goal_ll.id(); });
    };

    for (auto [it, goal_arc_length] = std::make_tuple(lanelets.begin(), 0.); it != lanelets.end();
         ++it) {
      if (is_goal_lanelet(*it)) {
        goal_arc_length +=
          lanelet::utils::getArcCoordinates({*it}, route_context_.goal_pose).length;
        s_end_val = std::min(s_end_val, goal_arc_length);
        break;
      }
      goal_arc_length += lanelet::geometry::length2d(*it);
    }

    // Limit the intersection check to the pre-lane-change range to avoid false positives from
    // the centerline/bound discontinuity at the lane-change boundary.
    const double s_check_end =
      s_before_lc ? std::min(s_end_val + vehicle_info_.max_longitudinal_offset_m, *s_before_lc)
                  : s_end_val + vehicle_info_.max_longitudinal_offset_m;
    const lanelet::LaneletSequence lanelet_seq(lanelets);
    if (
      const auto s_intersection = utils::get_first_intersection_arc_length(
        lanelet_seq, std::max(0., s_start - vehicle_info_.max_longitudinal_offset_m), s_check_end,
        vehicle_info_.vehicle_length_m)) {
      s_end_val = std::min(
        s_end_val, std::max(0., *s_intersection - vehicle_info_.max_longitudinal_offset_m));
    }

    return s_end_val;
  }();

  if (s_end <= s_start) {
    last_failure_code_ = PlanFailureCode::INVALID_S_RANGE;
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "s_end (%.2f) <= s_start (%.2f), cannot generate path", s_end,
      s_start);
    return std::nullopt;
  }

  const auto path = generate_path(lanelets, s_start, s_end, ego_velocity);
  if (!path && last_failure_code_ == PlanFailureCode::NONE) {
    last_failure_code_ = PlanFailureCode::GENERATE_PATH_FAILED;
  }
  return path;
}

std::optional<PathWithLaneId> PathPlanner::generate_path(
  const lanelet::LaneletSequence & lanelet_sequence, const double s_start, const double s_end,
  const double ego_velocity)
{
  if (lanelet_sequence.empty()) {
    last_failure_code_ = PlanFailureCode::LANELET_SEQUENCE_EMPTY;
    RCLCPP_ERROR(logger_, "Lanelet sequence is empty");
    return std::nullopt;
  }

  std::vector<PathPointWithLaneId> path_points_with_lane_id{};

  const auto waypoint_groups = utils::get_waypoint_groups(
    lanelet_sequence, *route_context_.lanelet_map_ptr,
    params_.path_planning.waypoint_group.separation_threshold,
    params_.path_planning.waypoint_group.interval_margin_ratio);

  auto extended_lanelets = lanelet_sequence.lanelets();
  auto extended_arc_length = 0.;
  for (const auto & [waypoints, interval] : waypoint_groups) {
    while (interval.start + extended_arc_length < 0.) {
      const auto prev_lanelets =
        route_context_.routing_graph_ptr->previous(extended_lanelets.front());
      if (prev_lanelets.empty()) {
        break;
      }
      extended_lanelets.insert(extended_lanelets.begin(), prev_lanelets.front());
      extended_arc_length += lanelet::utils::getLaneletLength2d(prev_lanelets.front());
    }
  }

  const auto add_path_point =
    [&](const lanelet::ConstPoint3d & path_point, const lanelet::Id & lane_id) {
      PathPointWithLaneId path_point_with_lane_id{};
      path_point_with_lane_id.lane_ids.push_back(lane_id);
      path_point_with_lane_id.point.pose.position =
        lanelet::utils::conversion::toGeomMsgPt(path_point);
      path_point_with_lane_id.point.longitudinal_velocity_mps =
        route_context_.traffic_rules_ptr
          ->speedLimit(route_context_.lanelet_map_ptr->laneletLayer.get(lane_id))
          .speedLimit.value();
      path_points_with_lane_id.push_back(std::move(path_point_with_lane_id));
    };

  const lanelet::LaneletSequence extended_lanelet_sequence(extended_lanelets);
  std::optional<size_t> overlapping_waypoint_group_index;

  for (auto [lanelet_it, s] = std::make_tuple(extended_lanelet_sequence.begin(), 0.);
       lanelet_it != extended_lanelet_sequence.end(); ++lanelet_it) {
    const auto & centerline = lanelet_it->centerline();

    for (auto point_it = centerline.begin(); point_it != centerline.end(); ++point_it) {
      if (point_it != centerline.begin()) {
        s += lanelet::geometry::distance2d(*std::prev(point_it), *point_it);
      } else if (lanelet_it != extended_lanelet_sequence.begin()) {
        continue;
      }

      if (overlapping_waypoint_group_index) {
        const auto & [waypoints, interval] = waypoint_groups[*overlapping_waypoint_group_index];
        if (s >= interval.start + extended_arc_length && s <= interval.end + extended_arc_length) {
          continue;
        }
        overlapping_waypoint_group_index.reset();
      }

      for (size_t i = 0; i < waypoint_groups.size(); ++i) {
        const auto & [waypoints, interval] = waypoint_groups[i];
        if (s < interval.start + extended_arc_length || s > interval.end + extended_arc_length) {
          continue;
        }
        for (const auto & waypoint : waypoints) {
          add_path_point(waypoint.point, waypoint.lane_id);
        }
        overlapping_waypoint_group_index = i;
        break;
      }
      if (overlapping_waypoint_group_index) {
        continue;
      }

      add_path_point(*point_it, lanelet_it->id());
      if (
        point_it == std::prev(centerline.end()) &&
        lanelet_it != std::prev(extended_lanelet_sequence.end())) {
        if (
          lanelet_it != extended_lanelet_sequence.begin() ||
          lanelet_it->id() == lanelet_sequence.begin()->id()) {
          path_points_with_lane_id.back().lane_ids.push_back(std::next(lanelet_it)->id());
        } else {
          path_points_with_lane_id.back().lane_ids = {std::next(lanelet_it)->id()};
        }
      }
    }
  }

  if (path_points_with_lane_id.empty()) {
    last_failure_code_ = PlanFailureCode::NO_PATH_POINTS;
    RCLCPP_ERROR(logger_, "No path points generated from lanelet sequence");
    return std::nullopt;
  }

  interpolate_lane_change_sections(
    path_points_with_lane_id, extended_lanelet_sequence, ego_velocity);

  auto trajectory = autoware::experimental::trajectory::pretty_build(path_points_with_lane_id);
  if (!trajectory) {
    last_failure_code_ = PlanFailureCode::TRAJECTORY_BUILD_FAILED;
    RCLCPP_ERROR(logger_, "Failed to build trajectory from path points");
    return std::nullopt;
  }

  // Attach orientation for all the points
  trajectory->align_orientation_with_trajectory_direction();

  const auto s_path_start = utils::get_arc_length_on_path(
    extended_lanelet_sequence, path_points_with_lane_id, extended_arc_length + s_start);
  const auto s_path_end = utils::get_arc_length_on_path(
    extended_lanelet_sequence, path_points_with_lane_id, extended_arc_length + s_end);

  // Crop start first so that goal connection shortening does not skip start cropping
  if (s_path_start > 0 && trajectory->length() > s_path_start) {
    trajectory->crop(s_path_start, trajectory->length() - s_path_start);
  }

  // Adjust s_path_end relative to the new trajectory origin
  const auto adjusted_s_path_end = s_path_end - s_path_start;

  // Check if the goal point is in the search range
  // Note: We only see if the goal is approaching the tail of the path.
  const auto s_path_end_clamped = std::min(trajectory->length(), adjusted_s_path_end);
  const auto distance_to_goal = autoware_utils::calc_distance2d(
    trajectory->compute(s_path_end_clamped), route_context_.goal_pose);

  bool goal_connection_applied = false;
  if (distance_to_goal < params_.path_planning.smooth_goal_connection.search_radius_range) {
    auto refined_path = utils::modify_path_for_smooth_goal_connection(
      *trajectory, route_context_, params_.path_planning.smooth_goal_connection.search_radius_range,
      params_.path_planning.smooth_goal_connection.pre_goal_offset);

    if (refined_path) {
      refined_path->align_orientation_with_trajectory_direction();
      *trajectory = *refined_path;
      goal_connection_applied = true;
    }
  }

  // Crop end
  if (!goal_connection_applied && trajectory->length() > adjusted_s_path_end) {
    trajectory->crop(0., adjusted_s_path_end);
  }

  if (trajectory->length() < 1e-3) {
    last_failure_code_ = PlanFailureCode::TRAJECTORY_TOO_SHORT_AFTER_CROP;
    RCLCPP_WARN(logger_, "Trajectory length too short after cropping: %f", trajectory->length());
    return std::nullopt;
  }

  // Compose the polished path
  PathWithLaneId finalized_path_with_lane_id{};
  finalized_path_with_lane_id.points = trajectory->restore();

  if (finalized_path_with_lane_id.points.empty()) {
    last_failure_code_ = PlanFailureCode::FINALIZED_PATH_EMPTY;
    RCLCPP_ERROR(logger_, "Finalized path points are empty after cropping");
    return std::nullopt;
  }

  // Set header which is needed to engage
  finalized_path_with_lane_id.header.frame_id = route_context_.route_frame_id;
  finalized_path_with_lane_id.header.stamp = clock_->now();

  const auto [left_bound, right_bound] = utils::get_path_bounds(
    extended_lanelet_sequence,
    std::max(0., extended_arc_length + s_start - vehicle_info_.max_longitudinal_offset_m),
    extended_arc_length + s_end + vehicle_info_.max_longitudinal_offset_m);
  finalized_path_with_lane_id.left_bound = left_bound;
  finalized_path_with_lane_id.right_bound = right_bound;

  return finalized_path_with_lane_id;
}

// ===========================================================================
// Lane change interpolation
// ===========================================================================

void PathPlanner::interpolate_lane_change_sections(
  std::vector<PathPointWithLaneId> & path_points, const lanelet::LaneletSequence & lanelet_sequence,
  const double ego_velocity)
{
  if (lanelet_sequence.size() < 2 || path_points.size() < 2) {
    return;
  }

  const auto & shift_params = params_.path_planning.path_shift;
  const auto & lanelets = lanelet_sequence.lanelets();

  const auto boundary_idx = find_lane_change_boundary(lanelets, shift_params.minimum_shift_length);
  if (!boundary_idx) {
    return;
  }

  const auto & lanelet_prev = lanelets[*boundary_idx];
  const auto & lanelet_next = lanelets[*boundary_idx + 1];

  // Project the previous lanelet's end onto the next centerline to obtain
  // lateral offset, yaw diff, initial curvature, and arc-length projection.
  const auto info = compute_lane_change_boundary_info(lanelet_prev, lanelet_next);
  if (info.abs_lateral_offset < shift_params.minimum_shift_length) {
    return;
  }

  const auto prev_end_idx =
    find_closest_path_index(path_points, lanelet_prev.id(), info.prev_end_geom);
  if (!prev_end_idx) {
    return;
  }

  const double clamped_v =
    std::max(std::max(0.0, ego_velocity), shift_params.min_speed_for_curvature);
  double L = compute_shift_length_from_lateral_accel(
    info.abs_lateral_offset, clamped_v, shift_params.lateral_accel_limit,
    shift_params.minimum_shift_distance);

  // Intentionally limit the shift length to lanelet_next only; extending the
  // shift across subsequent lanelets would require multi-lanelet interpolation
  // in generate_shift_points/splice_shift_points and is not supported.
  // TODO(odashima): check required behavior
  const double available_length = info.next_centerline_length - info.s_projection;
  if (L > available_length) {
    RCLCPP_WARN(
      logger_, "Lane change interpolation: shift length %.2f m > available %.2f m, clamping.", L,
      available_length);
    L = available_length;
  }
  if (L < 1e-3) {
    return;
  }

  const auto coeffs =
    compute_quintic_shift_coeffs(info.lateral_offset, info.yaw_diff, info.start_curvature, L);

  const double next_speed_limit =
    route_context_.traffic_rules_ptr
      ->speedLimit(route_context_.lanelet_map_ptr->laneletLayer.get(lanelet_next.id()))
      .speedLimit.value();

  const auto interp_points = generate_shift_points(
    info, coeffs, L, params_.path_planning.output.delta_arc_length, next_speed_limit, lanelet_next,
    lanelet_prev.id());
  if (interp_points.empty()) {
    return;
  }

  splice_shift_points(
    path_points, *prev_end_idx, interp_points, lanelet_next, info.s_projection + L);
}

// ===========================================================================
// Trajectory shifting to base_link
// ===========================================================================

Trajectory PathPlanner::shift_trajectory_to_ego(
  const Trajectory & trajectory, const geometry_msgs::msg::Pose & ego_pose,
  const double ego_velocity, const double ego_yaw_rate, const TrajectoryShiftParams & params,
  const double delta_arc_length)
{
  if (trajectory.points.size() < 2) {
    return trajectory;
  }

  const double lateral_offset =
    autoware::motion_utils::calcLateralOffset(trajectory.points, ego_pose.position);
  const size_t nearest_idx =
    autoware::motion_utils::findNearestIndex(trajectory.points, ego_pose.position);
  const double ego_yaw = tf2::getYaw(ego_pose.orientation);
  const double traj_yaw = tf2::getYaw(trajectory.points.at(nearest_idx).pose.orientation);
  const double signed_yaw_dev = autoware_utils::normalize_radian(ego_yaw - traj_yaw);
  const double abs_yaw_dev = std::abs(signed_yaw_dev);

  if (
    std::abs(lateral_offset) < params.minimum_shift_length &&
    abs_yaw_dev < params.minimum_shift_yaw) {
    return trajectory;
  }

  const double clamped_velocity =
    std::max(std::max(0.0, ego_velocity), params.min_speed_for_curvature);
  const double abs_d = std::abs(lateral_offset);
  double L = compute_shift_length_from_lateral_accel(
    abs_d, clamped_velocity, params.lateral_accel_limit, params.minimum_shift_distance);

  double accumulated_length = 0.0;
  size_t merge_idx = nearest_idx;
  for (size_t i = nearest_idx; i + 1 < trajectory.points.size(); ++i) {
    accumulated_length += autoware_utils::calc_distance2d(
      trajectory.points.at(i).pose.position, trajectory.points.at(i + 1).pose.position);
    merge_idx = i + 1;
    if (accumulated_length >= L) {
      break;
    }
  }
  if (merge_idx >= trajectory.points.size() - 1) {
    RCLCPP_WARN(
      rclcpp::get_logger("in_lane_mrm_planner").get_child("path_shift_to_ego"),
      "Trajectory is shorter than the target shift length (%.2f m < %.2f m). "
      "Terminal boundary conditions (y=0, y'=0, y''=0) cannot be satisfied; "
      "the shift polynomial will not converge smoothly at the merge point.",
      accumulated_length, L);
    L = accumulated_length;
    merge_idx = trajectory.points.size() - 2;
  }

  const double kappa0 = ego_yaw_rate / clamped_velocity;
  const auto coeffs = compute_quintic_shift_coeffs(lateral_offset, signed_yaw_dev, kappa0, L);

  const double ref_velocity = trajectory.points.at(nearest_idx).longitudinal_velocity_mps;
  std::vector<TrajectoryPoint> shifted_points;

  TrajectoryPoint ego_pt;
  ego_pt.pose = ego_pose;
  ego_pt.longitudinal_velocity_mps = ref_velocity;
  shifted_points.push_back(ego_pt);

  for (double s = delta_arc_length; s < L; s += delta_arc_length) {
    const double y_s = evaluate_quintic(coeffs, s);
    const double yp_s = evaluate_quintic_derivative(coeffs, s);

    const auto base_pose =
      autoware::motion_utils::calcLongitudinalOffsetPose(trajectory.points, ego_pose.position, s);
    if (!base_pose) {
      break;
    }

    const double base_yaw = tf2::getYaw(base_pose->orientation);
    TrajectoryPoint pt;
    pt.pose.position.x = base_pose->position.x + y_s * (-std::sin(base_yaw));
    pt.pose.position.y = base_pose->position.y + y_s * std::cos(base_yaw);
    pt.pose.position.z = base_pose->position.z;
    pt.pose.orientation =
      autoware_utils::create_quaternion_from_yaw(base_yaw + std::atan2(yp_s, 1.0));
    pt.longitudinal_velocity_mps = ref_velocity;
    shifted_points.push_back(pt);
  }

  for (size_t i = merge_idx; i < trajectory.points.size(); ++i) {
    shifted_points.push_back(trajectory.points.at(i));
  }

  Trajectory output;
  output.header = trajectory.header;
  output.points = shifted_points;
  return output;
}

}  // namespace autoware::in_lane_mrm_planner
