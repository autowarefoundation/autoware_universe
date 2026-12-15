// Copyright 2022 Autoware Foundation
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

#include "state.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/geometry/pose_deviation.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

namespace autoware::operation_mode_transition_manager
{

using autoware::motion_utils::findNearestIndex;
using autoware_utils::calc_distance2d;
using autoware_utils::calc_yaw_deviation;

using DebugInfo =
  autoware_operation_mode_transition_manager::msg::OperationModeTransitionManagerDebug;

void setAllOk(DebugInfo & debug_info)
{
  debug_info.is_all_ok = true;
  debug_info.engage_allowed_for_stopped_vehicle = true;
  debug_info.large_acceleration_ok = true;
  debug_info.large_lateral_acceleration_diff_ok = true;
  debug_info.large_lateral_acceleration_ok = true;
  debug_info.lateral_deviation_ok = true;
  debug_info.speed_lower_deviation_ok = true;
  debug_info.speed_upper_deviation_ok = true;
  debug_info.stop_ok = true;
  debug_info.trajectory_available_ok = true;
  debug_info.yaw_deviation_ok = true;
}

AutonomousMode::AutonomousMode(rclcpp::Node * node)
: logger_(node->get_logger()), clock_(node->get_clock())
{
  vehicle_info_ = autoware::vehicle_info_utils::VehicleInfoUtils(*node).getVehicleInfo();

  check_engage_condition_ = node->declare_parameter<bool>("check_engage_condition");
  enable_engage_on_driving_ = node->declare_parameter<bool>("enable_engage_on_driving");
  nearest_dist_deviation_threshold_ =
    node->declare_parameter<double>("nearest_dist_deviation_threshold");
  nearest_yaw_deviation_threshold_ =
    node->declare_parameter<double>("nearest_yaw_deviation_threshold");

  // params for mode change available
  {
    auto & p = engage_acceptable_param_;
    p.allow_autonomous_in_stopped =
      node->declare_parameter<bool>("engage_acceptable_limits.allow_autonomous_in_stopped");
    p.dist_threshold = node->declare_parameter<double>("engage_acceptable_limits.dist_threshold");
    p.speed_upper_threshold =
      node->declare_parameter<double>("engage_acceptable_limits.speed_upper_threshold");
    p.speed_lower_threshold =
      node->declare_parameter<double>("engage_acceptable_limits.speed_lower_threshold");
    p.yaw_threshold = node->declare_parameter<double>("engage_acceptable_limits.yaw_threshold");
    p.acc_threshold = node->declare_parameter<double>("engage_acceptable_limits.acc_threshold");
    p.lateral_acc_threshold =
      node->declare_parameter<double>("engage_acceptable_limits.lateral_acc_threshold");
    p.lateral_acc_diff_threshold =
      node->declare_parameter<double>("engage_acceptable_limits.lateral_acc_diff_threshold");
  }

  // params for mode change completed
  {
    auto & p = stable_check_param_;
    p.duration = node->get_parameter("stable_check.duration").as_double();
    p.dist_threshold = node->declare_parameter<double>("stable_check.dist_threshold");
    p.speed_upper_threshold = node->declare_parameter<double>("stable_check.speed_upper_threshold");
    p.speed_lower_threshold = node->declare_parameter<double>("stable_check.speed_lower_threshold");
    p.yaw_threshold = node->declare_parameter<double>("stable_check.yaw_threshold");
  }
}

void AutonomousMode::update(bool transition)
{
  if (!transition) {
    stable_start_time_.reset();
  }
}

bool AutonomousMode::isModeChangeCompleted(const InputData & input_data)
{
  if (!input_data.kinematics) return false;
  if (!input_data.trajectory) return false;
  const auto & kinematics = input_data.kinematics.value();
  const auto & trajectory = input_data.trajectory.value();

  if (!check_engage_condition_) {
    return true;
  }

  const auto current_speed = kinematics.twist.twist.linear.x;
  const auto & param = engage_acceptable_param_;

  // Engagement completes quickly if the vehicle is stopped.
  if (param.allow_autonomous_in_stopped && std::abs(current_speed) < 0.01) {
    return true;
  }

  const auto unstable = [this]() {
    stable_start_time_.reset();
    return false;
  };

  if (trajectory.points.size() < 2) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 3000, "Not stable yet: trajectory size must be > 2");
    return unstable();
  }

  const auto closest_idx = findNearestIndex(
    trajectory.points, kinematics.pose.pose, nearest_dist_deviation_threshold_,
    nearest_yaw_deviation_threshold_);
  if (!closest_idx) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 3000, "Not stable yet: closest point not found");
    return unstable();
  }

  const auto closest_point = trajectory.points.at(*closest_idx);

  // check for lateral deviation
  const auto dist_deviation =
    autoware::motion_utils::calcLateralOffset(trajectory.points, kinematics.pose.pose.position);
  if (std::isnan(dist_deviation)) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000, "Not stable yet: lateral offset calculation failed.");
    return unstable();
  }
  if (dist_deviation > stable_check_param_.dist_threshold) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000, "Not stable yet: distance deviation is too large: %f",
      dist_deviation);
    return unstable();
  }

  // check for yaw deviation
  const auto yaw_deviation =
    autoware::motion_utils::calcYawDeviation(trajectory.points, kinematics.pose.pose);
  if (std::isnan(yaw_deviation)) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000, "Not stable yet: lateral offset calculation failed.");
    return unstable();
  }
  if (yaw_deviation > stable_check_param_.yaw_threshold) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000, "Not stable yet: yaw deviation is too large: %f", yaw_deviation);
    return unstable();
  }

  // check for speed deviation
  const auto speed_deviation =
    kinematics.twist.twist.linear.x - closest_point.longitudinal_velocity_mps;
  if (speed_deviation > stable_check_param_.speed_upper_threshold) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000, "Not stable yet: ego speed is too high: %f", speed_deviation);
    return unstable();
  }
  if (speed_deviation < stable_check_param_.speed_lower_threshold) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000, "Not stable yet: ego speed is too low: %f", speed_deviation);
    return unstable();
  }

  // count start.
  if (!stable_start_time_) {
    stable_start_time_ = std::make_unique<rclcpp::Time>(clock_->now());
  }

  // keep being stable for enough time.
  const double stable_time = (clock_->now() - *stable_start_time_).seconds();
  const bool is_system_stable = stable_time > stable_check_param_.duration;
  RCLCPP_INFO_THROTTLE(logger_, *clock_, 3000, "Now stable: now duration: %f", stable_time);
  return is_system_stable;
}

bool AutonomousMode::hasDangerAcceleration(
  const Odometry & kinematics, const Control & control_cmd) const
{
  const bool is_stopping = std::abs(kinematics.twist.twist.linear.x) < 0.01;
  if (is_stopping) {
    return false;  // any acceleration is ok when stopped
  }

  const bool has_large_acc =
    std::abs(control_cmd.longitudinal.acceleration) > engage_acceptable_param_.acc_threshold;
  return has_large_acc;
}

std::pair<bool, bool> AutonomousMode::hasDangerLateralAcceleration(
  const Odometry & kinematics, const Control & control_cmd)
{
  const auto wheelbase = vehicle_info_.wheel_base_m;
  const auto curr_vx = kinematics.twist.twist.linear.x;
  const auto curr_wz = kinematics.twist.twist.angular.z;

  // Calculate angular velocity from kinematics model.
  // Use current_vx to focus on the steering behavior.
  const auto target_wz = curr_vx * std::tan(control_cmd.lateral.steering_tire_angle) / wheelbase;

  const auto curr_lat_acc = curr_vx * curr_wz;
  const auto target_lat_acc = curr_vx * target_wz;

  const bool has_large_lat_acc =
    std::abs(curr_lat_acc) > engage_acceptable_param_.lateral_acc_threshold;
  const bool has_large_lat_acc_diff =
    std::abs(curr_lat_acc - target_lat_acc) > engage_acceptable_param_.lateral_acc_diff_threshold;

  debug_info_.lateral_acceleration = curr_lat_acc;
  debug_info_.lateral_acceleration_deviation = curr_lat_acc - target_lat_acc;

  return {has_large_lat_acc, has_large_lat_acc_diff};
}

bool AutonomousMode::isModeChangeAvailable(const InputData & input_data)
{
  if (!input_data.kinematics) return false;
  if (!input_data.trajectory) return false;
  if (!input_data.trajectory_follower_control_cmd) return false;
  if (!input_data.control_cmd) return false;
  const auto & kinematics = input_data.kinematics.value();
  const auto & trajectory = input_data.trajectory.value();
  const auto & trajectory_follower_control_cmd = input_data.trajectory_follower_control_cmd.value();
  const auto & control_cmd = input_data.control_cmd.value();
  const auto current_speed = kinematics.twist.twist.linear.x;
  const auto target_control_speed = control_cmd.longitudinal.velocity;
  const auto & param = engage_acceptable_param_;

  if (!enable_engage_on_driving_ && std::fabs(current_speed) > 1.0e-2) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000,
      "Engage unavailable: enable_engage_on_driving is false, and the vehicle is not "
      "stationary.");
    debug_info_ = DebugInfo{};  // all false
    return false;
  }

  if (!check_engage_condition_) {
    setAllOk(debug_info_);
    return true;
  }

  if (trajectory.points.size() < 2) {
    RCLCPP_WARN_SKIPFIRST_THROTTLE(
      logger_, *clock_, 5000, "Engage unavailable: trajectory size must be > 2");
    debug_info_ = DebugInfo{};  // all false
    return false;
  }

  const auto closest_idx = findNearestIndex(
    trajectory.points, kinematics.pose.pose, nearest_dist_deviation_threshold_,
    nearest_yaw_deviation_threshold_);
  if (!closest_idx) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 3000, "Engage unavailable: closest point not found");
    debug_info_ = DebugInfo{};  // all false
    return false;               // closest trajectory point not found.
  }
  const auto closest_point = trajectory.points.at(*closest_idx);
  const auto target_planning_speed = closest_point.longitudinal_velocity_mps;

  // No engagement is lateral control error is large
  const auto lateral_deviation = calc_distance2d(closest_point.pose, kinematics.pose.pose);
  const bool lateral_deviation_ok = lateral_deviation < param.dist_threshold;

  // No engagement is yaw control error is large
  const auto yaw_deviation = calc_yaw_deviation(closest_point.pose, kinematics.pose.pose);
  const bool yaw_deviation_ok = yaw_deviation < param.yaw_threshold;

  // No engagement if speed control error is large
  const auto speed_deviation = current_speed - target_planning_speed;
  const bool speed_upper_deviation_ok = speed_deviation <= param.speed_upper_threshold;
  const bool speed_lower_deviation_ok = speed_deviation >= param.speed_lower_threshold;

  // No engagement if the vehicle is moving but the target speed is zero.
  const bool is_stop_cmd_indicated =
    std::abs(target_control_speed) < 0.01 ||
    std::abs(trajectory_follower_control_cmd.longitudinal.velocity) < 0.01;
  const bool stop_ok = !(std::abs(current_speed) > 0.1 && is_stop_cmd_indicated);

  // No engagement if the large acceleration is commanded.
  const bool large_acceleration_ok = !hasDangerAcceleration(kinematics, control_cmd);

  // No engagement if the lateral acceleration is over threshold
  const auto [has_large_lat_acc, has_large_lat_acc_diff] =
    hasDangerLateralAcceleration(kinematics, control_cmd);
  const auto large_lateral_acceleration_ok = !has_large_lat_acc;
  const auto large_lateral_acceleration_diff_ok = !has_large_lat_acc_diff;

  // No engagement if a stop is expected within a certain period of time
  // TODO(Horibe): write me
  // ...

  const bool is_all_ok = lateral_deviation_ok && yaw_deviation_ok && speed_upper_deviation_ok &&
                         speed_lower_deviation_ok && stop_ok && large_acceleration_ok &&
                         large_lateral_acceleration_ok && large_lateral_acceleration_diff_ok;

  // set for debug info
  {
    debug_info_.is_all_ok = is_all_ok;
    debug_info_.engage_allowed_for_stopped_vehicle = false;
    debug_info_.trajectory_available_ok = true;
    debug_info_.lateral_deviation_ok = lateral_deviation_ok;
    debug_info_.yaw_deviation_ok = yaw_deviation_ok;
    debug_info_.speed_upper_deviation_ok = speed_upper_deviation_ok;
    debug_info_.speed_lower_deviation_ok = speed_lower_deviation_ok;
    debug_info_.stop_ok = stop_ok;
    debug_info_.large_acceleration_ok = large_acceleration_ok;
    debug_info_.large_lateral_acceleration_ok = large_lateral_acceleration_ok;
    debug_info_.large_lateral_acceleration_diff_ok = large_lateral_acceleration_diff_ok;

    debug_info_.current_speed = current_speed;
    debug_info_.target_control_speed = target_control_speed;
    debug_info_.target_planning_speed = target_planning_speed;
    debug_info_.target_control_acceleration = control_cmd.longitudinal.acceleration;

    // Following values are set by the hasDangerLateralAcceleration function.
    // lateral_acceleration
    // lateral_acceleration_deviation

    debug_info_.lateral_deviation = lateral_deviation;
    debug_info_.yaw_deviation = yaw_deviation;
    debug_info_.speed_deviation = speed_deviation;
  }

  // Engagement is ready if the vehicle is stopped.
  // (this is checked in the end to calculate some debug values.)
  if (param.allow_autonomous_in_stopped && std::abs(current_speed) < 0.01) {
    debug_info_.is_all_ok = true;
    debug_info_.engage_allowed_for_stopped_vehicle = true;
    return true;
  }

  return is_all_ok;
}

}  // namespace autoware::operation_mode_transition_manager
