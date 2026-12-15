// Copyright 2022 Tier IV, Inc.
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

#include "mrm_emergency_stop_operator_core.hpp"

#include <autoware_utils/ros/update_param.hpp>

#include <utility>
#include <vector>

namespace autoware::mrm_emergency_stop_operator
{

MrmEmergencyStopOperator::MrmEmergencyStopOperator(const rclcpp::NodeOptions & node_options)
: autoware::agnocast_wrapper::Node("mrm_emergency_stop_operator", node_options)
{
  // Parameter
  params_.update_rate = declare_parameter<int>("update_rate");
  params_.target_acceleration = declare_parameter<double>("target_acceleration");
  params_.target_jerk = declare_parameter<double>("target_jerk");

  // Subscriber
  sub_control_cmd_ = create_subscription<Control>(
    "~/input/control/control_cmd", 1,
    std::bind(&MrmEmergencyStopOperator::onControlCommand, this, std::placeholders::_1));

  // Publisher
  pub_control_cmd_ = create_publisher<Control>("~/output/mrm/emergency_stop/control_cmd", 1);

  // Timer
  const auto update_period_ns = rclcpp::Rate(params_.update_rate).period();
  timer_ = autoware::agnocast_wrapper::create_timer(
    this, get_clock(), update_period_ns, std::bind(&MrmEmergencyStopOperator::onTimer, this));

  // Initialize
  is_operating_ = false;
  is_prev_control_cmd_subscribed_ = false;

  // Parameter Callback
  set_param_res_ = add_on_set_parameters_callback(
    std::bind(&MrmEmergencyStopOperator::onParameter, this, std::placeholders::_1));

  // Driving mode interface
  pub_mrm_state_ = create_publisher<DrivingModeMrmState>("~/output/mrm_state", 1);
  pub_driving_mode_active_ = create_publisher<DrivingModeFlag>("~/output/driving_mode_active", 1);
  sub_driving_mode_request_ = create_subscription<DrivingModeRequest>(
    "~/input/driving_mode_request", 1,
    std::bind(&MrmEmergencyStopOperator::onDrivingModeRequest, this, std::placeholders::_1));
  sub_driving_mode_info_ = create_subscription<DrivingModeInfo>(
    "~/input/driving_mode_info", rclcpp::QoS(1).transient_local(),
    std::bind(&MrmEmergencyStopOperator::onDrivingModeInfo, this, std::placeholders::_1));
}

rcl_interfaces::msg::SetParametersResult MrmEmergencyStopOperator::onParameter(
  const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;
  update_param<double>(parameters, "target_acceleration", params_.target_acceleration);
  update_param<double>(parameters, "target_jerk", params_.target_jerk);

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

void MrmEmergencyStopOperator::onControlCommand(const Control & msg)
{
  if (!is_operating_) {
    prev_control_cmd_ = msg;
    is_prev_control_cmd_subscribed_ = true;
  }
}

void MrmEmergencyStopOperator::onDrivingModeRequest(const DrivingModeRequest & msg)
{
  is_operating_ = (msg.mode == driving_mode_id_);
}

void MrmEmergencyStopOperator::onDrivingModeInfo(const DrivingModeInfo & msg)
{
  for (const auto & item : msg.items) {
    if (item.name == "emergency_stop") {
      driving_mode_id_ = item.mode;
      break;
    }
  }
}

void MrmEmergencyStopOperator::publishDrivingModeActive() const
{
  if (!driving_mode_id_) {
    return;
  }

  tier4_system_msgs::msg::DrivingModeFlagItem item;
  item.mode = driving_mode_id_.value();
  item.flag = is_operating_;

  DrivingModeFlag msg;
  msg.stamp = this->now();
  msg.items = {item};
  pub_driving_mode_active_->publish(msg);
}

void MrmEmergencyStopOperator::publishMrmState() const
{
  // See the following page for the definition of the MRM state.
  // https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture-v1/interfaces/ad-api/features/fail-safe/#mrm-state
  using tier4_system_msgs::msg::DrivingModeMrmStateItem;
  if (!driving_mode_id_) {
    return;
  }

  DrivingModeMrmStateItem item;
  item.mode = driving_mode_id_.value();
  item.state = is_operating_ ? DrivingModeMrmStateItem::OPERATING : DrivingModeMrmStateItem::NORMAL;

  auto msg = ALLOCATE_OUTPUT_MESSAGE_UNIQUE(pub_mrm_state_);
  msg->stamp = this->now();
  msg->items = {item};
  pub_mrm_state_->publish(std::move(msg));
}

void MrmEmergencyStopOperator::publishControlCommand(const Control & command) const
{
  auto control_cmd = ALLOCATE_OUTPUT_MESSAGE_UNIQUE(pub_control_cmd_);
  *control_cmd = command;
  pub_control_cmd_->publish(std::move(control_cmd));
}

void MrmEmergencyStopOperator::onTimer()
{
  if (is_operating_) {
    auto control_cmd = calcTargetAcceleration(prev_control_cmd_);
    publishControlCommand(control_cmd);
    prev_control_cmd_ = control_cmd;
  } else {
    publishControlCommand(prev_control_cmd_);
  }
  publishDrivingModeActive();
  publishMrmState();
}

Control MrmEmergencyStopOperator::calcTargetAcceleration(const Control & prev_control_cmd) const
{
  auto control_cmd = Control();

  if (!is_prev_control_cmd_subscribed_) {
    control_cmd.stamp = this->now();
    control_cmd.longitudinal.stamp = this->now();
    control_cmd.longitudinal.velocity = 0.0;
    control_cmd.longitudinal.acceleration = static_cast<float>(params_.target_acceleration);
    control_cmd.longitudinal.jerk = 0.0;
    control_cmd.lateral.stamp = this->now();
    control_cmd.lateral.steering_tire_angle = 0.0;
    control_cmd.lateral.steering_tire_rotation_rate = 0.0;
    return control_cmd;
  }

  control_cmd = prev_control_cmd;
  const auto dt = (this->now() - prev_control_cmd.stamp).seconds();

  control_cmd.stamp = this->now();
  control_cmd.longitudinal.stamp = this->now();
  control_cmd.longitudinal.velocity = static_cast<float>(std::max(
    prev_control_cmd.longitudinal.velocity + prev_control_cmd.longitudinal.acceleration * dt, 0.0));
  control_cmd.longitudinal.acceleration = static_cast<float>(std::max(
    prev_control_cmd.longitudinal.acceleration + params_.target_jerk * dt,
    params_.target_acceleration));
  if (prev_control_cmd.longitudinal.acceleration == params_.target_acceleration) {
    control_cmd.longitudinal.jerk = 0.0;
  } else {
    control_cmd.longitudinal.jerk = static_cast<float>(params_.target_jerk);
  }

  return control_cmd;
}

}  // namespace autoware::mrm_emergency_stop_operator

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::mrm_emergency_stop_operator::MrmEmergencyStopOperator)
