// Copyright 2026 Autoware Foundation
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

#include "switch_rule/ndt_gnss_fallback_rule.hpp"

#include <autoware_utils_rclcpp/parameter.hpp>

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace autoware::pose_estimator_arbiter::switch_rule
{
namespace
{
GnssFallbackParam load_param(rclcpp::Node & node)
{
  const auto get = [&node](const std::string & name) {
    return autoware_utils_rclcpp::get_or_declare_parameter<double>(
      node, "ndt_gnss_fallback_rule." + name);
  };

  GnssFallbackParam param;
  param.ndt_timeout_sec = get("ndt_timeout_sec");
  param.ndt_recovery_sec = get("ndt_recovery_sec");
  param.gnss_timeout_sec = get("gnss_timeout_sec");
  param.gnss_max_stddev_xy_m = get("gnss_max_stddev_xy_m");
  param.gnss_max_stddev_z_m = get("gnss_max_stddev_z_m");
  param.gnss_max_stddev_yaw_deg = get("gnss_max_stddev_yaw_deg");
  param.max_position_difference_m = get("max_position_difference_m");
  param.max_yaw_difference_deg = get("max_yaw_difference_deg");
  param.max_fallback_distance_m = get("max_fallback_distance_m");
  return param;
}
}  // namespace

NdtGnssFallbackRule::NdtGnssFallbackRule(
  rclcpp::Node & node, const std::unordered_set<PoseEstimatorType> & running_estimator_list,
  const std::shared_ptr<const SharedData> & shared_data)
: BaseSwitchRule(node),
  clock_(node.get_clock()),
  shared_data_(shared_data),
  judge_(load_param(node))
{
  if (
    running_estimator_list.count(PoseEstimatorType::ndt) == 0 ||
    running_estimator_list.count(PoseEstimatorType::gnss) == 0) {
    throw std::invalid_argument("ndt_gnss_fallback_rule needs both ndt and gnss in pose_sources");
  }

  shared_data_->ndt_output_pose.register_callback(
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr) {
      judge_.on_ndt_pose(clock_->now().seconds());
    });
  shared_data_->gnss_pose_cov.register_callback(
    [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
      judge_.on_gnss_pose(
        clock_->now().seconds(), rclcpp::Time(msg->header.stamp).seconds(), msg->pose);
    });
  shared_data_->localization_pose_cov.register_callback(
    [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
      judge_.on_localization_pose(rclcpp::Time(msg->header.stamp).seconds(), msg->pose.pose);
    });
  shared_data_->initialization_state.register_callback(
    [this](SharedData::InitializationState::ConstSharedPtr msg) {
      if (msg->state != SharedData::InitializationState::INITIALIZED) judge_.reset();
    });
}

bool NdtGnssFallbackRule::is_initialized() const
{
  return shared_data_->initialization_state()->state ==
         SharedData::InitializationState::INITIALIZED;
}

std::unordered_map<PoseEstimatorType, bool> NdtGnssFallbackRule::update()
{
  // The initial pose is given by the pose_initializer, GNSS must not interfere
  bool use_gnss = false;
  if (is_initialized()) {
    const auto last_state = judge_.state();
    const auto state = judge_.update(clock_->now().seconds());
    use_gnss = state == GnssFallbackJudge::State::GNSS;

    if (state != last_state) {
      if (state == GnssFallbackJudge::State::NDT) {
        RCLCPP_INFO_STREAM(get_logger(), judge_.reason());
      } else {
        RCLCPP_WARN_STREAM(get_logger(), judge_.reason());
      }
    }
  }

  return {
    {PoseEstimatorType::ndt, true},          {PoseEstimatorType::yabloc, true},
    {PoseEstimatorType::eagleye, true},      {PoseEstimatorType::artag, true},
    {PoseEstimatorType::lidar_marker, true}, {PoseEstimatorType::gnss, use_gnss},
  };
}

std::string NdtGnssFallbackRule::debug_string()
{
  return is_initialized() ? judge_.reason() : "localization is not initialized";
}

std::optional<BaseSwitchRule::DiagnosticStatus> NdtGnssFallbackRule::diagnostic_status()
{
  DiagnosticStatus status;
  status.name = "localization: ndt_gnss_fallback_rule";
  status.hardware_id = get_logger().get_name();
  status.message = debug_string();

  const auto add_value = [&status](const std::string & key, const std::string & value) {
    diagnostic_msgs::msg::KeyValue key_value;
    key_value.key = key;
    key_value.value = value;
    status.values.push_back(key_value);
  };

  if (!is_initialized()) {
    status.level = DiagnosticStatus::WARN;
    return status;
  }

  const bool gnss_is_used = judge_.state() == GnssFallbackJudge::State::GNSS;
  const bool is_unavailable = judge_.state() == GnssFallbackJudge::State::UNAVAILABLE;
  status.level = is_unavailable ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
  add_value("gnss_is_used", gnss_is_used ? "True" : "False");
  add_value("fallback_distance_m", std::to_string(judge_.fallback_distance()));
  return status;
}
}  // namespace autoware::pose_estimator_arbiter::switch_rule
