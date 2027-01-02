// Copyright 2026 The Autoware Contributors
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

#include "virtual_scan_node.hpp"

#include <tf2/exceptions.hpp>

#include <geometry_msgs/msg/transform.hpp>

#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace autoware::occupancy_grid_map
{
namespace
{
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;

constexpr std::chrono::milliseconds subscription_check_period{100};
constexpr int log_throttle_ms = 5000;

// tf2_sensor_msgs builds the transform of a point cloud in float32 in this way. A transform that
// is built in double and cast afterwards gives slightly different points.
Eigen::Affine3f to_float_transform(const geometry_msgs::msg::Transform & transform)
{
  const Eigen::Translation3f translation(
    static_cast<float>(transform.translation.x), static_cast<float>(transform.translation.y),
    static_cast<float>(transform.translation.z));
  const Eigen::Quaternionf rotation(
    static_cast<float>(transform.rotation.w), static_cast<float>(transform.rotation.x),
    static_cast<float>(transform.rotation.y), static_cast<float>(transform.rotation.z));
  return translation * rotation;
}
}  // namespace

VirtualScanNode::VirtualScanNode(const rclcpp::NodeOptions & node_options)
: Node("virtual_scan_node", node_options)
{
  target_frame_ = declare_parameter<std::string>("target_frame");
  transform_tolerance_ = declare_parameter<double>("transform_tolerance");
  scan_params_.min_height = declare_parameter<double>("min_height");
  scan_params_.max_height = declare_parameter<double>("max_height");
  scan_params_.angle_min = declare_parameter<double>("angle_min");
  scan_params_.angle_max = declare_parameter<double>("angle_max");
  scan_params_.angle_increment = declare_parameter<double>("angle_increment");
  scan_params_.scan_time = declare_parameter<double>("scan_time");
  scan_params_.range_min = declare_parameter<double>("range_min");
  scan_params_.range_max = declare_parameter<double>("range_max");
  scan_params_.use_inf = declare_parameter<bool>("use_inf");
  scan_params_.inf_epsilon = declare_parameter<double>("inf_epsilon");

  // The bin count is the angle span divided by the increment, so these values must give a
  // positive and finite count.
  if (!(scan_params_.angle_increment > 0.0) || !(scan_params_.angle_max > scan_params_.angle_min)) {
    throw std::invalid_argument(
      "angle_increment must be positive and angle_max must be larger than angle_min");
  }

  if (!target_frame_.empty()) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  }

  scan_pub_ = create_publisher<LaserScan>("~/output/laserscan", rclcpp::SensorDataQoS{});

  // A wall timer, so that the check also runs while the simulation time is paused.
  subscription_timer_ =
    create_wall_timer(subscription_check_period, [this]() { update_subscription(); });
}

// The timer and the subscription are in the default callback group, which is mutually exclusive.
// The subscription is therefore never destroyed while its callback runs.
void VirtualScanNode::update_subscription()
{
  const bool has_subscriber =
    scan_pub_->get_subscription_count() + scan_pub_->get_intra_process_subscription_count() > 0;

  if (has_subscriber && !cloud_sub_) {
    cloud_sub_ = create_subscription<PointCloud2>(
      "~/input/pointcloud", rclcpp::SensorDataQoS{}.keep_last(1),
      [this](const PointCloud2::ConstSharedPtr & cloud) { on_pointcloud(cloud); });
  } else if (!has_subscriber && cloud_sub_) {
    cloud_sub_.reset();
  }
}

void VirtualScanNode::on_pointcloud(const PointCloud2::ConstSharedPtr & cloud)
{
  std::optional<Eigen::Affine3f> cloud_to_scan;
  if (!target_frame_.empty() && cloud->header.frame_id != target_frame_) {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        target_frame_, cloud->header.frame_id, rclcpp::Time(cloud->header.stamp),
        rclcpp::Duration::from_seconds(transform_tolerance_));
      cloud_to_scan = to_float_transform(transform.transform);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), log_throttle_ms, "Dropped a point cloud: %s", e.what());
      return;
    }
  }

  auto scan = std::make_unique<LaserScan>();
  try {
    *scan = build_virtual_scan(*cloud, scan_params_, cloud_to_scan);
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms, "Skipped a point cloud: %s", e.what());
    return;
  }
  if (!target_frame_.empty()) {
    scan->header.frame_id = target_frame_;
  }
  scan_pub_->publish(std::move(scan));
}

}  // namespace autoware::occupancy_grid_map

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::occupancy_grid_map::VirtualScanNode)
