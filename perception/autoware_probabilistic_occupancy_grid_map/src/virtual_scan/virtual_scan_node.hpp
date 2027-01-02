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

#ifndef VIRTUAL_SCAN__VIRTUAL_SCAN_NODE_HPP_
#define VIRTUAL_SCAN__VIRTUAL_SCAN_NODE_HPP_

#include "virtual_scan.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <memory>
#include <string>

namespace autoware::occupancy_grid_map
{

class VirtualScanNode : public rclcpp::Node
{
public:
  explicit VirtualScanNode(const rclcpp::NodeOptions & node_options);

private:
  void update_subscription();
  void on_pointcloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud);

  std::string target_frame_;
  double transform_tolerance_;
  VirtualScanParams scan_params_;

  // Created only if target_frame is set, because without it no transform is ever looked up.
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  // Exists only while the scan has a subscriber.
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr subscription_timer_;
};

}  // namespace autoware::occupancy_grid_map

#endif  // VIRTUAL_SCAN__VIRTUAL_SCAN_NODE_HPP_
