// Copyright 2023 TIER IV, Inc.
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

#ifndef AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_HPP_
#define AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_HPP_

#include "autoware/probabilistic_occupancy_grid_map/cost_value/cost_value.hpp"

#ifdef USE_CUDA
#include "autoware/probabilistic_occupancy_grid_map/utils/cuda_pointcloud.hpp"
#include "autoware/probabilistic_occupancy_grid_map/utils/utils_kernel.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#endif

#include <builtin_interfaces/msg/time.hpp>
#include <pcl_ros/transforms.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer_interface.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace autoware::occupancy_grid_map
{
namespace utils
{

bool transformPointcloud(
  const sensor_msgs::msg::PointCloud2 & input, const tf2_ros::BufferInterface & tf2,
  const std::string & target_frame, sensor_msgs::msg::PointCloud2 & output);

#ifdef USE_CUDA
bool transformPointcloudAsync(
  CudaPointCloud2 & input, const tf2_ros::BufferInterface & tf2, const std::string & target_frame,
  autoware::cuda_utils::CudaUniquePtr<Eigen::Matrix3f> & device_rotation,
  autoware::cuda_utils::CudaUniquePtr<Eigen::Vector3f> & device_translation);
#endif

Eigen::Matrix4f getTransformMatrix(const geometry_msgs::msg::Pose & pose);

bool cropPointcloudByHeight(
  const sensor_msgs::msg::PointCloud2 & input, const tf2_ros::BufferInterface & tf2,
  const std::string & target_frame, const float min_height, const float max_height,
  sensor_msgs::msg::PointCloud2 & output);

// get pose from tf2
geometry_msgs::msg::Pose getPose(
  const std_msgs::msg::Header & source_header, const tf2_ros::BufferInterface & tf2,
  const std::string & target_frame);

geometry_msgs::msg::Pose getPose(
  const builtin_interfaces::msg::Time & stamp, const tf2_ros::BufferInterface & tf2,
  const std::string & source_frame, const std::string & target_frame);

// get inverted pose
geometry_msgs::msg::Pose getInversePose(const geometry_msgs::msg::Pose & pose);

// Declare a parameter that has no default, through the node parameters interface rather than the
// node itself, so that initRosParam() works with any node type that exposes the interface.
template <typename T>
T declareParameter(
  rclcpp::node_interfaces::NodeParametersInterface & parameters, const std::string & name)
{
  const rclcpp::ParameterValue value{T{}};
  return parameters
    .declare_parameter(name, value.get_type(), rcl_interfaces::msg::ParameterDescriptor{}, false)
    .get<T>();
}

}  // namespace utils
}  // namespace autoware::occupancy_grid_map

#endif  // AUTOWARE__PROBABILISTIC_OCCUPANCY_GRID_MAP__UTILS__UTILS_HPP_
