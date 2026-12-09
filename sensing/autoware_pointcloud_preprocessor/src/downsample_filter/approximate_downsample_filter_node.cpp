// Copyright 2024 TIER IV, Inc. All rights reserved.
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
//
/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2009, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * $Id: voxel_grid.cpp 35876 2011-02-09 01:04:36Z rusu $
 *
 */

#include "autoware/pointcloud_preprocessor/downsample_filter/approximate_downsample_filter_node.hpp"

#include "autoware/pointcloud_preprocessor/utility/point_cloud.hpp"

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/segment_differences.h>

#include <vector>

namespace autoware::pointcloud_preprocessor
{
ApproximateDownsampleFilterComponent::ApproximateDownsampleFilterComponent(
  const rclcpp::NodeOptions & options)
: Filter("ApproximateDownsampleFilter", options)
{
  {
    voxel_size_x_ = declare_parameter<float>("voxel_size_x");
    voxel_size_y_ = declare_parameter<float>("voxel_size_y");
    voxel_size_z_ = declare_parameter<float>("voxel_size_z");
  }

  using std::placeholders::_1;
  set_param_res_ = this->add_on_set_parameters_callback(
    std::bind(&ApproximateDownsampleFilterComponent::param_callback, this, _1));
}

void ApproximateDownsampleFilterComponent::filter(
  const PointCloud2ConstPtr & input, const IndicesPtr & indices, PointCloud2 & output)
{
  std::scoped_lock lock(mutex_);
  if (indices) {
    RCLCPP_WARN(get_logger(), "Indices are not supported and will be ignored");
  }
  pcl::PointCloud<pcl::PointXYZ> xyz_input;
  pcl::fromROSMsg(*input, xyz_input);

  // The filter outputs input points, not their indices, so each point carries its index in the
  // label. The label is not used to choose the point.
  pcl::PointCloud<pcl::PointXYZL>::Ptr pcl_input(new pcl::PointCloud<pcl::PointXYZL>);
  pcl_input->points.resize(xyz_input.points.size());
  for (size_t i = 0; i < xyz_input.points.size(); ++i) {
    const auto & p = xyz_input.points[i];
    pcl_input->points[i].x = p.x;
    pcl_input->points[i].y = p.y;
    pcl_input->points[i].z = p.z;
    pcl_input->points[i].label = static_cast<std::uint32_t>(i);
  }
  pcl_input->width = static_cast<std::uint32_t>(pcl_input->points.size());
  pcl_input->height = 1;

  pcl::PointCloud<pcl::PointXYZL> pcl_output;
  pcl::VoxelGridNearestCentroid<pcl::PointXYZL> filter;
  filter.setInputCloud(pcl_input);
  filter.setLeafSize(voxel_size_x_, voxel_size_y_, voxel_size_z_);
  filter.filter(pcl_output);

  pcl::Indices kept_indices;
  kept_indices.reserve(pcl_output.points.size());
  for (const auto & p : pcl_output.points) {
    kept_indices.push_back(static_cast<pcl::index_t>(p.label));
  }
  utils::copy_points(*input, kept_indices, output);
}

rcl_interfaces::msg::SetParametersResult ApproximateDownsampleFilterComponent::param_callback(
  const std::vector<rclcpp::Parameter> & p)
{
  std::scoped_lock lock(mutex_);

  if (get_param(p, "voxel_size_x", voxel_size_x_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new voxel_size_x to: %f.", voxel_size_x_);
  }

  if (get_param(p, "voxel_size_y", voxel_size_y_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new voxel_size_y to: %f.", voxel_size_y_);
  }

  if (get_param(p, "voxel_size_z", voxel_size_z_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new voxel_size_z to: %f.", voxel_size_z_);
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

}  // namespace autoware::pointcloud_preprocessor

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(
  autoware::pointcloud_preprocessor::ApproximateDownsampleFilterComponent)
