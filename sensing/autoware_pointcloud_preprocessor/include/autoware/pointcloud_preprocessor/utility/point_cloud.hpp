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

#ifndef AUTOWARE__POINTCLOUD_PREPROCESSOR__UTILITY__POINT_CLOUD_HPP_
#define AUTOWARE__POINTCLOUD_PREPROCESSOR__UTILITY__POINT_CLOUD_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/types.h>

namespace autoware::pointcloud_preprocessor::utils
{
/** \brief Copy the points at the given indices of the input, with all their fields.
 *
 * The output keeps the fields, the point step, the endianness and the header of the input, so a
 * filter that only selects points does not drop fields such as intensity or channel.
 * An index is the position of a point in the input in row-major order, as in a `pcl::PointCloud`
 * made from the input with `pcl::fromROSMsg()`. The output is unorganized (height 1), and its
 * points are in the order of the indices.
 * \param input the point cloud to copy from
 * \param indices the indices of the points to copy, each in [0, width * height)
 * \param output the copied points
 */
void copy_points(
  const sensor_msgs::msg::PointCloud2 & input, const pcl::Indices & indices,
  sensor_msgs::msg::PointCloud2 & output);
}  // namespace autoware::pointcloud_preprocessor::utils

#endif  // AUTOWARE__POINTCLOUD_PREPROCESSOR__UTILITY__POINT_CLOUD_HPP_
