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

#include "autoware/pointcloud_preprocessor/transform_info.hpp"

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/types.h>

#include <string>

namespace autoware::pointcloud_preprocessor::utils
{
/** \brief Copy the points at the given indices of the input, with all their fields.
 * The output is unorganized and has the fields, point step and header of the input.
 */
sensor_msgs::msg::PointCloud2 copy_points(
  const sensor_msgs::msg::PointCloud2 & input, const pcl::Indices & indices);

/** \brief Copy the input with x, y and z transformed by transform_info, in target_frame.
 * The other fields are copied as they are. If transform_info.need_transform is false, the copy is
 * the input as it is, in the frame of the input. x, y and z must be FLOAT32.
 * A filter on the new FilterBase API can pass the copy to code that expects the input already in
 * input_frame, as the old API gave it.
 */
sensor_msgs::msg::PointCloud2 transform_points(
  const sensor_msgs::msg::PointCloud2 & input, const TransformInfo & transform_info,
  const std::string & target_frame);
}  // namespace autoware::pointcloud_preprocessor::utils

#endif  // AUTOWARE__POINTCLOUD_PREPROCESSOR__UTILITY__POINT_CLOUD_HPP_
