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

#include "autoware/pointcloud_preprocessor/utility/point_cloud.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cstring>
#include <string>

namespace autoware::pointcloud_preprocessor::utils
{
sensor_msgs::msg::PointCloud2 copy_points(
  const sensor_msgs::msg::PointCloud2 & input, const pcl::Indices & indices)
{
  sensor_msgs::msg::PointCloud2 output;
  output.header = input.header;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.height = 1;
  output.width = static_cast<uint32_t>(indices.size());
  output.row_step = output.width * output.point_step;
  output.is_dense = input.is_dense;
  output.data.resize(output.row_step);
  for (size_t i = 0; i < indices.size(); ++i) {
    const auto index = static_cast<size_t>(indices[i]);
    std::memcpy(
      &output.data[i * input.point_step], &input.data[index * input.point_step], input.point_step);
  }
  return output;
}

sensor_msgs::msg::PointCloud2 transform_points(
  const sensor_msgs::msg::PointCloud2 & input, const TransformInfo & transform_info,
  const std::string & target_frame)
{
  auto output = input;
  if (!transform_info.need_transform) {
    return output;
  }
  output.header.frame_id = target_frame;
  sensor_msgs::PointCloud2Iterator<float> x(output, "x");
  sensor_msgs::PointCloud2Iterator<float> y(output, "y");
  sensor_msgs::PointCloud2Iterator<float> z(output, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    const Eigen::Vector4f point = transform_info.eigen_transform * Eigen::Vector4f(*x, *y, *z, 1);
    *x = point.x();
    *y = point.y();
    *z = point.z();
  }
  return output;
}
}  // namespace autoware::pointcloud_preprocessor::utils
