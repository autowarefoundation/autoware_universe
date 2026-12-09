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

#include <cstddef>
#include <cstring>

namespace autoware::pointcloud_preprocessor::utils
{
void copy_points(
  const sensor_msgs::msg::PointCloud2 & input, const pcl::Indices & indices,
  sensor_msgs::msg::PointCloud2 & output)
{
  output.header = input.header;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.height = 1;
  output.width = static_cast<uint32_t>(indices.size());
  output.row_step = output.width * output.point_step;
  output.is_dense = input.is_dense;
  output.data.resize(static_cast<std::size_t>(output.row_step));

  // Organized inputs can pad their rows, so a point is found by its row and column.
  const auto width = static_cast<std::size_t>(input.width);
  const auto point_step = static_cast<std::size_t>(input.point_step);
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const auto index = static_cast<std::size_t>(indices[i]);
    const std::size_t offset = (index / width) * input.row_step + (index % width) * point_step;
    std::memcpy(&output.data[i * point_step], &input.data[offset], point_step);
  }
}
}  // namespace autoware::pointcloud_preprocessor::utils
