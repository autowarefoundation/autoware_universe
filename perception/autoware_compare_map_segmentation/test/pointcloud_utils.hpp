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

#ifndef POINTCLOUD_UTILS_HPP_
#define POINTCLOUD_UTILS_HPP_

#include <autoware/point_types/point_traits.hpp>
#include <point_cloud_view/builder.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace autoware::compare_map_segmentation::test
{
inline sensor_msgs::msg::PointCloud2 create_pointcloud(
  const std::vector<point_types::PointXYZIRC> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  auto builder = point_cloud_view::builder<point_types::PointXYZIRC>(cloud);
  if (!builder) throw std::runtime_error(builder.error().message);
  if (auto result = builder->resize(points.size()); !result) {
    throw std::runtime_error(result.error().message);
  }
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (auto result = builder->set(i, points[i]); !result) {
      throw std::runtime_error(result.error().message);
    }
  }
  return cloud;
}

inline sensor_msgs::msg::PointCloud2 create_pointcloud(std::size_t count)
{
  std::vector<point_types::PointXYZIRC> points(count);
  for (std::size_t i = 0; i < count; ++i) {
    points[i].x = static_cast<float>(i) / 10.0F;
  }
  return create_pointcloud(points);
}
}  // namespace autoware::compare_map_segmentation::test

#endif  // POINTCLOUD_UTILS_HPP_
