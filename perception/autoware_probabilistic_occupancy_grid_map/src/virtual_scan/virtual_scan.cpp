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

#include "virtual_scan.hpp"

#include <sensor_msgs/msg/point_field.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace autoware::occupancy_grid_map
{
namespace
{
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

void check_layout(const PointCloud2 & cloud)
{
  // The values are read in host byte order, and every Autoware target is little-endian.
  if (cloud.is_bigendian) {
    throw std::invalid_argument("big-endian point clouds are not supported");
  }

  const auto row_size = static_cast<std::size_t>(cloud.width) * cloud.point_step;
  const auto data_size = static_cast<std::size_t>(cloud.height) * cloud.row_step;
  if (cloud.row_step < row_size || cloud.data.size() < data_size) {
    throw std::invalid_argument("the data is shorter than width, height and the steps say");
  }
}

std::size_t find_float32_offset(const PointCloud2 & cloud, const std::string & name)
{
  for (const auto & field : cloud.fields) {
    if (field.name != name) {
      continue;
    }
    if (field.datatype != PointField::FLOAT32) {
      throw std::invalid_argument("the field '" + name + "' is not FLOAT32");
    }
    if (field.offset + sizeof(float) > cloud.point_step) {
      throw std::invalid_argument("the field '" + name + "' does not fit in point_step");
    }
    return field.offset;
  }
  throw std::invalid_argument("the field '" + name + "' is missing");
}

// The fields of a packed point are not always aligned, so a float pointer cannot be used.
float read_float32(const std::uint8_t * data)
{
  float value;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

LaserScan make_empty_scan(const PointCloud2 & cloud, const VirtualScanParams & params)
{
  LaserScan scan;
  scan.header = cloud.header;
  scan.angle_min = static_cast<float>(params.angle_min);
  scan.angle_max = static_cast<float>(params.angle_max);
  scan.angle_increment = static_cast<float>(params.angle_increment);
  scan.time_increment = 0.0f;
  scan.scan_time = static_cast<float>(params.scan_time);
  scan.range_min = static_cast<float>(params.range_min);
  scan.range_max = static_cast<float>(params.range_max);

  // The bin count is computed in float32 from the values of the message, not from the double
  // parameters. See the note on types in build_virtual_scan().
  const auto bin_count =
    static_cast<std::size_t>(std::ceil((scan.angle_max - scan.angle_min) / scan.angle_increment));
  const float no_return = params.use_inf ? std::numeric_limits<float>::infinity()
                                         : static_cast<float>(scan.range_max + params.inf_epsilon);
  scan.ranges.assign(bin_count, no_return);
  return scan;
}
}  // namespace

LaserScan build_virtual_scan(
  const PointCloud2 & cloud, const VirtualScanParams & params,
  const std::optional<Eigen::Affine3f> & cloud_to_scan)
{
  check_layout(cloud);
  const std::size_t x_offset = find_float32_offset(cloud, "x");
  const std::size_t y_offset = find_float32_offset(cloud, "y");
  const std::size_t z_offset = find_float32_offset(cloud, "z");

  LaserScan scan = make_empty_scan(cloud, params);
  const int bin_count = static_cast<int>(scan.ranges.size());

  // This scan must be equal, bit for bit, to the scan of the pointcloud_to_laserscan node that
  // this code replaces. The types below are therefore part of the behavior:
  // - the range and the angle are float32 results of the float32 overloads of hypot and atan2,
  // - the height and range limits are the double parameters,
  // - the angle limits are the float32 values of the message,
  // - the bin index is computed in double.
  for (std::size_t row = 0; row < cloud.height; ++row) {
    const std::uint8_t * point = cloud.data.data() + row * cloud.row_step;
    for (std::uint32_t column = 0; column < cloud.width; ++column, point += cloud.point_step) {
      float x = read_float32(point + x_offset);
      float y = read_float32(point + y_offset);
      float z = read_float32(point + z_offset);

      if (cloud_to_scan) {
        const Eigen::Vector3f transformed = *cloud_to_scan * Eigen::Vector3f(x, y, z);
        x = transformed.x();
        y = transformed.y();
        z = transformed.z();
      }

      // After the transform, because it can turn an infinite coordinate into NaN.
      if (std::isnan(x) || std::isnan(y) || std::isnan(z)) {
        continue;
      }
      if (z > params.max_height || z < params.min_height) {
        continue;
      }

      const float range = std::hypot(x, y);
      if (range < params.range_min || range > params.range_max) {
        continue;
      }

      const float angle = std::atan2(y, x);
      if (angle < scan.angle_min || angle > scan.angle_max) {
        continue;
      }

      const double bin = (static_cast<double>(angle) - scan.angle_min) / scan.angle_increment;
      const int index = static_cast<int>(bin);
      // A point on angle_max gives index == bin_count when the angle span is a multiple of the
      // increment.
      if (index < 0 || index >= bin_count) {
        continue;
      }

      if (range < scan.ranges[index]) {
        scan.ranges[index] = range;
      }
    }
  }

  return scan;
}

}  // namespace autoware::occupancy_grid_map
