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

#ifndef VIRTUAL_SCAN__VIRTUAL_SCAN_HPP_
#define VIRTUAL_SCAN__VIRTUAL_SCAN_HPP_

#include <Eigen/Geometry>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <optional>

namespace autoware::occupancy_grid_map
{

struct VirtualScanParams
{
  double min_height;
  double max_height;
  double angle_min;
  double angle_max;
  double angle_increment;
  double scan_time;
  double range_min;
  double range_max;
  bool use_inf;
  double inf_epsilon;
};

/// @brief Build a scan that holds, for each angle bin, the range of the nearest point.
/// @param cloud Little-endian cloud with FLOAT32 fields x, y and z.
/// @param params Must hold angle_increment > 0 and angle_max > angle_min.
/// @param cloud_to_scan Transform applied to each point before it is binned. Without a value the
/// points are used as they are, which is not the same as an identity transform: an identity
/// transform turns -0.0 into +0.0 and moves a point on the -x axis to the other end of the scan.
/// @return Scan with the header of the cloud. The caller sets the frame if it passed a transform.
/// @throws std::invalid_argument if the layout of the cloud is not supported.
sensor_msgs::msg::LaserScan build_virtual_scan(
  const sensor_msgs::msg::PointCloud2 & cloud, const VirtualScanParams & params,
  const std::optional<Eigen::Affine3f> & cloud_to_scan = std::nullopt);

}  // namespace autoware::occupancy_grid_map

#endif  // VIRTUAL_SCAN__VIRTUAL_SCAN_HPP_
