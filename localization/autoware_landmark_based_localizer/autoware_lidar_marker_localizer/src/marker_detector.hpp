// Copyright 2026 Autoware Foundation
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

#ifndef MARKER_DETECTOR_HPP_
#define MARKER_DETECTOR_HPP_

#include <autoware/landmark_manager/landmark_manager.hpp>
#include <autoware/point_types/types.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/header.hpp>

#include <pcl/point_cloud.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::lidar_marker_localizer
{

// reference_ring_number to use all the rings in [ring_id_min, ring_id_max] as the reference ring.
// It is out of the range of the ring IDs (uint16_t), so it never matches an actual ring.
constexpr int64_t all_rings_as_reference = -1;

struct DetectionParam
{
  bool road_surface_mode;
  double resolution;
  std::vector<int64_t> intensity_pattern;
  int64_t match_intensity_difference_threshold;
  int64_t positive_match_num_threshold;
  int64_t negative_match_num_threshold;
  int64_t vote_threshold_for_detect_marker;
  // the pattern is not matched in a window whose average intensity is not less than this, to reject
  // surfaces directly facing the LiDAR. 0.0 disables the check.
  double max_average_intensity_threshold;
  double marker_to_vehicle_offset_y;
  double marker_height_from_ground;
  // ring ID whose points give the y of a marker on a vertical surface, or all_rings_as_reference
  int64_t reference_ring_number;
  // only the rings in [ring_id_min, ring_id_max] are used for the detection
  int64_t ring_id_min;
  int64_t ring_id_max;
};

enum class DetectionStatus { ok, no_points, no_points_in_ring_range, bin_num_too_small };

struct DetectionResult
{
  DetectionStatus status{DetectionStatus::ok};
  // number of the rings with points used for the detection. A marker needs votes from more rings
  // than vote_threshold_for_detect_marker.
  size_t ring_num_with_points{0};
  // number of the markers on a vertical surface skipped because the reference ring has no point in
  // the bin, so their y is unknown
  size_t skipped_marker_num_without_reference_ring{0};
  // number of the windows of the intensity pattern, summed over the rings, not matched because
  // their average intensity is not less than max_average_intensity_threshold
  size_t skipped_window_num_by_high_average_intensity{0};
  // the largest vote (the number of the rings matched with the pattern at the same bin) among the
  // bins checked for the detection, and the x of the bin on base_link, computed in the same way as
  // the marker x. A marker is detected where the vote is more than
  // vote_threshold_for_detect_marker.
  int max_vote{0};
  double max_vote_x{0.0};
  // poses of the detected markers on base_link
  std::vector<landmark_manager::Landmark> landmarks;

  // for debug
  nav_msgs::msg::OccupancyGrid center_intensity_grid;
  nav_msgs::msg::OccupancyGrid positive_grid;
  nav_msgs::msg::OccupancyGrid negative_grid;
  nav_msgs::msg::OccupancyGrid matched_grid;
  nav_msgs::msg::OccupancyGrid vote_grid;
};

// Helper functions to get ring/channel ID from different point types
inline uint16_t get_ring_id(const autoware::point_types::PointXYZIRC & point)
{
  return point.channel;
}

inline uint16_t get_ring_id(const autoware::point_types::PointXYZIRADRT & point)
{
  return point.ring;
}

// Detect markers by matching the intensity of each ring along the x-axis of base_link with
// param.intensity_pattern. The points are assumed to be on base_link.
// Instantiated for autoware::point_types::PointXYZIRC and PointXYZIRADRT.
template <typename PointT>
DetectionResult detect_landmarks(
  const pcl::PointCloud<PointT> & points, const std_msgs::msg::Header & header,
  const DetectionParam & param);

}  // namespace autoware::lidar_marker_localizer

#endif  // MARKER_DETECTOR_HPP_
