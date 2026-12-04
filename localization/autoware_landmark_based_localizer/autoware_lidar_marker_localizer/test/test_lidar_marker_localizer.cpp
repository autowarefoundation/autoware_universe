// Copyright 2025 Autoware Foundation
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

#include "lidar_marker_localizer.hpp"
#include "marker_detector.hpp"

#include <autoware/point_types/types.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::lidar_marker_localizer
{
namespace
{
using PointT = autoware::point_types::PointXYZIRC;

constexpr std::uint8_t low_intensity = 10;
constexpr std::uint8_t high_intensity = 200;

// The marker is detected where the intensity changes low, high, high, low along the x-axis.
DetectionParam make_param()
{
  DetectionParam param{};
  param.road_surface_mode = false;
  param.resolution = 1.0;
  param.intensity_pattern = {-1, 1, 1, -1};
  param.match_intensity_difference_threshold = 10;
  param.positive_match_num_threshold = 2;
  param.negative_match_num_threshold = 2;
  param.vote_threshold_for_detect_marker = 1;
  param.max_average_intensity_threshold = 0.0;  // disabled
  param.marker_to_vehicle_offset_y = 1.0;
  param.marker_height_from_ground = 0.5;
  param.reference_ring_number = all_rings_as_reference;
  param.ring_id_min = 0;
  param.ring_id_max = 65535;  // use all rings
  return param;
}

// Rings first_ring, first_ring + 1 and first_ring + 2 at y = 2.0, 2.5 and 3.0, with one point per
// bin at x = 0, 1, ..., x_num - 1.
// The points at x = 4 and 5 have the high intensity if with_marker is true.
pcl::PointCloud<PointT> make_points(
  const int x_num, const bool with_marker, const std::uint16_t first_ring = 0)
{
  pcl::PointCloud<PointT> points;
  for (std::uint16_t ring = 0; ring < 3; ++ring) {
    for (int x = 0; x < x_num; ++x) {
      PointT point;
      point.x = static_cast<float>(x);
      point.y = 2.0F + 0.5F * static_cast<float>(ring);
      point.z = 0.0F;
      point.intensity = (with_marker && (x == 4 || x == 5)) ? high_intensity : low_intensity;
      point.channel = static_cast<std::uint16_t>(first_ring + ring);
      points.push_back(point);
    }
  }
  return points;
}

std_msgs::msg::Header make_header()
{
  std_msgs::msg::Header header;
  header.frame_id = "base_link";
  return header;
}
}  // namespace

// The pattern matches only at the window starting at bin 3 (bins 3 to 6 are low, high, high,
// low) in each of the 3 rings, so vote[3] = 3 exceeds the threshold of 1. The marker x is
// (3 + 4 / 2) * resolution + min_x = 5.0.
TEST(DetectLandmarks, DetectMarkerOnVerticalSurface)
{
  const DetectionParam param = make_param();

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  ASSERT_EQ(result.landmarks.size(), 1U);
  const auto & position = result.landmarks.front().pose.position;
  EXPECT_DOUBLE_EQ(position.x, 5.0);
  // the smallest y of the points in the bin, which is ring 0
  EXPECT_DOUBLE_EQ(position.y, 2.0);
  EXPECT_DOUBLE_EQ(position.z, 0.5);
}

TEST(DetectLandmarks, DetectMarkerOnRoadSurface)
{
  DetectionParam param = make_param();
  param.road_surface_mode = true;

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  ASSERT_EQ(result.landmarks.size(), 1U);
  const auto & position = result.landmarks.front().pose.position;
  EXPECT_DOUBLE_EQ(position.x, 5.0);
  // fixed to marker_to_vehicle_offset_y instead of the y of the points
  EXPECT_DOUBLE_EQ(position.y, 1.0);
  EXPECT_DOUBLE_EQ(position.z, 0.5);
}

TEST(DetectLandmarks, NoMarkerOnUniformIntensity)
{
  const DetectionResult result =
    detect_landmarks(make_points(10, false), make_header(), make_param());

  EXPECT_EQ(result.status, DetectionStatus::ok);
  EXPECT_TRUE(result.landmarks.empty());
}

TEST(DetectLandmarks, BinNumTooSmall)
{
  // 3 bins are fewer than the 4 elements of the intensity pattern
  const DetectionResult result =
    detect_landmarks(make_points(3, false), make_header(), make_param());

  EXPECT_EQ(result.status, DetectionStatus::bin_num_too_small);
  EXPECT_TRUE(result.landmarks.empty());
}

TEST(DetectLandmarks, NoPoints)
{
  const DetectionResult result =
    detect_landmarks(pcl::PointCloud<PointT>{}, make_header(), make_param());

  EXPECT_EQ(result.status, DetectionStatus::no_points);
  EXPECT_TRUE(result.landmarks.empty());
}

// In the road surface mode the grid of 3 rings * 1.0 m lies on the road surface, with its rows
// from y = offset + 1.5 to y = offset - 1.5 for a positive offset (rotated by roll = pi) and from
// y = offset - 1.5 to y = offset + 1.5 for a negative offset.
TEST(DetectLandmarks, RoadSurfaceGridIsCenteredOnOffset)
{
  DetectionParam param = make_param();
  param.road_surface_mode = true;

  param.marker_to_vehicle_offset_y = 1.0;
  const auto left = detect_landmarks(make_points(10, true), make_header(), param);
  const auto & left_origin = left.center_intensity_grid.info.origin;
  EXPECT_EQ(left.center_intensity_grid.info.height, 3U);
  EXPECT_DOUBLE_EQ(left_origin.position.y, 2.5);
  EXPECT_DOUBLE_EQ(left_origin.position.z, 0.5);
  EXPECT_NEAR(left_origin.orientation.x, 1.0, 1e-9);
  EXPECT_NEAR(left_origin.orientation.w, 0.0, 1e-9);

  param.marker_to_vehicle_offset_y = -1.0;
  const auto right = detect_landmarks(make_points(10, true), make_header(), param);
  const auto & right_origin = right.center_intensity_grid.info.origin;
  EXPECT_DOUBLE_EQ(right_origin.position.y, -2.5);
  EXPECT_DOUBLE_EQ(right_origin.position.z, 0.5);
  EXPECT_NEAR(right_origin.orientation.x, 0.0, 1e-9);
  EXPECT_NEAR(right_origin.orientation.w, 1.0, 1e-9);
}

// The default ring range [0, 65535] uses all the rings.
TEST(DetectLandmarks, UseAllRingsByDefault)
{
  const DetectionResult result =
    detect_landmarks(make_points(10, true, 2), make_header(), make_param());

  EXPECT_EQ(result.status, DetectionStatus::ok);
  EXPECT_EQ(result.ring_num_with_points, 3U);
  EXPECT_EQ(result.center_intensity_grid.info.height, 3U);
  ASSERT_EQ(result.landmarks.size(), 1U);
}

// The configured range [1, 2] excludes ring 0, so the marker y is the y of ring 1.
TEST(DetectLandmarks, SkipRingsOutsideConfiguredRange)
{
  DetectionParam param = make_param();
  param.ring_id_min = 1;
  param.ring_id_max = 2;

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  EXPECT_EQ(result.ring_num_with_points, 2U);
  EXPECT_EQ(result.center_intensity_grid.info.height, 2U);
  ASSERT_EQ(result.landmarks.size(), 1U);
  EXPECT_DOUBLE_EQ(result.landmarks.front().pose.position.y, 2.5);
}

// The configured range [0, 10] is wider than the rings of the points [2, 4], so it is narrowed to
// [2, 4]. Every ring is then put on its own row of the grid.
TEST(DetectLandmarks, NarrowConfiguredRangeToActualRings)
{
  DetectionParam param = make_param();
  param.ring_id_min = 0;
  param.ring_id_max = 10;

  const DetectionResult result = detect_landmarks(make_points(10, true, 2), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  const auto & grid = result.center_intensity_grid;
  ASSERT_EQ(grid.info.height, 3U);
  ASSERT_EQ(result.landmarks.size(), 1U);
  // the matched window starts at bin 3, so its center is bin 3 + intensity_pattern.size() / 2 = 5
  for (std::uint32_t row = 0; row < grid.info.height; ++row) {
    EXPECT_NE(grid.data.at(row * grid.info.width + 5), -1) << "row " << row;
  }
}

// The points are on rings 0, 1, 2, 4, 5 and 6, so the row of ring 3 in the grid is left empty.
TEST(DetectLandmarks, EmptyRowForRingWithoutPoint)
{
  DetectionParam param = make_param();
  param.ring_id_min = 0;
  param.ring_id_max = 10;
  pcl::PointCloud<PointT> points = make_points(10, true);
  points += make_points(10, true, 4);

  const DetectionResult result = detect_landmarks(points, make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  EXPECT_EQ(result.ring_num_with_points, 6U);
  const auto & grid = result.center_intensity_grid;
  ASSERT_EQ(grid.info.height, 7U);
  ASSERT_EQ(result.landmarks.size(), 1U);
  for (std::uint32_t row = 0; row < grid.info.height; ++row) {
    if (row == 3) {
      EXPECT_EQ(grid.data.at(row * grid.info.width + 5), -1);
    } else {
      EXPECT_NE(grid.data.at(row * grid.info.width + 5), -1) << "row " << row;
    }
  }
}

// The rings of the points [0, 2] and the configured range [5, 6] do not overlap.
TEST(DetectLandmarks, NoPointsInConfiguredRange)
{
  DetectionParam param = make_param();
  param.ring_id_min = 5;
  param.ring_id_max = 6;

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::no_points_in_ring_range);
  EXPECT_TRUE(result.landmarks.empty());
}

// The rings of the points [0, 2] and [10, 12] surround the configured range [4, 6].
TEST(DetectLandmarks, NoPointsInConfiguredRangeBetweenRings)
{
  DetectionParam param = make_param();
  param.ring_id_min = 4;
  param.ring_id_max = 6;
  pcl::PointCloud<PointT> points = make_points(10, true);
  points += make_points(10, true, 10);

  const DetectionResult result = detect_landmarks(points, make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::no_points_in_ring_range);
  EXPECT_TRUE(result.landmarks.empty());
}

// The reference ring 5 is not in the point cloud, so the y of the marker is unknown.
TEST(DetectLandmarks, NoMarkerWithoutReferenceRing)
{
  DetectionParam param = make_param();
  param.reference_ring_number = 5;

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  EXPECT_TRUE(result.landmarks.empty());
  EXPECT_GT(result.skipped_marker_num_without_reference_ring, 0U);
}

// The reference ring 0 is excluded by the configured range [1, 2].
TEST(DetectLandmarks, NoMarkerWithReferenceRingOutsideConfiguredRange)
{
  DetectionParam param = make_param();
  param.reference_ring_number = 0;
  param.ring_id_min = 1;
  param.ring_id_max = 2;

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  EXPECT_TRUE(result.landmarks.empty());
  EXPECT_GT(result.skipped_marker_num_without_reference_ring, 0U);
}

// In the road surface mode the y of the marker does not depend on the reference ring.
TEST(DetectLandmarks, DetectMarkerOnRoadSurfaceWithoutReferenceRing)
{
  DetectionParam param = make_param();
  param.road_surface_mode = true;
  param.reference_ring_number = 5;

  const DetectionResult result = detect_landmarks(make_points(10, true), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  ASSERT_EQ(result.landmarks.size(), 1U);
  EXPECT_DOUBLE_EQ(result.landmarks.front().pose.position.y, 1.0);
  EXPECT_EQ(result.skipped_marker_num_without_reference_ring, 0U);
}

namespace
{
// Rings 0, 1 and 2 at y = 2.0, 2.5 and 3.0, with one point per bin at x = 0, 1, ... and the
// given intensities along the x-axis.
pcl::PointCloud<PointT> make_points_with_intensities(const std::vector<std::uint8_t> & intensities)
{
  pcl::PointCloud<PointT> points;
  for (std::uint16_t ring = 0; ring < 3; ++ring) {
    for (size_t x = 0; x < intensities.size(); ++x) {
      PointT point;
      point.x = static_cast<float>(x);
      point.y = 2.0F + 0.5F * static_cast<float>(ring);
      point.z = 0.0F;
      point.intensity = intensities[x];
      point.channel = ring;
      points.push_back(point);
    }
  }
  return points;
}

// A marker on a dark surface at bins 0 to 3 (average 105) and a pattern of the same shape on a
// bright surface facing the LiDAR at bins 8 to 11 (average 200).
// Both match the pattern since only the relative intensity in the window is compared.
pcl::PointCloud<PointT> make_points_with_marker_and_bright_surface()
{
  return make_points_with_intensities(
    {10, 200, 200, 10, 10, 10, 10, 10, 150, 250, 250, 150, 150, 150, 150, 150});
}
}  // namespace

// Without the average intensity check, the pattern on the bright surface is also detected.
TEST(DetectLandmarks, DetectPatternOnBrightSurfaceWithoutAverageIntensityCheck)
{
  const DetectionResult result =
    detect_landmarks(make_points_with_marker_and_bright_surface(), make_header(), make_param());

  EXPECT_EQ(result.status, DetectionStatus::ok);
  ASSERT_EQ(result.landmarks.size(), 2U);
  EXPECT_DOUBLE_EQ(result.landmarks[0].pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(result.landmarks[1].pose.position.x, 10.0);
  EXPECT_EQ(result.skipped_window_num_by_high_average_intensity, 0U);
}

// The average intensity check rejects only the pattern on the bright surface.
TEST(DetectLandmarks, RejectPatternOnBrightSurfaceByAverageIntensity)
{
  DetectionParam param = make_param();
  param.max_average_intensity_threshold = 150.0;

  const DetectionResult result =
    detect_landmarks(make_points_with_marker_and_bright_surface(), make_header(), param);

  EXPECT_EQ(result.status, DetectionStatus::ok);
  ASSERT_EQ(result.landmarks.size(), 1U);
  EXPECT_DOUBLE_EQ(result.landmarks.front().pose.position.x, 2.0);
  EXPECT_GT(result.skipped_window_num_by_high_average_intensity, 0U);
}

// The window of the marker in make_points(10, true) has the average intensity
// (10 + 200 + 200 + 10) / 4 = 105, which is rejected by the threshold of 105 but not by 106.
TEST(DetectLandmarks, RejectWindowWithAverageIntensityEqualToThreshold)
{
  DetectionParam param = make_param();

  param.max_average_intensity_threshold = 105.0;
  const DetectionResult rejected = detect_landmarks(make_points(10, true), make_header(), param);
  EXPECT_EQ(rejected.status, DetectionStatus::ok);
  EXPECT_TRUE(rejected.landmarks.empty());
  EXPECT_GT(rejected.skipped_window_num_by_high_average_intensity, 0U);

  param.max_average_intensity_threshold = 106.0;
  const DetectionResult detected = detect_landmarks(make_points(10, true), make_header(), param);
  EXPECT_EQ(detected.status, DetectionStatus::ok);
  ASSERT_EQ(detected.landmarks.size(), 1U);
  EXPECT_DOUBLE_EQ(detected.landmarks.front().pose.position.x, 5.0);
  EXPECT_EQ(detected.skipped_window_num_by_high_average_intensity, 0U);
}

namespace
{
rclcpp::NodeOptions make_node_options(
  const int64_t ring_id_min, const int64_t ring_id_max, const int64_t reference_ring_number)
{
  rclcpp::NodeOptions node_options;
  node_options.parameter_overrides(
    {{"enable_read_all_target_ids", false},
     {"target_ids", std::vector<std::string>{}},
     {"queue_size_for_output_pose", 1},
     {"marker_name", std::string("")},
     {"road_surface_mode", false},
     {"resolution", 1.0},
     {"intensity_pattern", std::vector<int64_t>{}},
     {"match_intensity_difference_threshold", 1},
     {"positive_match_num_threshold", 1},
     {"negative_match_num_threshold", 1},
     {"vote_threshold_for_detect_marker", 1},
     {"max_average_intensity_threshold", 0.0},
     {"marker_to_vehicle_offset_y", 0.0},
     {"marker_height_from_ground", 0.0},
     {"reference_ring_number", reference_ring_number},
     {"self_pose_timeout_sec", 1.0},
     {"self_pose_distance_tolerance_m", 1.0},
     {"limit_distance_from_self_pose_to_nearest_marker", 1.0},
     {"limit_distance_from_self_pose_to_nearest_marker_y", 1.0},
     {"limit_distance_from_self_pose_to_marker_x", 1.0},
     {"limit_distance_from_self_pose_to_marker_y", 1.0},
     {"base_covariance", std::vector<double>(36, 0.0)},
     {"ring_id_min", ring_id_min},
     {"ring_id_max", ring_id_max},
     {"enable_save_log", false},
     {"save_file_directory_path", std::string("")},
     {"save_file_name", std::string("")},
     {"save_frame_id", std::string("")},
     {"radius_for_extracting_marker_pointcloud", 1.0},
     {"queue_size_for_debug_pub_msg", 1}});
  return node_options;
}
}  // namespace

// The node declares all the parameters, including road_surface_mode.
TEST(LidarMarkerLocalizer, Initialization)
{
  std::shared_ptr<LidarMarkerLocalizer> localizer;
  ASSERT_NO_THROW(
    localizer = std::make_shared<LidarMarkerLocalizer>(make_node_options(0, 65535, -1)));
  EXPECT_FALSE(localizer->get_parameter("road_surface_mode").as_bool());
}

// The reference ring must be in the configured ring range unless all the rings are used.
TEST(LidarMarkerLocalizer, RejectReferenceRingOutsideConfiguredRange)
{
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(1, 2, 0)), std::invalid_argument);
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(1, 2, 3)), std::invalid_argument);
  // -1 uses all the rings
  EXPECT_NO_THROW(std::make_shared<LidarMarkerLocalizer>(make_node_options(1, 2, -1)));
  // the default [0, 65535] uses all the rings
  EXPECT_NO_THROW(std::make_shared<LidarMarkerLocalizer>(make_node_options(0, 65535, 5)));
  // negative values other than -1 are not ring IDs
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(0, 65535, -2)), std::invalid_argument);
}

// 255 meant all the rings before -1 did, so it is rejected instead of being used as the ring 255.
TEST(LidarMarkerLocalizer, RejectOldAllRingsValue)
{
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(0, 65535, 255)),
    std::invalid_argument);
}

// Each ring votes at most once for a bin, so the configured range must have more rings than
// vote_threshold_for_detect_marker (1 in make_node_options).
TEST(LidarMarkerLocalizer, RejectRingRangeNotMoreThanVoteThreshold)
{
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(1, 1, 1)), std::invalid_argument);
  EXPECT_NO_THROW(std::make_shared<LidarMarkerLocalizer>(make_node_options(1, 2, 1)));
}

TEST(LidarMarkerLocalizer, RejectRingIdMinGreaterThanMax)
{
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(128, 0, -1)), std::invalid_argument);
}

// The ring IDs are uint16_t.
TEST(LidarMarkerLocalizer, RejectRingIdOutOfRange)
{
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(70000, 70010, -1)),
    std::invalid_argument);
  EXPECT_THROW(
    std::make_shared<LidarMarkerLocalizer>(make_node_options(-1, 10, -1)), std::invalid_argument);
  EXPECT_NO_THROW(std::make_shared<LidarMarkerLocalizer>(make_node_options(0, 65535, -1)));
}

namespace
{
geometry_msgs::msg::Pose make_pose(const double x, const double y, const double yaw)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.z = std::sin(yaw / 2.0);
  pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}
}  // namespace

// With yaw 0, x and y on base_link are x and y on map.
TEST(CheckCorrection, YawZero)
{
  const auto result =
    check_correction(make_pose(10.0, 20.0, 0.0), make_pose(14.0, 17.0, 0.0), 5.0, 3.5);
  EXPECT_DOUBLE_EQ(result.distance, 5.0);
  EXPECT_NEAR(result.distance_x, 4.0, 1e-9);
  EXPECT_NEAR(result.distance_y, 3.0, 1e-9);
  EXPECT_TRUE(result.is_within_limit);
}

// The correction on map is rotated into base_link by the yaw of the self pose.
TEST(CheckCorrection, RotatedByYaw)
{
  // heading +y on map: +x on map is -y (right) on base_link, +y on map is +x (front) on base_link
  const auto self_pose = make_pose(0.0, 0.0, M_PI / 2.0);
  const auto lateral = check_correction(self_pose, make_pose(3.0, 0.0, 0.0), 5.0, 3.5);
  EXPECT_NEAR(lateral.distance_x, 0.0, 1e-9);
  EXPECT_NEAR(lateral.distance_y, 3.0, 1e-9);
  EXPECT_TRUE(lateral.is_within_limit);

  const auto longitudinal = check_correction(self_pose, make_pose(0.0, -4.5, 0.0), 5.0, 3.5);
  EXPECT_NEAR(longitudinal.distance_x, 4.5, 1e-9);
  EXPECT_NEAR(longitudinal.distance_y, 0.0, 1e-9);
  EXPECT_TRUE(longitudinal.is_within_limit);

  // yaw 45 deg: (1, 1) on map is (sqrt(2), 0) on base_link
  const auto diagonal =
    check_correction(make_pose(0.0, 0.0, M_PI / 4.0), make_pose(1.0, 1.0, 0.0), 5.0, 3.5);
  EXPECT_NEAR(diagonal.distance_x, std::sqrt(2.0), 1e-9);
  EXPECT_NEAR(diagonal.distance_y, 0.0, 1e-9);
}

// The pose is rejected if either the longitudinal or the lateral correction is not less than its
// limit, even if the norm is less than the other limit.
TEST(CheckCorrection, RejectOutsideLimit)
{
  const auto self_pose = make_pose(0.0, 0.0, M_PI / 2.0);
  // 4 m lateral, more than 3.5 m
  EXPECT_FALSE(check_correction(self_pose, make_pose(4.0, 0.0, 0.0), 5.0, 3.5).is_within_limit);
  // 6 m longitudinal, more than 5 m
  EXPECT_FALSE(check_correction(self_pose, make_pose(0.0, 6.0, 0.0), 5.0, 3.5).is_within_limit);
  // equal to the limit
  EXPECT_FALSE(
    check_correction(make_pose(0.0, 0.0, 0.0), make_pose(5.0, 0.0, 0.0), 5.0, 3.5).is_within_limit);
  // the false positives far from the markers (about 89 m)
  EXPECT_FALSE(check_correction(self_pose, make_pose(60.0, 66.0, 0.0), 5.0, 3.5).is_within_limit);
}

}  // namespace autoware::lidar_marker_localizer

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
