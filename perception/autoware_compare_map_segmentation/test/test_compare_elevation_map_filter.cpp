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

#include "../src/compare_elevation_map_filter/node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/point_types/types.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <point_cloud_msg_wrapper/point_cloud_msg_wrapper.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

using autoware::compare_map_segmentation::CompareElevationMapFilterComponent;
using autoware::point_types::PointXYZIRC;
using autoware::point_types::PointXYZIRCGenerator;
using point_cloud_msg_wrapper::PointCloud2Modifier;
using sensor_msgs::msg::PointCloud2;

// Exposes the protected filter().
class CompareElevationMapFilterComponentPublic : public CompareElevationMapFilterComponent
{
public:
  using CompareElevationMapFilterComponent::CompareElevationMapFilterComponent;
  using CompareElevationMapFilterComponent::filter;
};

TEST(CompareElevationMapFilterComponentTest, KeepsTheInputFieldsOfTheKeptPoints)
{
  rclcpp::init(0, nullptr);
  auto node_options = rclcpp::NodeOptions{};
  node_options.arguments(
    {"--ros-args", "--params-file",
     ament_index_cpp::get_package_share_directory("autoware_compare_map_segmentation") +
       "/config/compare_elevation_map_filter.param.yaml"});
  auto node = std::make_shared<CompareElevationMapFilterComponentPublic>(node_options);

  // A flat map at height 0 over [-5, 5] x [-5, 5], with one higher cell far from the points so
  // that its minimum and maximum heights differ.
  grid_map::GridMap map({"elevation"});
  map.setFrameId("map");
  map.setGeometry(grid_map::Length(10.0, 10.0), 1.0);
  map["elevation"].setConstant(0.0F);
  map.atPosition("elevation", grid_map::Position(-4.5, -4.5)) = 0.05F;
  auto map_msg = *grid_map::GridMapRosConverter::toMessage(map);
  autoware::test_utils::AutowareTestManager test_manager;
  test_manager.test_pub_msg<grid_map_msgs::msg::GridMap>(
    node, "/input/elevation_map", map_msg, rclcpp::QoS(1).transient_local());

  // Points 0 and 2 are above the threshold (0.15 m), point 1 is on the map and point 3 is
  // outside it. Each point has a unique channel and intensity.
  auto input = std::make_shared<PointCloud2>();
  PointCloud2Modifier<PointXYZIRC, PointXYZIRCGenerator> modifier(*input, "map");
  modifier.push_back({1, 1, 1.0F, 10, 1, 0});
  modifier.push_back({1, 1, 0.0F, 11, 1, 1});
  modifier.push_back({2, 2, 0.5F, 12, 1, 2});
  modifier.push_back({100, 100, 5.0F, 13, 1, 3});

  // The map arrives asynchronously, and without it every point is outside the map.
  PointCloud2 output;
  for (int attempt = 0; attempt < 100 && output.width == 0; ++attempt) {
    rclcpp::spin_some(node);
    node->filter(input, nullptr, output);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  // The kept points are byte for byte the input points 0 and 2.
  ASSERT_EQ(output.fields, input->fields);
  ASSERT_EQ(output.width, 2U);
  const auto step = input->point_step;
  EXPECT_EQ(std::memcmp(&output.data[0], &input->data[0], step), 0);
  EXPECT_EQ(std::memcmp(&output.data[step], &input->data[2 * step], step), 0);
  EXPECT_EQ(output.header.frame_id, "map");

  rclcpp::shutdown();
}
