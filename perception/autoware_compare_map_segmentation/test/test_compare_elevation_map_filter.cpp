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
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using autoware::compare_map_segmentation::CompareElevationMapFilterComponent;
using sensor_msgs::msg::PointCloud2;

namespace
{
// Subclass to expose the protected filter().
class CompareElevationMapFilterComponentPublic : public CompareElevationMapFilterComponent
{
public:
  using CompareElevationMapFilterComponent::filter;
  explicit CompareElevationMapFilterComponentPublic(const rclcpp::NodeOptions & options)
  : CompareElevationMapFilterComponent(options)
  {
  }
};

// x, y, z, intensity and a unique channel per point, to trace output points to input points.
PointCloud2 create_pointcloud(const std::vector<std::array<float, 3>> & points)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.height = 1;
  cloud.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    5, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::UINT8, "channel", 1, sensor_msgs::msg::PointField::UINT16);
  modifier.resize(points.size());

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_intensity(cloud, "intensity");
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_channel(cloud, "channel");
  for (size_t i = 0; i < points.size(); ++i) {
    *iter_x = points[i][0];
    *iter_y = points[i][1];
    *iter_z = points[i][2];
    *iter_intensity = static_cast<uint8_t>(10 + i);
    *iter_channel = static_cast<uint16_t>(i);
    ++iter_x;
    ++iter_y;
    ++iter_z;
    ++iter_intensity;
    ++iter_channel;
  }
  return cloud;
}

// A flat elevation map at height 0 that covers [-5, 5] x [-5, 5] in the map frame.
grid_map_msgs::msg::GridMap create_elevation_map()
{
  grid_map::GridMap map({"elevation"});
  map.setFrameId("map");
  map.setGeometry(grid_map::Length(10.0, 10.0), 1.0, grid_map::Position(0.0, 0.0));
  map["elevation"].setConstant(0.0F);
  // One higher cell far from the points, so that the map has distinct min and max heights.
  map.atPosition("elevation", grid_map::Position(-4.5, -4.5)) = 0.05F;
  return *grid_map::GridMapRosConverter::toMessage(map);
}

std::vector<uint16_t> channels(const PointCloud2 & cloud)
{
  std::vector<uint16_t> result;
  for (sensor_msgs::PointCloud2ConstIterator<uint16_t> it(cloud, "channel"); it != it.end(); ++it) {
    result.push_back(*it);
  }
  return result;
}
}  // namespace

TEST(CompareElevationMapFilterComponentTest, KeepsTheInputFieldsOfTheKeptPoints)
{
  // Arrange
  rclcpp::init(0, nullptr);
  auto test_manager = std::make_shared<autoware::test_utils::AutowareTestManager>();
  auto node_options = rclcpp::NodeOptions{};
  const auto package_dir =
    ament_index_cpp::get_package_share_directory("autoware_compare_map_segmentation");
  node_options.arguments(
    {"--ros-args", "--params-file",
     package_dir + "/config/compare_elevation_map_filter.param.yaml"});
  auto node = std::make_shared<CompareElevationMapFilterComponentPublic>(node_options);

  auto elevation_map = create_elevation_map();
  rclcpp::QoS map_qos(1);
  map_qos.transient_local().reliable();
  test_manager->test_pub_msg<grid_map_msgs::msg::GridMap>(
    node, "/input/elevation_map", elevation_map, map_qos);

  // Points 0 and 2 are above the threshold (0.15 m), point 1 is on the ground and point 3 is
  // outside the map.
  const auto input = std::make_shared<PointCloud2>(
    create_pointcloud({{1, 1, 1.0F}, {1, 1, 0.0F}, {2, 2, 0.5F}, {100, 100, 5.0F}}));

  // Act
  // Without the elevation map every point is outside it, so the filter is repeated until the
  // map has arrived and some points are kept.
  PointCloud2 output;
  for (int attempt = 0; attempt < 100 && output.width == 0; ++attempt) {
    rclcpp::spin_some(node);
    node->filter(input, nullptr, output);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  // Assert
  EXPECT_EQ(output.fields, input->fields);
  EXPECT_EQ(output.point_step, input->point_step);
  EXPECT_EQ(output.header.frame_id, "map");
  ASSERT_EQ(channels(output), (std::vector<uint16_t>{0, 2}));
  const auto point_step = input->point_step;
  EXPECT_EQ(std::memcmp(&output.data[0], &input->data[0], point_step), 0);
  EXPECT_EQ(std::memcmp(&output.data[point_step], &input->data[2 * point_step], point_step), 0);

  rclcpp::shutdown();
}
