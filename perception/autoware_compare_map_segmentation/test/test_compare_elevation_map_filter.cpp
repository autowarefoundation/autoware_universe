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

#include <autoware/point_types/types.hpp>
#include <autoware_utils_system/get_package_share_path.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <point_cloud_msg_wrapper/point_cloud_msg_wrapper.hpp>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using autoware::compare_map_segmentation::CompareElevationMapFilterComponent;
using autoware::point_types::PointXYZIRC;
using autoware::point_types::PointXYZIRCGenerator;
using point_cloud_msg_wrapper::PointCloud2Modifier;
using sensor_msgs::msg::PointCloud2;

namespace
{
// A flat map at height 0 over [-5, 5] x [-5, 5] in the "map" frame, with one higher cell far from
// the test points, so that its minimum and maximum heights differ.
grid_map_msgs::msg::GridMap make_flat_elevation_map()
{
  grid_map::GridMap map({"elevation"});
  map.setFrameId("map");
  map.setGeometry(grid_map::Length(10.0, 10.0), 1.0);
  map["elevation"].setConstant(0.0F);
  map.atPosition("elevation", grid_map::Position(-4.5, -4.5)) = 0.05F;
  return *grid_map::GridMapRosConverter::toMessage(map);
}

// Points 0 and 2 are higher than the threshold (0.15 m) above the map, point 1 is on the map and
// point 3 is outside it. Each point has a unique channel and intensity.
PointCloud2 make_input_cloud()
{
  PointCloud2 cloud;
  PointCloud2Modifier<PointXYZIRC, PointXYZIRCGenerator> modifier(cloud, "map");
  modifier.push_back({1, 1, 1.0F, 10, 1, 0});
  modifier.push_back({1, 1, 0.0F, 11, 1, 1});
  modifier.push_back({2, 2, 0.5F, 12, 1, 2});
  modifier.push_back({100, 100, 5.0F, 13, 1, 3});
  return cloud;
}

std::vector<uint16_t> channels(const PointCloud2 & cloud)
{
  std::vector<uint16_t> result;
  for (sensor_msgs::PointCloud2ConstIterator<uint16_t> it(cloud, "channel"); it != it.end(); ++it) {
    result.push_back(*it);
  }
  return result;
}

// Publishes the elevation map and then the input on the topics of a new node, and returns the
// first output. The node subscribes to its input only after it has received the map, so the input
// is published again until an output arrives. Each call uses its own namespace.
std::optional<PointCloud2> filter_through_topics(const PointCloud2 & input)
{
  static int run_count = 0;
  const std::string ns = "/compare_elevation_map_" + std::to_string(run_count++);
  rclcpp::NodeOptions options;
  options.arguments(
    {"--ros-args", "--params-file",
     autoware_utils_system::get_package_share_path("autoware_compare_map_segmentation").string() +
       "/config/compare_elevation_map_filter.param.yaml",
     "-r", "__ns:=" + ns});
  auto node = std::make_shared<CompareElevationMapFilterComponent>(options);
  auto io = std::make_shared<rclcpp::Node>("test_io", ns);
  std::optional<PointCloud2> output;
  auto output_sub = io->create_subscription<PointCloud2>(
    "output", rclcpp::SensorDataQoS(), [&](const PointCloud2 & msg) { output = msg; });
  auto map_pub = io->create_publisher<grid_map_msgs::msg::GridMap>(
    "input/elevation_map", rclcpp::QoS(1).transient_local().reliable());
  auto input_pub = io->create_publisher<PointCloud2>("input", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(io);
  map_pub->publish(make_flat_elevation_map());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!output && std::chrono::steady_clock::now() < deadline) {
    if (input_pub->get_subscription_count() > 0 && output_sub->get_publisher_count() > 0) {
      input_pub->publish(input);
    }
    executor.spin_all(std::chrono::milliseconds(100));
  }
  return output;
}
}  // namespace

TEST(CompareElevationMapFilterTest, KeepsOnlyPointsHigherThanThresholdAboveMap)
{
  // Arrange
  const auto input = make_input_cloud();

  // Act
  const auto output = filter_through_topics(input);

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(channels(*output), (std::vector<uint16_t>{0, 2}));
}

TEST(CompareElevationMapFilterTest, KeepsAllInputFieldsOfKeptPoints)
{
  // Arrange
  const auto input = make_input_cloud();

  // Act
  const auto output = filter_through_topics(input);

  // Assert: the kept points are byte for byte the input points 0 and 2
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->fields, input.fields);
  ASSERT_EQ(output->width, 2U);
  const auto step = input.point_step;
  EXPECT_EQ(std::memcmp(&output->data[0], &input.data[0], step), 0);
  EXPECT_EQ(std::memcmp(&output->data[step], &input.data[2 * step], step), 0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
