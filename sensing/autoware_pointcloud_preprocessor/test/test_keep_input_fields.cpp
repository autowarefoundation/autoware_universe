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

// The filters below select points and must publish them with all the fields of the input.
// Each input point has a unique `channel`, so an output point can be traced to its input point.

#include "autoware/pointcloud_preprocessor/downsample_filter/approximate_downsample_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/downsample_filter/random_downsample_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/outlier_filter/radius_search_2d_outlier_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/outlier_filter/voxel_grid_outlier_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/pointcloud_accumulator/pointcloud_accumulator_node.hpp"
#include "autoware/pointcloud_preprocessor/polygon_remover/polygon_remover.hpp"
#include "autoware/pointcloud_preprocessor/utility/geometry.hpp"
#include "autoware/pointcloud_preprocessor/utility/point_cloud.hpp"

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using sensor_msgs::msg::PointCloud2;
namespace pp = autoware::pointcloud_preprocessor;

namespace
{
// x, y, z, intensity and a channel that is the index of the point plus first_channel.
PointCloud2 make_cloud(const std::vector<std::array<float, 3>> & points, uint16_t first_channel = 0)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "base_link";
  cloud.height = 1;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    5, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::UINT8, "channel", 1, sensor_msgs::msg::PointField::UINT16);
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<uint8_t> intensity(cloud, "intensity");
  sensor_msgs::PointCloud2Iterator<uint16_t> channel(cloud, "channel");
  for (size_t i = 0; i < points.size(); ++i, ++x, ++intensity, ++channel) {
    std::memcpy(&*x, points[i].data(), sizeof(points[i]));  // x, y and z are contiguous
    *intensity = static_cast<uint8_t>(10 + i);
    *channel = static_cast<uint16_t>(first_channel + i);
  }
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

// Each output point must be byte for byte the input point with the same channel.
void expect_input_points(const PointCloud2 & output, const PointCloud2 & input)
{
  ASSERT_EQ(output.fields, input.fields);
  ASSERT_EQ(output.data.size(), static_cast<size_t>(output.width) * output.point_step);
  const auto output_channels = channels(output);
  const auto input_channels = channels(input);
  for (size_t i = 0; i < output_channels.size(); ++i) {
    const auto it = std::find(input_channels.begin(), input_channels.end(), output_channels[i]);
    ASSERT_NE(it, input_channels.end());
    const auto j = static_cast<size_t>(it - input_channels.begin());
    EXPECT_EQ(
      std::memcmp(
        &output.data[i * output.point_step], &input.data[j * input.point_step], input.point_step),
      0);
  }
}

// Publishes the inputs one by one on the "input" topic of a new node, waits for each output on its
// "output" topic, and returns the last output. Each call uses its own namespace, so that the tests
// cannot receive each other's messages.
template <class NodeT>
std::optional<PointCloud2> run_through_topics(
  rclcpp::NodeOptions options, const std::vector<PointCloud2> & inputs)
{
  static int run_count = 0;
  const std::string ns = "/keep_input_fields_" + std::to_string(run_count++);
  options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  auto node = std::make_shared<NodeT>(options);
  auto io = std::make_shared<rclcpp::Node>("test_io", ns);
  std::optional<PointCloud2> output;
  auto sub = io->create_subscription<PointCloud2>(
    "output", rclcpp::SensorDataQoS(), [&](const PointCloud2 & msg) { output = msg; });
  auto pub = io->create_publisher<PointCloud2>("input", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  // The base interface also covers the nodes built on agnocast_wrapper::Node.
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  const auto spin_until = [&](const std::function<bool()> & done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(10));
    }
    return done();
  };
  // A message published before the node is discovered would be lost.
  if (!spin_until(
        [&] { return pub->get_subscription_count() > 0 && sub->get_publisher_count() > 0; })) {
    return std::nullopt;
  }
  for (const auto & input : inputs) {
    output.reset();
    pub->publish(input);
    if (!spin_until([&] { return output.has_value(); })) {
      return std::nullopt;
    }
  }
  return output;
}

template <class NodeT>
std::optional<PointCloud2> run_through_topics(
  const rclcpp::NodeOptions & options, const PointCloud2 & input)
{
  return run_through_topics<NodeT>(options, std::vector<PointCloud2>{input});
}
}  // namespace

TEST(CopyPointsTest, CopiesSelectedPointsWithAllFieldsInIndexOrder)
{
  // Arrange
  const auto input = make_cloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});

  // Act
  const auto output = pp::utils::copy_points(input, {3, 1});

  // Assert
  EXPECT_EQ(output.header, input.header);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.width, 2U);
  EXPECT_EQ(output.row_step, 2U * input.point_step);
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{3, 1}));
  expect_input_points(output, input);
}

TEST(RadiusSearch2DOutlierFilterTest, KeepsAllFieldsOfPointsWithEnoughNeighbors)
{
  // Arrange
  const auto input = make_cloud({{0, 0, 0}, {0.1F, 0, 0}, {0, 0.1F, 0}, {5, 5, 0}});

  // Act
  const auto output = run_through_topics<pp::RadiusSearch2DOutlierFilterComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("min_neighbors", 2)
      .append_parameter_override("search_radius", 0.5),
    input);

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(channels(*output), (std::vector<uint16_t>{0, 1, 2}));
  expect_input_points(*output, input);
}

TEST(VoxelGridOutlierFilterTest, KeepsAllFieldsOfPointsInVoxelsReachingThreshold)
{
  // Arrange
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});

  // Act
  const auto output = run_through_topics<pp::VoxelGridOutlierFilterComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0)
      .append_parameter_override("voxel_points_threshold", 2),
    input);

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(channels(*output), (std::vector<uint16_t>{0, 1}));
  expect_input_points(*output, input);
}

TEST(RandomDownsampleFilterTest, OutputsSampleNumInputPointsWithAllFields)
{
  // Arrange
  const auto input = make_cloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}});

  // Act
  const auto output = run_through_topics<pp::RandomDownsampleFilterComponent>(
    rclcpp::NodeOptions().append_parameter_override("sample_num", 3), input);

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->width, 3U);
  expect_input_points(*output, input);
}

TEST(ApproximateDownsampleFilterTest, OutputsOneInputPointPerVoxelWithAllFields)
{
  // Arrange
  // two points in one voxel and one in another
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});

  // Act
  const auto output = run_through_topics<pp::ApproximateDownsampleFilterComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0),
    input);

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->width, 2U);
  expect_input_points(*output, input);
}

TEST(PolygonRemoverTest, KeepsAllFieldsOfPointsOutsidePolygon)
{
  // Arrange
  // the unit square removes the first point
  const auto input = make_cloud({{0.5F, 0.5F, 0}, {2, 2, 0}, {-1, 0.5F, 0}});

  // Act
  const auto output = run_through_topics<pp::PolygonRemoverComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("polygon_vertices", std::vector<double>{0, 0, 1, 0, 1, 1, 0, 1})
      .append_parameter_override("will_visualize", false),
    input);

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(channels(*output), (std::vector<uint16_t>{1, 2}));
  expect_input_points(*output, input);
}

// The vector map inside area filter needs a lanelet map, so its polygon removal is tested directly.
TEST(RemovePolygonCgalFromCloudTest, KeepsAllFieldsOfPointsOutsidePolygons)
{
  // Arrange
  PolygonCgal square{PointCgal(0, 0), PointCgal(1, 0), PointCgal(1, 1), PointCgal(0, 1)};
  const auto input = make_cloud({{0.5F, 0.5F, 0}, {2, 2, 0}, {-1, 0.5F, 0}});

  // Act
  PointCloud2 output;
  pp::utils::remove_polygon_cgal_from_cloud(input, std::vector{square}, output);

  // Assert
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{1, 2}));
  expect_input_points(output, input);
}

namespace
{
rclcpp::NodeOptions accumulator_options()
{
  return rclcpp::NodeOptions()
    .append_parameter_override("accumulation_time_sec", 1.0)
    .append_parameter_override("pointcloud_buffer_size", 5);
}
}  // namespace

TEST(PointcloudAccumulatorTest, ConcatenatesCloudsNewestFirstWithAllFields)
{
  // Arrange
  const auto first = make_cloud({{0, 0, 0}, {1, 0, 0}});
  auto second = make_cloud({{2, 0, 0}}, 100);
  second.header.stamp.nanosec = 100000000;
  auto both = first;
  both.data.insert(both.data.end(), second.data.begin(), second.data.end());

  // Act
  const auto output = run_through_topics<pp::PointcloudAccumulatorComponent>(
    accumulator_options(), std::vector<PointCloud2>{first, second});

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(channels(*output), (std::vector<uint16_t>{100, 0, 1}));
  expect_input_points(*output, both);
}

TEST(PointcloudAccumulatorTest, OutputIsNotDenseWhenAnyBufferedCloudIsNotDense)
{
  // Arrange
  auto first = make_cloud({{0, 0, 0}});
  first.is_dense = false;
  auto second = make_cloud({{1, 0, 0}}, 100);
  second.header.stamp.nanosec = 100000000;
  second.is_dense = true;

  // Act
  const auto output = run_through_topics<pp::PointcloudAccumulatorComponent>(
    accumulator_options(), std::vector<PointCloud2>{first, second});

  // Assert
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->width, 2U);
  EXPECT_FALSE(output->is_dense);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
