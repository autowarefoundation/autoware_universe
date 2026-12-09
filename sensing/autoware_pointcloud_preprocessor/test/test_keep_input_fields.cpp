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
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <vector>

using autoware::pointcloud_preprocessor::ApproximateDownsampleFilterComponent;
using autoware::pointcloud_preprocessor::PointcloudAccumulatorComponent;
using autoware::pointcloud_preprocessor::PolygonRemoverComponent;
using autoware::pointcloud_preprocessor::RadiusSearch2DOutlierFilterComponent;
using autoware::pointcloud_preprocessor::RandomDownsampleFilterComponent;
using autoware::pointcloud_preprocessor::VoxelGridOutlierFilterComponent;
using sensor_msgs::msg::PointCloud2;

namespace
{
// Subclass to expose the protected filter() of a node.
template <class NodeT>
class Public : public NodeT
{
public:
  using NodeT::filter;
  explicit Public(const rclcpp::NodeOptions & options) : NodeT(options) {}
};

// x, y, z, intensity and channel, as in PointXYZIRC without return_type.
PointCloud2 make_cloud(const std::vector<std::array<float, 3>> & points, uint16_t first_channel = 0)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "base_link";
  cloud.header.stamp = rclcpp::Time(1, 0);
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
    *iter_channel = static_cast<uint16_t>(first_channel + i);
    ++iter_x;
    ++iter_y;
    ++iter_z;
    ++iter_intensity;
    ++iter_channel;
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

// Checks that the output has the fields of the inputs, and that each output point is
// byte for byte the input point with the same channel.
void expect_input_points(const PointCloud2 & output, const std::vector<PointCloud2> & inputs)
{
  ASSERT_FALSE(inputs.empty());
  EXPECT_EQ(output.fields, inputs.front().fields);
  EXPECT_EQ(output.point_step, inputs.front().point_step);
  EXPECT_EQ(output.header.frame_id, inputs.front().header.frame_id);
  ASSERT_EQ(
    output.data.size(), static_cast<size_t>(output.width) * output.height * output.point_step);

  std::map<uint16_t, const uint8_t *> input_points;
  for (const auto & input : inputs) {
    const auto ids = channels(input);
    for (size_t i = 0; i < ids.size(); ++i) {
      input_points[ids[i]] = &input.data[i * input.point_step];
    }
  }
  const auto ids = channels(output);
  for (size_t i = 0; i < ids.size(); ++i) {
    const auto it = input_points.find(ids[i]);
    ASSERT_NE(it, input_points.end()) << "channel " << ids[i] << " is not in the input";
    EXPECT_EQ(std::memcmp(&output.data[i * output.point_step], it->second, output.point_step), 0)
      << "point with channel " << ids[i] << " differs from the input";
  }
}

std::vector<uint16_t> sorted(std::vector<uint16_t> values)
{
  std::sort(values.begin(), values.end());
  return values;
}
}  // namespace

TEST(CopyPointsTest, CopiesTheSelectedPointsWithAllFields)
{
  // Arrange
  const auto input = make_cloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});

  // Act
  PointCloud2 output;
  autoware::pointcloud_preprocessor::utils::copy_points(input, {3, 1}, output);

  // Assert
  EXPECT_EQ(output.width, 2U);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.row_step, 2U * input.point_step);
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{3, 1}));
  expect_input_points(output, {input});
}

TEST(CopyPointsTest, SkipsTheRowPaddingOfAnOrganizedCloud)
{
  // Arrange: 2 rows of 2 points, with 4 padding bytes at the end of each row
  const auto flat = make_cloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
  PointCloud2 organized = flat;
  organized.height = 2;
  organized.width = 2;
  organized.row_step = 2 * flat.point_step + 4;
  organized.data.assign(organized.row_step * 2, 0xFF);
  for (size_t row = 0; row < 2; ++row) {
    std::memcpy(
      &organized.data[row * organized.row_step], &flat.data[row * 2 * flat.point_step],
      2 * flat.point_step);
  }

  // Act
  PointCloud2 output;
  autoware::pointcloud_preprocessor::utils::copy_points(organized, {0, 2, 3}, output);

  // Assert
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{0, 2, 3}));
  expect_input_points(output, {flat});
}

TEST(RemovePolygonTest, KeepsTheFieldsOfTheRemainingPoints)
{
  // Arrange: the unit square, with one point inside and two outside
  PolygonCgal polygon;
  for (const auto & [x, y] : std::vector<std::array<double, 2>>{{0, 0}, {1, 0}, {1, 1}, {0, 1}}) {
    polygon.push_back(PointCgal(x, y));
  }
  const auto input = make_cloud({{0.5F, 0.5F, 0}, {2, 2, 0}, {-1, 0.5F, 0}});

  // Act
  PointCloud2 single;
  autoware::pointcloud_preprocessor::utils::remove_polygon_cgal_from_cloud(input, polygon, single);
  PointCloud2 multiple;
  autoware::pointcloud_preprocessor::utils::remove_polygon_cgal_from_cloud(
    input, std::vector{polygon}, multiple);

  // Assert
  EXPECT_EQ(channels(single), (std::vector<uint16_t>{1, 2}));
  expect_input_points(single, {input});
  EXPECT_EQ(channels(multiple), (std::vector<uint16_t>{1, 2}));
  expect_input_points(multiple, {input});
}

TEST(KeepInputFieldsTest, RadiusSearch2DOutlierFilter)
{
  // Arrange: three close points and one isolated point
  Public<RadiusSearch2DOutlierFilterComponent> node(
    rclcpp::NodeOptions()
      .append_parameter_override("min_neighbors", 2)
      .append_parameter_override("search_radius", 0.5));
  const auto input = make_cloud({{0, 0, 0}, {0.1F, 0, 0}, {0, 0.1F, 0}, {5, 5, 0}});

  // Act
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(input), nullptr, output);

  // Assert
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{0, 1, 2}));
  expect_input_points(output, {input});
}

TEST(KeepInputFieldsTest, VoxelGridOutlierFilter)
{
  // Arrange: three points in one voxel and one alone in another
  Public<VoxelGridOutlierFilterComponent> node(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0)
      .append_parameter_override("voxel_points_threshold", 2));
  const auto input =
    make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {0.3F, 0.3F, 0.3F}, {5.5F, 5.5F, 5.5F}});

  // Act
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(input), nullptr, output);

  // Assert
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{0, 1, 2}));
  expect_input_points(output, {input});
}

TEST(KeepInputFieldsTest, RandomDownsampleFilter)
{
  // Arrange
  Public<RandomDownsampleFilterComponent> node(
    rclcpp::NodeOptions().append_parameter_override("sample_num", 5));
  std::vector<std::array<float, 3>> points;
  for (int i = 0; i < 20; ++i) {
    points.push_back({static_cast<float>(i), 0, 0});
  }
  const auto input = make_cloud(points);

  // Act
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(input), nullptr, output);

  // Assert
  EXPECT_EQ(output.width, 5U);
  expect_input_points(output, {input});
}

TEST(KeepInputFieldsTest, ApproximateDownsampleFilter)
{
  // Arrange: two points in one voxel and one in another
  Public<ApproximateDownsampleFilterComponent> node(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0));
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});

  // Act
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(input), nullptr, output);

  // Assert: one input point per voxel
  EXPECT_EQ(output.width, 2U);
  expect_input_points(output, {input});
  const auto output_channels = channels(output);
  EXPECT_EQ(std::count(output_channels.begin(), output_channels.end(), 2), 1);
}

TEST(KeepInputFieldsTest, PointcloudAccumulator)
{
  // Arrange: two clouds with the same layout, then one with another layout
  Public<PointcloudAccumulatorComponent> node(
    rclcpp::NodeOptions()
      .append_parameter_override("accumulation_time_sec", 1.0)
      .append_parameter_override("pointcloud_buffer_size", 5));
  auto first = make_cloud({{0, 0, 0}, {1, 0, 0}});
  auto second = make_cloud({{2, 0, 0}}, 100);
  second.header.stamp = rclcpp::Time(1, 100000000);
  PointCloud2 other_layout;
  other_layout.header = second.header;
  other_layout.height = 1;
  sensor_msgs::PointCloud2Modifier other_modifier(other_layout);
  other_modifier.setPointCloud2FieldsByString(1, "xyz");
  other_modifier.resize(1);

  // Act
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(first), nullptr, output);
  node.filter(std::make_shared<PointCloud2>(second), nullptr, output);

  // Assert: the newest cloud comes first
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{100, 0, 1}));
  expect_input_points(output, {first, second});

  // Act: a cloud with another layout cannot be joined to the earlier ones
  node.filter(std::make_shared<PointCloud2>(other_layout), nullptr, output);

  // Assert: only the newest cloud is published
  EXPECT_EQ(output.fields, other_layout.fields);
  EXPECT_EQ(output.width, 1U);
  EXPECT_EQ(output.data, other_layout.data);
}

TEST(KeepInputFieldsTest, PolygonRemover)
{
  // Arrange: the unit square, with one point inside and two outside
  Public<PolygonRemoverComponent> node(
    rclcpp::NodeOptions()
      .append_parameter_override("polygon_vertices", std::vector<double>{0, 0, 1, 0, 1, 1, 0, 1})
      .append_parameter_override("will_visualize", false));
  const auto input = make_cloud({{0.5F, 0.5F, 0}, {2, 2, 0}, {-1, 0.5F, 0}});

  // Act
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(input), nullptr, output);

  // Assert
  EXPECT_EQ(sorted(channels(output)), (std::vector<uint16_t>{1, 2}));
  expect_input_points(output, {input});
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
