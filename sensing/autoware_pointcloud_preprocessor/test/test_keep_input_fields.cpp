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

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/pcl_config.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <vector>

using sensor_msgs::msg::PointCloud2;
namespace pp = autoware::pointcloud_preprocessor;

namespace
{
// Exposes the protected filter() of a node.
template <class NodeT>
class Public : public NodeT
{
public:
  using NodeT::filter;
  explicit Public(const rclcpp::NodeOptions & options) : NodeT(options) {}
};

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

template <class NodeT>
PointCloud2 run(const rclcpp::NodeOptions & options, const PointCloud2 & input)
{
  Public<NodeT> node(options);
  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(input), nullptr, output);
  return output;
}
}  // namespace

// TODO(remove before merge): diagnostics for the CI crash in the voxel grid outlier test.
TEST(DiagnosticsTest, InputConvertsToTheExpectedCoordinates)
{
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});
  std::cerr << "PCL " << PCL_VERSION_PRETTY << ", point_step " << input.point_step << ", width "
            << input.width << ", height " << input.height << ", row_step " << input.row_step
            << ", data " << input.data.size() << std::endl;
  for (const auto & field : input.fields) {
    std::cerr << "field " << field.name << " offset " << field.offset << " type "
              << static_cast<int>(field.datatype) << std::endl;
  }
  pcl::PointCloud<pcl::PointXYZ> xyz;
  pcl::fromROSMsg(input, xyz);
  ASSERT_EQ(xyz.size(), 3U);
  for (const auto & p : xyz.points) {
    std::cerr << "point " << p.x << " " << p.y << " " << p.z << std::endl;
  }
  EXPECT_FLOAT_EQ(xyz.points[2].z, 5.5F);
}

TEST(DiagnosticsTest, VoxelGridAloneOnTheSameInput)
{
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});
  pcl::PointCloud<pcl::PointXYZ>::Ptr xyz(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(input, *xyz);
  pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
  pcl::PointCloud<pcl::PointXYZ> voxelized;
  voxel_filter.setInputCloud(xyz);
  voxel_filter.setSaveLeafLayout(true);
  voxel_filter.setLeafSize(1.0, 1.0, 1.0);
  voxel_filter.setMinimumPointsNumberPerVoxel(2);
  voxel_filter.filter(voxelized);
  std::cerr << "voxelized " << voxelized.size() << std::endl;
  for (const auto & p : xyz->points) {
    std::cerr << "centroid index "
              << voxel_filter.getCentroidIndexAt(voxel_filter.getGridCoordinates(p.x, p.y, p.z))
              << std::endl;
  }
  EXPECT_EQ(voxelized.size(), 1U);
}

TEST(KeepInputFieldsTest, RadiusSearch2DOutlierFilter)
{
  const auto input = make_cloud({{0, 0, 0}, {0.1F, 0, 0}, {0, 0.1F, 0}, {5, 5, 0}});
  const auto output = run<pp::RadiusSearch2DOutlierFilterComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("min_neighbors", 2)
      .append_parameter_override("search_radius", 0.5),
    input);
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{0, 1, 2}));
  expect_input_points(output, input);
}

TEST(KeepInputFieldsTest, VoxelGridOutlierFilter)
{
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});
  const auto output = run<pp::VoxelGridOutlierFilterComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0)
      .append_parameter_override("voxel_points_threshold", 2),
    input);
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{0, 1}));
  expect_input_points(output, input);
}

TEST(KeepInputFieldsTest, RandomDownsampleFilter)
{
  const auto input = make_cloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}});
  const auto output = run<pp::RandomDownsampleFilterComponent>(
    rclcpp::NodeOptions().append_parameter_override("sample_num", 3), input);
  EXPECT_EQ(output.width, 3U);
  expect_input_points(output, input);
}

TEST(KeepInputFieldsTest, ApproximateDownsampleFilter)
{
  // two points in one voxel and one in another
  const auto input = make_cloud({{0.1F, 0.1F, 0.1F}, {0.2F, 0.2F, 0.2F}, {5.5F, 5.5F, 5.5F}});
  const auto output = run<pp::ApproximateDownsampleFilterComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0),
    input);
  EXPECT_EQ(output.width, 2U);
  expect_input_points(output, input);
}

TEST(KeepInputFieldsTest, PolygonRemover)
{
  // the unit square removes the first point
  const auto input = make_cloud({{0.5F, 0.5F, 0}, {2, 2, 0}, {-1, 0.5F, 0}});
  const auto output = run<pp::PolygonRemoverComponent>(
    rclcpp::NodeOptions()
      .append_parameter_override("polygon_vertices", std::vector<double>{0, 0, 1, 0, 1, 1, 0, 1})
      .append_parameter_override("will_visualize", false),
    input);
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{1, 2}));
  expect_input_points(output, input);
}

TEST(KeepInputFieldsTest, RemovePolygonsUsedByVectorMapInsideAreaFilter)
{
  PolygonCgal square{PointCgal(0, 0), PointCgal(1, 0), PointCgal(1, 1), PointCgal(0, 1)};
  const auto input = make_cloud({{0.5F, 0.5F, 0}, {2, 2, 0}, {-1, 0.5F, 0}});
  PointCloud2 output;
  pp::utils::remove_polygon_cgal_from_cloud(input, std::vector{square}, output);
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{1, 2}));
  expect_input_points(output, input);
}

TEST(KeepInputFieldsTest, PointcloudAccumulator)
{
  Public<pp::PointcloudAccumulatorComponent> node(
    rclcpp::NodeOptions()
      .append_parameter_override("accumulation_time_sec", 1.0)
      .append_parameter_override("pointcloud_buffer_size", 5));
  const auto first = make_cloud({{0, 0, 0}, {1, 0, 0}});
  auto second = make_cloud({{2, 0, 0}}, 100);
  second.header.stamp.nanosec = 100000000;

  PointCloud2 output;
  node.filter(std::make_shared<PointCloud2>(first), nullptr, output);
  node.filter(std::make_shared<PointCloud2>(second), nullptr, output);

  // the newest cloud comes first
  EXPECT_EQ(channels(output), (std::vector<uint16_t>{100, 0, 1}));
  auto both = first;
  both.data.insert(both.data.end(), second.data.begin(), second.data.end());
  expect_input_points(output, both);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
