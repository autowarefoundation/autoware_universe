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

// A filter on the new FilterBase API receives the transform to input_frame as transform_info and
// must apply it itself. FilterTransformTest runs a filter twice with input_frame "base_link":
// - on a cloud in "sensor", which the filter has to transform, and
// - on the same cloud already in "base_link".
// The first output is transformed back to "sensor" by FilterBase. Moved to "base_link", it must
// have the same points as the second output. A filter that ignores transform_info filters the
// first cloud in the wrong frame and fails this test.
//
// To check a filter, add a test that calls expect_same_output_in_both_frames() with the filter,
// its parameter file in config/ and a cloud whose output depends on the frame.

#include "autoware/pointcloud_preprocessor/crop_box_filter/crop_box_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/downsample_filter/voxel_grid_downsample_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/outlier_filter/ring_outlier_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/transform_info.hpp"
#include "autoware/pointcloud_preprocessor/utility/point_cloud.hpp"

#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using autoware::point_types::PointXYZIRCAEDT;
using autoware::pointcloud_preprocessor::TransformInfo;
using sensor_msgs::msg::PointCloud2;
namespace pp = autoware::pointcloud_preprocessor;

namespace
{
// "sensor" is rotated by 90 deg around z and moved by (0.9, 0.6, 0.5) in "base_link".
constexpr float kTranslation[3] = {0.9F, 0.6F, 0.5F};

TransformInfo sensor_to_base_link()
{
  TransformInfo info;
  info.eigen_transform << 0, -1, 0, kTranslation[0], 1, 0, 0, kTranslation[1], 0, 0, 1,
    kTranslation[2], 0, 0, 0, 1;
  info.need_transform = true;
  return info;
}

TransformInfo base_link_to_sensor()
{
  TransformInfo info = sensor_to_base_link();
  info.eigen_transform = info.eigen_transform.inverse().eval();
  return info;
}

geometry_msgs::msg::TransformStamped sensor_to_base_link_msg()
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "base_link";
  tf.child_frame_id = "sensor";
  tf.transform.translation.x = kTranslation[0];
  tf.transform.translation.y = kTranslation[1];
  tf.transform.translation.z = kTranslation[2];
  tf.transform.rotation.z = std::sin(M_PI / 4);
  tf.transform.rotation.w = std::cos(M_PI / 4);
  return tf;
}

PointXYZIRCAEDT make_point(float x, float y, float z, uint16_t channel = 0)
{
  PointXYZIRCAEDT p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = 10U;
  p.return_type = 1U;
  p.channel = channel;
  p.azimuth = std::atan2(y, x);
  p.elevation = 0.0F;
  p.distance = std::hypot(x, y);
  p.time_stamp = 0U;
  return p;
}

PointCloud2 to_msg(const pcl::PointCloud<PointXYZIRCAEDT> & cloud, const std::string & frame_id)
{
  PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.frame_id = frame_id;
  return msg;
}

std::vector<std::array<float, 3>> xyz(const PointCloud2 & cloud)
{
  std::vector<std::array<float, 3>> points;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    points.push_back({*x, *y, *z});
  }
  return points;
}

// Each run uses its own namespace, so that the tests cannot receive each other's messages.
std::string unique_namespace()
{
  static int run_count = 0;
  return "/filter_transform_" + std::to_string(run_count++);
}

// Publishes the input on the "input" topic of a new filter node with input_frame "base_link",
// again every 100 ms until the node has the transform, and returns its first output.
template <class NodeT>
std::optional<PointCloud2> filter_through_topics(
  const std::string & params_file, const PointCloud2 & input)
{
  const auto ns = unique_namespace();
  auto node = std::make_shared<NodeT>(
    rclcpp::NodeOptions()
      .arguments({"--ros-args", "--params-file", params_file, "-r", "__ns:=" + ns})
      .append_parameter_override("input_frame", "base_link"));
  auto io = std::make_shared<rclcpp::Node>("test_io", ns);
  tf2_ros::StaticTransformBroadcaster broadcaster(io);
  broadcaster.sendTransform(sensor_to_base_link_msg());
  std::optional<PointCloud2> output;
  auto sub = io->create_subscription<PointCloud2>(
    "output", rclcpp::SensorDataQoS(), [&](const PointCloud2 & msg) { output = msg; });
  auto pub = io->create_publisher<PointCloud2>("input", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  // The base interface also covers the nodes built on agnocast_wrapper::Node.
  executor.add_node(node->get_node_base_interface());
  executor.add_node(io);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!output && std::chrono::steady_clock::now() < deadline) {
    if (pub->get_subscription_count() > 0 && sub->get_publisher_count() > 0) {
      pub->publish(input);
    }
    executor.spin_all(std::chrono::milliseconds(100));
  }
  return output;
}

// input_in_base_link must have points away from the decision boundaries of the filter, so that the
// rounding of the transforms cannot change the output. They must also be far enough apart that
// sorting orders them the same way in both outputs.
template <class NodeT>
void expect_same_output_in_both_frames(
  const std::string & params_file, const PointCloud2 & input_in_base_link)
{
  // Arrange
  const auto input_in_sensor =
    pp::utils::transform_points(input_in_base_link, base_link_to_sensor(), "sensor");

  // Act
  const auto output_in_sensor = filter_through_topics<NodeT>(params_file, input_in_sensor);
  const auto output_in_base_link = filter_through_topics<NodeT>(params_file, input_in_base_link);

  // Assert
  ASSERT_TRUE(output_in_sensor.has_value());
  ASSERT_TRUE(output_in_base_link.has_value());
  EXPECT_EQ(output_in_sensor->header.frame_id, "sensor");
  EXPECT_EQ(output_in_base_link->header.frame_id, "base_link");
  // The filter must drop some points but not all, or the output would not depend on the frame.
  EXPECT_GT(output_in_base_link->width, 0U);
  EXPECT_LT(output_in_base_link->width, input_in_base_link.width);
  EXPECT_EQ(output_in_sensor->fields, output_in_base_link->fields);
  // The order of the points may depend on the frame, for example through a hash of the voxel.
  auto moved = xyz(pp::utils::transform_points(*output_in_sensor, sensor_to_base_link(), ""));
  auto expected = xyz(*output_in_base_link);
  std::sort(moved.begin(), moved.end());
  std::sort(expected.begin(), expected.end());
  ASSERT_EQ(moved.size(), expected.size());
  for (size_t i = 0; i < moved.size(); ++i) {
    for (size_t j = 0; j < 3; ++j) {
      EXPECT_NEAR(moved[i][j], expected[i][j], 1e-4) << "point " << i << ", axis " << j;
    }
  }
}

std::string params_file(const std::string & name)
{
  return std::string(CONFIG_DIR) + "/" + name + ".param.yaml";
}
}  // namespace

TEST(TransformPointsTest, ReturnsInputAsItIsWithoutTransform)
{
  // Arrange
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(1, 2, 3, 7));
  const auto input = to_msg(cloud, "sensor");

  // Act
  const auto output = pp::utils::transform_points(input, TransformInfo{}, "base_link");

  // Assert
  EXPECT_EQ(output, input);
}

TEST(TransformPointsTest, TransformsOnlyXyzAndSetsTargetFrame)
{
  // Arrange
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(1, 2, 3, 7));
  cloud.push_back(make_point(-1, 0, 0, 8));
  const auto input = to_msg(cloud, "sensor");

  // Act
  const auto output = pp::utils::transform_points(input, sensor_to_base_link(), "base_link");

  // Assert
  EXPECT_EQ(output.header.frame_id, "base_link");
  EXPECT_EQ(output.fields, input.fields);
  pcl::PointCloud<PointXYZIRCAEDT> result;
  pcl::fromROSMsg(output, result);
  ASSERT_EQ(result.size(), 2U);
  // (x, y, z) -> (-y + 0.9, x + 0.6, z + 0.5)
  EXPECT_FLOAT_EQ(result[0].x, -1.1F);
  EXPECT_FLOAT_EQ(result[0].y, 1.6F);
  EXPECT_FLOAT_EQ(result[0].z, 3.5F);
  EXPECT_FLOAT_EQ(result[1].x, 0.9F);
  EXPECT_FLOAT_EQ(result[1].y, -0.4F);
  EXPECT_FLOAT_EQ(result[1].z, 0.5F);
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_EQ(result[i].channel, cloud[i].channel);
    EXPECT_EQ(result[i].intensity, cloud[i].intensity);
    EXPECT_EQ(result[i].azimuth, cloud[i].azimuth);
    EXPECT_EQ(result[i].distance, cloud[i].distance);
  }
}

TEST(FilterTransformTest, CropBoxFilter)
{
  // The box is -1 < x, y, z < 1. In base_link, the first two points are inside it. A filter that
  // ignored the transform would crop in sensor, where the first, third and fourth points are.
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(0.0F, 0.0F, 0.0F, 0));
  cloud.push_back(make_point(0.5F, -0.5F, 0.5F, 1));
  cloud.push_back(make_point(1.5F, 0.6F, 0.5F, 2));
  cloud.push_back(make_point(0.9F, 1.4F, 0.5F, 3));

  expect_same_output_in_both_frames<pp::CropBoxFilterComponent>(
    params_file("crop_box_filter_node"), to_msg(cloud, "base_link"));
}

TEST(FilterTransformTest, VoxelGridDownsampleFilter)
{
  // The voxels are 0.3 x 0.3 x 0.1. The first two points share a voxel and become their centroid.
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(1.0F, 1.0F, 1.02F, 0));
  cloud.push_back(make_point(1.1F, 1.1F, 1.08F, 1));
  cloud.push_back(make_point(2.5F, 1.0F, 1.05F, 2));

  expect_same_output_in_both_frames<pp::VoxelGridDownsampleFilterComponent>(
    params_file("voxel_grid_downsample_filter_node"), to_msg(cloud, "base_link"));
}

TEST(FilterTransformTest, RingOutlierFilter)
{
  // An arc of 30 points, 0.1 deg apart, is kept. A point alone on another ring is removed.
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  constexpr float deg_to_rad = static_cast<float>(M_PI / 180.0);
  for (int i = 0; i < 30; ++i) {
    const float azimuth = (10.0F + 0.1F * static_cast<float>(i)) * deg_to_rad;
    cloud.push_back(make_point(5.0F * std::cos(azimuth), 5.0F * std::sin(azimuth), 0.0F, 0));
  }
  cloud.push_back(make_point(0.0F, 5.0F, 0.0F, 1));

  expect_same_output_in_both_frames<pp::RingOutlierFilterComponent>(
    params_file("ring_outlier_filter_node"), to_msg(cloud, "base_link"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
