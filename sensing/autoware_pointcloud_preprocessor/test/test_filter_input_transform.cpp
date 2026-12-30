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

// Checks what faster_filter() receives from faster_input_indices_callback() when input_frame is
// set: a cloud already transformed by FilterBase, or the original cloud and transform_info for a
// filter that applies transform_info itself.

#include "autoware/pointcloud_preprocessor/filter.hpp"

#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>

using autoware::point_types::PointXYZIRC;
using autoware::pointcloud_preprocessor::Filter;
using autoware::pointcloud_preprocessor::TransformInfo;
using sensor_msgs::msg::PointCloud2;

namespace
{
// Records the arguments of faster_filter() and outputs its input.
class RecordingFilter : public Filter
{
public:
  RecordingFilter(const rclcpp::NodeOptions & options, bool applies_transform_info)
  : Filter("RecordingFilter", options), applies_transform_info_(applies_transform_info)
  {
  }

  using Filter::faster_input_indices_callback;

  std::optional<PointCloud2> received_input;
  std::optional<TransformInfo> received_transform_info;

protected:
  void filter(const PointCloud2ConstPtr &, const IndicesPtr &, PointCloud2 &) override {}

  void faster_filter(
    const PointCloud2ConstPtr & input, const IndicesPtr &, PointCloud2 & output,
    const TransformInfo & transform_info) override
  {
    received_input = *input;
    received_transform_info = transform_info;
    output = *input;
  }

  bool applies_transform_info() const override { return applies_transform_info_; }

private:
  bool applies_transform_info_;
};

// "sensor" is moved by (1, 2, 3) in "base_link".
geometry_msgs::msg::TransformStamped sensor_to_base_link()
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "base_link";
  tf.child_frame_id = "sensor";
  tf.transform.translation.x = 1.0;
  tf.transform.translation.y = 2.0;
  tf.transform.translation.z = 3.0;
  tf.transform.rotation.w = 1.0;
  return tf;
}

// One point at (0.5, 0.5, 0.5) in "sensor".
PointCloud2::ConstSharedPtr make_input()
{
  pcl::PointCloud<PointXYZIRC> cloud;
  PointXYZIRC p;
  p.x = 0.5F;
  p.y = 0.5F;
  p.z = 0.5F;
  p.intensity = 10U;
  p.return_type = 1U;
  p.channel = 0U;
  cloud.push_back(p);
  auto msg = std::make_shared<PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "sensor";
  return msg;
}

// Calls the callback of a new RecordingFilter until faster_filter() is called, that is until
// the filter has the transform, and returns the filter.
std::shared_ptr<RecordingFilter> run_filter(
  const std::string & input_frame, bool applies_transform_info)
{
  auto filter = std::make_shared<RecordingFilter>(
    rclcpp::NodeOptions().append_parameter_override("input_frame", input_frame),
    applies_transform_info);
  auto io = std::make_shared<rclcpp::Node>("test_io");
  tf2_ros::StaticTransformBroadcaster broadcaster(io);
  broadcaster.sendTransform(sensor_to_base_link());

  const auto input = make_input();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!filter->received_input && std::chrono::steady_clock::now() < deadline) {
    // The callback waits up to 1 s for the transform.
    filter->faster_input_indices_callback(input, nullptr);
  }
  return filter;
}

PointXYZIRC first_point(const PointCloud2 & msg)
{
  pcl::PointCloud<PointXYZIRC> cloud;
  pcl::fromROSMsg(msg, cloud);
  return cloud.at(0);
}
}  // namespace

TEST(FilterInputTransformTest, TransformsInputForFilter)
{
  // Arrange, Act
  const auto filter = run_filter("base_link", false);

  // Assert
  ASSERT_TRUE(filter->received_input.has_value());
  EXPECT_EQ(filter->received_input->header.frame_id, "base_link");
  const auto point = first_point(*filter->received_input);
  EXPECT_FLOAT_EQ(point.x, 1.5F);
  EXPECT_FLOAT_EQ(point.y, 2.5F);
  EXPECT_FLOAT_EQ(point.z, 3.5F);
  EXPECT_EQ(point.intensity, 10U);
  EXPECT_FALSE(filter->received_transform_info->need_transform);
}

TEST(FilterInputTransformTest, PassesTransformInfoToFilterThatAppliesIt)
{
  // Arrange, Act
  const auto filter = run_filter("base_link", true);

  // Assert
  ASSERT_TRUE(filter->received_input.has_value());
  EXPECT_EQ(filter->received_input->header.frame_id, "sensor");
  const auto point = first_point(*filter->received_input);
  EXPECT_FLOAT_EQ(point.x, 0.5F);
  EXPECT_FLOAT_EQ(point.y, 0.5F);
  EXPECT_FLOAT_EQ(point.z, 0.5F);
  ASSERT_TRUE(filter->received_transform_info->need_transform);
  const Eigen::Vector3f translation =
    filter->received_transform_info->eigen_transform.topRightCorner<3, 1>();
  EXPECT_FLOAT_EQ(translation.x(), 1.0F);
  EXPECT_FLOAT_EQ(translation.y(), 2.0F);
  EXPECT_FLOAT_EQ(translation.z(), 3.0F);
}

TEST(FilterInputTransformTest, KeepsInputWithoutInputFrame)
{
  // Arrange, Act
  const auto filter = run_filter("", false);

  // Assert
  ASSERT_TRUE(filter->received_input.has_value());
  EXPECT_EQ(filter->received_input->header.frame_id, "sensor");
  const auto point = first_point(*filter->received_input);
  EXPECT_FLOAT_EQ(point.x, 0.5F);
  EXPECT_FALSE(filter->received_transform_info->need_transform);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
