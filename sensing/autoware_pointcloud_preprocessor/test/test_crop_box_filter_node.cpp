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

#include "autoware/pointcloud_preprocessor/crop_box_filter/crop_box_filter_node.hpp"

#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

using autoware::point_types::PointXYZIRC;
using autoware::pointcloud_preprocessor::CropBoxFilterComponent;
using autoware::pointcloud_preprocessor::TransformInfo;
using sensor_msgs::msg::PointCloud2;

// Subclass to expose the protected filter for testing
class CropBoxFilterComponentPublic : public CropBoxFilterComponent
{
public:
  using CropBoxFilterComponent::CropBoxFilterComponent;
  using CropBoxFilterComponent::faster_filter;
};

namespace
{
// The box is the cube from -1 to 1 in "base_link".
std::shared_ptr<CropBoxFilterComponentPublic> make_node(const bool negative)
{
  return std::make_shared<CropBoxFilterComponentPublic>(
    rclcpp::NodeOptions()
      .append_parameter_override("min_x", -1.0)
      .append_parameter_override("min_y", -1.0)
      .append_parameter_override("min_z", -1.0)
      .append_parameter_override("max_x", 1.0)
      .append_parameter_override("max_y", 1.0)
      .append_parameter_override("max_z", 1.0)
      .append_parameter_override("negative", negative)
      .append_parameter_override("processing_time_threshold_sec", 1.0)
      .append_parameter_override("input_frame", "base_link"));
}

// Points at the given x. The channel is the index of the point.
PointCloud2::ConstSharedPtr make_input(const std::vector<float> & xs)
{
  pcl::PointCloud<PointXYZIRC> cloud;
  for (const float x : xs) {
    PointXYZIRC p;
    p.x = x;
    p.y = 0.25F;
    p.z = 0.5F;
    p.intensity = static_cast<std::uint8_t>(10U + cloud.size());
    p.return_type = 1U;
    p.channel = static_cast<std::uint16_t>(cloud.size());
    cloud.push_back(p);
  }
  auto msg = std::make_shared<PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "sensor";
  return msg;
}

pcl::PointCloud<PointXYZIRC> run_filter(
  const std::vector<float> & xs, const bool negative, const TransformInfo & transform_info)
{
  PointCloud2 output;
  make_node(negative)->faster_filter(make_input(xs), nullptr, output, transform_info);
  EXPECT_EQ(output.header.frame_id, "base_link");
  EXPECT_EQ(output.data.size(), static_cast<size_t>(output.width) * output.point_step);
  pcl::PointCloud<PointXYZIRC> result;
  pcl::fromROSMsg(output, result);
  return result;
}
}  // namespace

TEST(CropBoxFilterTest, KeepsPointsInsideBoxWithAllFields)
{
  // Act
  const auto result =
    run_filter({2.0F, 0.5F, std::numeric_limits<float>::quiet_NaN(), -0.5F}, false, {});

  // Assert
  ASSERT_EQ(result.size(), 2U);
  EXPECT_FLOAT_EQ(result[0].x, 0.5F);
  EXPECT_EQ(result[0].channel, 1U);
  EXPECT_EQ(result[0].intensity, 11U);
  EXPECT_FLOAT_EQ(result[1].x, -0.5F);
  EXPECT_EQ(result[1].channel, 3U);
  EXPECT_EQ(result[1].intensity, 13U);
}

TEST(CropBoxFilterTest, OutputsTransformedPointsOutsideBoxWhenNegative)
{
  // Arrange
  TransformInfo transform_info;
  transform_info.eigen_transform.topRightCorner<3, 1>() << 1.0F, 2.0F, 3.0F;
  transform_info.need_transform = true;

  // Act
  const auto result = run_filter({0.0F, 4.0F}, true, transform_info);

  // Assert: both points are outside the box after the transform, and only x, y and z changed
  ASSERT_EQ(result.size(), 2U);
  for (size_t i = 0; i < result.size(); ++i) {
    EXPECT_FLOAT_EQ(result[i].x, i == 0 ? 1.0F : 5.0F);
    EXPECT_FLOAT_EQ(result[i].y, 2.25F);
    EXPECT_FLOAT_EQ(result[i].z, 3.5F);
    EXPECT_EQ(result[i].intensity, 10U + i);
    EXPECT_EQ(result[i].return_type, 1U);
    EXPECT_EQ(result[i].channel, i);
  }
}

TEST(CropBoxFilterTest, OutputIsEmptyWhenNoPointIsKept)
{
  EXPECT_TRUE(run_filter({2.0F, 3.0F}, false, {}).empty());
  EXPECT_TRUE(run_filter({}, false, {}).empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
