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

#include "autoware/pointcloud_preprocessor/downsample_filter/voxel_grid_downsample_filter_node.hpp"

#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <limits>
#include <memory>

using autoware::point_types::PointXYZIRC;
using autoware::pointcloud_preprocessor::TransformInfo;
using autoware::pointcloud_preprocessor::VoxelGridDownsampleFilterComponent;
using sensor_msgs::msg::PointCloud2;

// Subclass to expose the protected filter for testing
class VoxelGridDownsampleFilterComponentPublic : public VoxelGridDownsampleFilterComponent
{
public:
  using VoxelGridDownsampleFilterComponent::faster_filter;
  using VoxelGridDownsampleFilterComponent::VoxelGridDownsampleFilterComponent;
};

namespace
{
std::shared_ptr<VoxelGridDownsampleFilterComponentPublic> make_node()
{
  return std::make_shared<VoxelGridDownsampleFilterComponentPublic>(
    rclcpp::NodeOptions()
      .append_parameter_override("voxel_size_x", 1.0)
      .append_parameter_override("voxel_size_y", 1.0)
      .append_parameter_override("voxel_size_z", 1.0)
      .append_parameter_override("input_frame", "base_link"));
}

// Two points in one voxel, with an intensity other than 1, in "sensor".
PointCloud2::ConstSharedPtr make_input()
{
  pcl::PointCloud<PointXYZIRC> cloud;
  for (const float x : {0.2F, 0.4F}) {
    PointXYZIRC p;
    p.x = x;
    p.y = 0.5F;
    p.z = 0.5F;
    p.intensity = 10U;
    p.return_type = 1U;
    p.channel = 0U;
    cloud.push_back(p);
  }
  auto msg = std::make_shared<PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "sensor";
  return msg;
}
}  // namespace

TEST(VoxelGridDownsampleFilterTest, TransformsCentroidToInputFrame)
{
  // Arrange
  auto node = make_node();
  TransformInfo transform_info;
  transform_info.eigen_transform.topRightCorner<3, 1>() << 1.0F, 2.0F, 3.0F;
  transform_info.need_transform = true;

  // Act
  PointCloud2 output;
  node->faster_filter(make_input(), nullptr, output, transform_info);

  // Assert
  EXPECT_EQ(output.header.frame_id, "base_link");
  pcl::PointCloud<PointXYZIRC> result;
  pcl::fromROSMsg(output, result);
  ASSERT_EQ(result.size(), 1U);
  // The centroid (0.3, 0.5, 0.5) moved by the translation, which must not be scaled by the
  // intensity.
  EXPECT_FLOAT_EQ(result[0].x, 1.3F);
  EXPECT_FLOAT_EQ(result[0].y, 2.5F);
  EXPECT_FLOAT_EQ(result[0].z, 3.5F);
  EXPECT_EQ(result[0].intensity, 10U);
}

TEST(VoxelGridDownsampleFilterTest, KeepsInputFrameWithoutTransform)
{
  // Arrange
  auto node = make_node();

  // Act
  PointCloud2 output;
  node->faster_filter(make_input(), nullptr, output, TransformInfo{});

  // Assert
  EXPECT_EQ(output.header.frame_id, "sensor");
  pcl::PointCloud<PointXYZIRC> result;
  pcl::fromROSMsg(output, result);
  ASSERT_EQ(result.size(), 1U);
  EXPECT_FLOAT_EQ(result[0].x, 0.3F);
  EXPECT_FLOAT_EQ(result[0].y, 0.5F);
  EXPECT_FLOAT_EQ(result[0].z, 0.5F);
}

TEST(VoxelGridDownsampleFilterTest, DropsPointsWithNonFiniteCoordinate)
{
  auto node = make_node();
  for (const float invalid :
       {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
    for (const auto axis : {&PointXYZIRC::x, &PointXYZIRC::y, &PointXYZIRC::z}) {
      // Arrange: the two valid points and one point where a single coordinate is not finite
      pcl::PointCloud<PointXYZIRC> cloud;
      pcl::fromROSMsg(*make_input(), cloud);
      PointXYZIRC p = cloud.front();
      p.*axis = invalid;
      cloud.push_back(p);
      auto input = std::make_shared<PointCloud2>();
      pcl::toROSMsg(cloud, *input);
      SCOPED_TRACE(testing::Message() << "point (" << p.x << ", " << p.y << ", " << p.z << ")");

      // Act
      PointCloud2 output;
      node->faster_filter(input, nullptr, output, TransformInfo{});

      // Assert: the same centroid as without that point
      pcl::PointCloud<PointXYZIRC> result;
      pcl::fromROSMsg(output, result);
      EXPECT_EQ(result.size(), 1U);
      for (const auto & centroid : result) {
        EXPECT_FLOAT_EQ(centroid.x, 0.3F);
        EXPECT_FLOAT_EQ(centroid.y, 0.5F);
        EXPECT_FLOAT_EQ(centroid.z, 0.5F);
      }
    }
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
