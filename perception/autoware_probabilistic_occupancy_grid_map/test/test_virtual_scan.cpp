// Copyright 2026 The Autoware Contributors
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

#include "virtual_scan/virtual_scan.hpp"

#include <autoware/point_types/types.hpp>

#include <sensor_msgs/msg/point_field.hpp>

#include <gtest/gtest.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using autoware::occupancy_grid_map::build_virtual_scan;
using autoware::occupancy_grid_map::VirtualScanParams;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

struct Xyz
{
  float x;
  float y;
  float z;
};

// The name "nan" is taken by a function of <cmath> in the global namespace.
constexpr float float_nan = std::numeric_limits<float>::quiet_NaN();
constexpr float float_inf = std::numeric_limits<float>::infinity();

// The values of config/virtual_scan.param.yaml.
VirtualScanParams default_params()
{
  VirtualScanParams params{};
  params.min_height = 0.0;
  params.max_height = 2.0;
  params.angle_min = -3.141592;
  params.angle_max = 3.141592;
  params.angle_increment = 0.00349065850;
  params.scan_time = 0.0;
  params.range_min = 1.0;
  params.range_max = 200.0;
  params.use_inf = true;
  params.inf_epsilon = 1.0;
  return params;
}

// A point in the middle of a bin of the default parameters, so that a rounding error cannot move
// it to the next bin.
Xyz bin_center(const std::size_t bin, const double range, const float z)
{
  const VirtualScanParams params = default_params();
  const double angle = params.angle_min + (static_cast<double>(bin) + 0.5) * params.angle_increment;
  return {
    static_cast<float>(range * std::cos(angle)), static_cast<float>(range * std::sin(angle)), z};
}

template <typename PointT>
PointCloud2 make_cloud(const std::vector<Xyz> & points)
{
  pcl::PointCloud<PointT> pcl_cloud;
  for (const auto & point : points) {
    PointT pcl_point{};
    pcl_point.x = point.x;
    pcl_point.y = point.y;
    pcl_point.z = point.z;
    pcl_cloud.push_back(pcl_point);
  }
  PointCloud2 cloud;
  pcl::toROSMsg(pcl_cloud, cloud);
  cloud.header.frame_id = "base_link";
  cloud.header.stamp.sec = 12;
  cloud.header.stamp.nanosec = 345;
  return cloud;
}

PointField make_field(const std::string & name, const std::uint32_t offset)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = PointField::FLOAT32;
  field.count = 1;
  return field;
}

void write_xyz(PointCloud2 & cloud, const std::size_t offset, const Xyz & point)
{
  std::memcpy(&cloud.data[offset], &point, sizeof(point));
}

// The bins that hold a return, with their ranges.
std::map<std::size_t, float> returns_of(const LaserScan & scan)
{
  std::map<std::size_t, float> returns;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    if (scan.ranges[i] != float_inf) {
      returns[i] = scan.ranges[i];
    }
  }
  return returns;
}

void expect_single_return(const LaserScan & scan, const std::size_t bin, const float range)
{
  const auto returns = returns_of(scan);
  ASSERT_EQ(returns.size(), 1U);
  ASSERT_EQ(returns.count(bin), 1U);
  EXPECT_NEAR(returns.at(bin), range, 1e-4);
}

template <typename PointT>
void expect_layout_is_read(const std::optional<std::uint32_t> expected_point_step)
{
  const PointCloud2 cloud =
    make_cloud<PointT>({bin_center(100, 10.0, 0.5), bin_center(900, 20.0, 1.0)});
  if (expected_point_step) {
    ASSERT_EQ(cloud.point_step, *expected_point_step);
  }

  const LaserScan scan = build_virtual_scan(cloud, default_params());

  const auto returns = returns_of(scan);
  ASSERT_EQ(returns.size(), 2U);
  ASSERT_EQ(returns.count(100), 1U);
  ASSERT_EQ(returns.count(900), 1U);
  EXPECT_NEAR(returns.at(100), 10.0, 1e-4);
  EXPECT_NEAR(returns.at(900), 20.0, 1e-4);
}
}  // namespace

TEST(VirtualScan, EmptyCloudGivesScanOfInfinity)
{
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>({});
  const VirtualScanParams params = default_params();

  const LaserScan scan = build_virtual_scan(cloud, params);

  EXPECT_EQ(scan.header, cloud.header);
  EXPECT_EQ(scan.angle_min, static_cast<float>(params.angle_min));
  EXPECT_EQ(scan.angle_max, static_cast<float>(params.angle_max));
  EXPECT_EQ(scan.angle_increment, static_cast<float>(params.angle_increment));
  EXPECT_EQ(scan.time_increment, 0.0f);
  EXPECT_EQ(scan.scan_time, 0.0f);
  EXPECT_EQ(scan.range_min, 1.0f);
  EXPECT_EQ(scan.range_max, 200.0f);
  EXPECT_TRUE(scan.intensities.empty());
  ASSERT_EQ(scan.ranges.size(), 1800U);
  for (const float range : scan.ranges) {
    EXPECT_EQ(range, float_inf);
  }
}

TEST(VirtualScan, EmptyBinHoldsRangeMaxPlusEpsilonWithoutInf)
{
  VirtualScanParams params = default_params();
  params.use_inf = false;
  params.inf_epsilon = 1.5;
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>({bin_center(42, 10.0, 1.0)});

  const LaserScan scan = build_virtual_scan(cloud, params);

  ASSERT_EQ(scan.ranges.size(), 1800U);
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    if (i == 42) {
      EXPECT_NEAR(scan.ranges[i], 10.0, 1e-4);
    } else {
      EXPECT_EQ(scan.ranges[i], 201.5f);
    }
  }
}

TEST(VirtualScan, NearestPointWinsInBin)
{
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>(
    {bin_center(300, 30.0, 1.0), bin_center(300, 10.0, 1.0), bin_center(300, 20.0, 1.0)});

  const LaserScan scan = build_virtual_scan(cloud, default_params());

  expect_single_return(scan, 300, 10.0f);
}

TEST(VirtualScan, HeightLimitsAreInclusive)
{
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>(
    {bin_center(10, 5.0, -0.01f), bin_center(20, 5.0, 2.01f), bin_center(30, 5.0, 0.0f),
     bin_center(40, 5.0, 2.0f)});

  const LaserScan scan = build_virtual_scan(cloud, default_params());

  const auto returns = returns_of(scan);
  EXPECT_EQ(returns.size(), 2U);
  EXPECT_EQ(returns.count(30), 1U);
  EXPECT_EQ(returns.count(40), 1U);
}

TEST(VirtualScan, RangeOutsideLimitsIsSkipped)
{
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>(
    {bin_center(10, 0.9, 1.0), bin_center(20, 200.1, 1.0), bin_center(30, 1.1, 1.0),
     bin_center(40, 199.9, 1.0)});

  const LaserScan scan = build_virtual_scan(cloud, default_params());

  const auto returns = returns_of(scan);
  ASSERT_EQ(returns.size(), 2U);
  ASSERT_EQ(returns.count(30), 1U);
  ASSERT_EQ(returns.count(40), 1U);
  EXPECT_NEAR(returns.at(30), 1.1, 1e-4);
  EXPECT_NEAR(returns.at(40), 199.9, 1e-4);
}

TEST(VirtualScan, RangeLimitsAreInclusive)
{
  VirtualScanParams params = default_params();
  params.range_min = 3.0;
  params.range_max = 4.0;
  // hypot(0, 3) and hypot(0, -4) are exact.
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>({{0.0f, 3.0f, 1.0f}, {0.0f, -4.0f, 1.0f}});

  const LaserScan scan = build_virtual_scan(cloud, params);

  const auto returns = returns_of(scan);
  ASSERT_EQ(returns.size(), 2U);
  EXPECT_EQ(returns.begin()->second, 4.0f);
  EXPECT_EQ(returns.rbegin()->second, 3.0f);
}

TEST(VirtualScan, AngleOutsideLimitsIsSkipped)
{
  VirtualScanParams params = default_params();
  params.angle_min = -1.0;
  params.angle_max = 0.9;
  params.angle_increment = 0.5;
  // The two points next to the limits are nearer than the points of bin 0 and bin 2. Without the
  // angle check, the first one gets the index 0, because -0.5 truncates to 0, and the second one
  // gets the index 3, because bin 3 ends at 1.0 rad.
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>(
    {{-5.0f, 1.0f, 1.0f},    // behind, on the left
     {-5.0f, -1.0f, 1.0f},   // behind, on the right
     {0.0f, 5.0f, 1.0f},     // 90 degrees
     {1.0f, -3.0f, 1.0f},    // -1.249 rad, less than one bin below angle_min
     {2.0f, 3.0f, 1.0f},     // 0.983 rad, above angle_max
     {5.0f, -4.0f, 1.0f},    // -0.675 rad, bin 0
     {10.0f, 2.0f, 1.0f}});  // 0.197 rad, bin 2

  const LaserScan scan = build_virtual_scan(cloud, params);

  ASSERT_EQ(scan.ranges.size(), 4U);
  EXPECT_NEAR(scan.ranges[0], std::hypot(5.0, 4.0), 1e-4);
  EXPECT_EQ(scan.ranges[1], float_inf);
  EXPECT_NEAR(scan.ranges[2], std::hypot(10.0, 2.0), 1e-4);
  EXPECT_EQ(scan.ranges[3], float_inf);
}

TEST(VirtualScan, NanAndInfinitePointsAreSkipped)
{
  const Xyz valid = bin_center(500, 8.0, 1.0);
  const PointCloud2 cloud = make_cloud<pcl::PointXYZ>(
    {{float_nan, 5.0f, 1.0f},
     {5.0f, float_nan, 1.0f},
     {5.0f, 5.0f, float_nan},
     {float_inf, 5.0f, 1.0f},
     {5.0f, -float_inf, 1.0f},
     {5.0f, 5.0f, float_inf},
     valid});

  const LaserScan scan = build_virtual_scan(cloud, default_params());

  expect_single_return(scan, 500, 8.0f);
}

TEST(VirtualScan, PointOnAngleMaxIsNotWrittenPastTheLastBin)
{
  // atan2 returns the float32 value of pi for a point on the -x axis. With these limits the
  // angle span is exactly 8 increments, so that point gets the index 8 of an 8 bin scan.
  // A write to index 8 does not change the 8 ranges, so only a build with AddressSanitizer makes
  // this test fail on it.
  const double pi = static_cast<double>(static_cast<float>(M_PI));
  VirtualScanParams params = default_params();
  params.angle_min = -pi;
  params.angle_max = pi;
  params.angle_increment = pi / 4.0;
  const PointCloud2 on_angle_max = make_cloud<pcl::PointXYZ>({{-5.0f, 0.0f, 1.0f}});
  const PointCloud2 on_angle_min = make_cloud<pcl::PointXYZ>({{-5.0f, -0.0f, 1.0f}});

  const LaserScan scan_max = build_virtual_scan(on_angle_max, params);
  const LaserScan scan_min = build_virtual_scan(on_angle_min, params);

  ASSERT_EQ(scan_max.ranges.size(), 8U);
  EXPECT_TRUE(returns_of(scan_max).empty());
  ASSERT_EQ(scan_min.ranges.size(), 8U);
  expect_single_return(scan_min, 0, 5.0f);
}

TEST(VirtualScan, PclPointXYZLayoutIsRead)
{
  // The point_step of the PCL types depends on the PCL version: PCL 1.15 (Lyrical) packs them
  // without the padding of the struct.
  expect_layout_is_read<pcl::PointXYZ>(std::nullopt);
}

TEST(VirtualScan, PclPointXYZILayoutIsRead)
{
  expect_layout_is_read<pcl::PointXYZI>(std::nullopt);
}

TEST(VirtualScan, AutowarePointXYZIRCLayoutIsRead)
{
  expect_layout_is_read<autoware::point_types::PointXYZIRC>(16);
}

TEST(VirtualScan, AutowarePointXYZIRCAEDTLayoutIsRead)
{
  expect_layout_is_read<autoware::point_types::PointXYZIRCAEDT>(32);
}

TEST(VirtualScan, OrganizedCloudWithRowPaddingIsRead)
{
  // 2 rows of 2 points. A point is 4 bytes of other data, then x, y and z. Each row ends with
  // 12 bytes of padding, so a reader that ignores row_step gets wrong values for the second row.
  PointCloud2 cloud;
  cloud.header.frame_id = "base_link";
  cloud.height = 2;
  cloud.width = 2;
  cloud.point_step = 16;
  cloud.row_step = 2 * 16 + 12;
  cloud.is_bigendian = false;
  cloud.fields = {make_field("x", 4), make_field("y", 8), make_field("z", 12)};
  cloud.data.assign(cloud.height * cloud.row_step, 0xFF);
  write_xyz(cloud, 0 * cloud.row_step + 0 * cloud.point_step + 4, bin_center(100, 10.0, 1.0));
  write_xyz(cloud, 0 * cloud.row_step + 1 * cloud.point_step + 4, bin_center(200, 20.0, 1.0));
  write_xyz(cloud, 1 * cloud.row_step + 0 * cloud.point_step + 4, bin_center(300, 30.0, 1.0));
  write_xyz(cloud, 1 * cloud.row_step + 1 * cloud.point_step + 4, bin_center(400, 40.0, 1.0));

  const LaserScan scan = build_virtual_scan(cloud, default_params());

  const auto returns = returns_of(scan);
  ASSERT_EQ(returns.size(), 4U);
  ASSERT_EQ(returns.count(100) + returns.count(200) + returns.count(300) + returns.count(400), 4U);
  EXPECT_NEAR(returns.at(100), 10.0, 1e-4);
  EXPECT_NEAR(returns.at(200), 20.0, 1e-4);
  EXPECT_NEAR(returns.at(300), 30.0, 1e-4);
  EXPECT_NEAR(returns.at(400), 40.0, 1e-4);
}

TEST(VirtualScan, NonFloat32FieldIsRejected)
{
  PointCloud2 cloud = make_cloud<pcl::PointXYZ>({bin_center(100, 10.0, 1.0)});
  cloud.fields[0].datatype = PointField::FLOAT64;

  EXPECT_THROW(build_virtual_scan(cloud, default_params()), std::invalid_argument);
}

TEST(VirtualScan, MissingFieldIsRejected)
{
  PointCloud2 cloud = make_cloud<pcl::PointXYZ>({bin_center(100, 10.0, 1.0)});
  cloud.fields.pop_back();

  EXPECT_THROW(build_virtual_scan(cloud, default_params()), std::invalid_argument);
}

TEST(VirtualScan, FieldOutsidePointStepIsRejected)
{
  PointCloud2 cloud = make_cloud<pcl::PointXYZ>({bin_center(100, 10.0, 1.0)});
  cloud.fields[2].offset = cloud.point_step - 2;

  EXPECT_THROW(build_virtual_scan(cloud, default_params()), std::invalid_argument);
}

TEST(VirtualScan, BigEndianCloudIsRejected)
{
  PointCloud2 cloud = make_cloud<pcl::PointXYZ>({bin_center(100, 10.0, 1.0)});
  cloud.is_bigendian = true;

  EXPECT_THROW(build_virtual_scan(cloud, default_params()), std::invalid_argument);
}

TEST(VirtualScan, DataShorterThanTheSizeFieldsIsRejected)
{
  PointCloud2 short_data = make_cloud<pcl::PointXYZ>({bin_center(100, 10.0, 1.0)});
  short_data.data.pop_back();
  PointCloud2 short_row = make_cloud<pcl::PointXYZ>({bin_center(100, 10.0, 1.0)});
  short_row.row_step = short_row.point_step - 1;

  EXPECT_THROW(build_virtual_scan(short_data, default_params()), std::invalid_argument);
  EXPECT_THROW(build_virtual_scan(short_row, default_params()), std::invalid_argument);
}

TEST(VirtualScan, TransformIsAppliedBeforeTheFilters)
{
  // A rotation of 90 degrees around z, then a translation: (x, y, z) becomes
  // (1 - y, 2 + x, z + 0.5).
  const Eigen::Affine3f cloud_to_scan =
    Eigen::Translation3f(1.0f, 2.0f, 0.5f) *
    Eigen::AngleAxisf(static_cast<float>(M_PI_2), Eigen::Vector3f::UnitZ());
  // The second point is inside the height limits before the transform and outside after it. The
  // third point is the opposite.
  const PointCloud2 cloud =
    make_cloud<pcl::PointXYZ>({{10.0f, 0.0f, 0.0f}, {0.0f, 20.0f, 1.8f}, {-10.0f, 0.0f, -0.4f}});

  const LaserScan transformed = build_virtual_scan(cloud, default_params(), cloud_to_scan);
  const LaserScan untransformed = build_virtual_scan(cloud, default_params());

  // atan2(12, 1) is 85.24 degrees and atan2(-8, 1) is -82.87 degrees. A bin is 0.2 degrees wide
  // and bin 0 starts at -180 degrees.
  const auto returns = returns_of(transformed);
  ASSERT_EQ(returns.size(), 2U);
  ASSERT_EQ(returns.count(1326), 1U);
  ASSERT_EQ(returns.count(485), 1U);
  EXPECT_NEAR(returns.at(1326), std::hypot(1.0, 12.0), 1e-4);
  EXPECT_NEAR(returns.at(485), std::hypot(1.0, 8.0), 1e-4);
  EXPECT_EQ(returns_of(untransformed).size(), 2U);
}
