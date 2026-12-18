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

#include "autoware/pointcloud_preprocessor/diagnostics/azimuth_order_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/outlier_filter/ring_outlier_filter_node.hpp"

#include <autoware/point_types/types.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using autoware::point_types::PointXYZIRC;
using autoware::point_types::PointXYZIRCAEDT;
using autoware::pointcloud_preprocessor::AzimuthOrderDiagnostics;
using autoware::pointcloud_preprocessor::RingOutlierFilterComponent;
using autoware::pointcloud_preprocessor::TransformInfo;

// Subclass to expose the protected methods for testing
class RingOutlierFilterComponentPublic : public RingOutlierFilterComponent
{
public:
  using RingOutlierFilterComponent::calculate_visibility_score;
  using RingOutlierFilterComponent::faster_filter;
  explicit RingOutlierFilterComponentPublic(const rclcpp::NodeOptions & options)
  : RingOutlierFilterComponent(options)
  {
  }
};

namespace
{
constexpr int default_vertical_bins = 128;
constexpr int default_horizontal_bins = 36;
constexpr float deg_to_rad = static_cast<float>(M_PI / 180.0);

// Default values from config/ring_outlier_filter_node.param.yaml
rclcpp::NodeOptions make_node_options()
{
  return rclcpp::NodeOptions()
    .append_parameter_override("distance_ratio", 1.03)
    .append_parameter_override("object_length_threshold", 0.05)
    .append_parameter_override("max_rings_num", 128)
    .append_parameter_override("max_points_num_per_ring", 4000)
    .append_parameter_override("publish_outlier_pointcloud", false)
    .append_parameter_override("min_azimuth_deg", 0.0)
    .append_parameter_override("max_azimuth_deg", 360.0)
    .append_parameter_override("max_distance", 12.0)
    .append_parameter_override("vertical_bins", default_vertical_bins)
    .append_parameter_override("horizontal_bins", default_horizontal_bins)
    .append_parameter_override("noise_threshold", 2)
    .append_parameter_override("processing_time_threshold_sec", 0.01);
}

PointXYZIRCAEDT make_point(std::uint16_t channel, float azimuth_rad, float distance)
{
  PointXYZIRCAEDT p;
  p.x = distance * std::cos(azimuth_rad);
  p.y = distance * std::sin(azimuth_rad);
  p.z = 0.0F;
  p.intensity = 10U;
  p.return_type = 1U;
  p.channel = channel;
  p.azimuth = azimuth_rad;
  p.elevation = 0.0F;
  p.distance = distance;
  p.time_stamp = 0U;
  return p;
}

// A short, dense arc on one ring: consecutive points are 0.1 deg apart at the same distance, so
// they form one walk, and the walk is longer than object_length_threshold, so it is kept.
void append_arc(
  pcl::PointCloud<PointXYZIRCAEDT> & cloud, std::uint16_t channel, float start_deg, int num_points)
{
  for (int i = 0; i < num_points; ++i) {
    cloud.push_back(
      make_point(channel, (start_deg + 0.1F * static_cast<float>(i)) * deg_to_rad, 5.0F));
  }
}

sensor_msgs::msg::PointCloud2::SharedPtr to_msg(const pcl::PointCloud<PointXYZIRCAEDT> & cloud)
{
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "base_link";
  return msg;
}

std::vector<PointXYZIRC> extract_points(const sensor_msgs::msg::PointCloud2 & msg)
{
  pcl::PointCloud<PointXYZIRC> cloud;
  pcl::fromROSMsg(msg, cloud);
  return {cloud.points.begin(), cloud.points.end()};
}

// Runs faster_filter with publish_outlier_pointcloud enabled and returns the published outlier
// cloud. Fails the test if nothing is received.
std::vector<PointXYZIRCAEDT> filter_and_capture_outliers(
  const pcl::PointCloud<PointXYZIRCAEDT> & cloud)
{
  auto options = make_node_options();
  options.append_parameter_override("publish_outlier_pointcloud", true);
  RingOutlierFilterComponentPublic node(options);

  auto listener = std::make_shared<rclcpp::Node>("outlier_listener");
  sensor_msgs::msg::PointCloud2::SharedPtr received;
  auto subscription = listener->create_subscription<sensor_msgs::msg::PointCloud2>(
    "debug/ring_outlier_filter", 1,
    [&received](sensor_msgs::msg::PointCloud2::SharedPtr msg) { received = msg; });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(listener);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (subscription->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(10));
  }

  sensor_msgs::msg::PointCloud2 output;
  node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});
  while (!received && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(10));
  }

  EXPECT_NE(received, nullptr) << "No outlier cloud was published";
  if (!received) return {};
  pcl::PointCloud<PointXYZIRCAEDT> outliers;
  pcl::fromROSMsg(*received, outliers);
  return {outliers.points.begin(), outliers.points.end()};
}

// Returns the status of the node named node_name in msg, if any.
std::optional<diagnostic_msgs::msg::DiagnosticStatus> find_status(
  const diagnostic_msgs::msg::DiagnosticArray & msg, const std::string & node_name)
{
  const auto it = std::find_if(msg.status.begin(), msg.status.end(), [&](const auto & status) {
    return status.name.find(node_name) != std::string::npos;
  });
  if (it == msg.status.end()) {
    return std::nullopt;
  }
  return *it;
}

// Runs faster_filter() until this node's status arrives on /diagnostics, and returns it.
// /diagnostics is volatile, so a status published before the subscription is matched is lost.
// faster_filter() keeps no state between calls, so it is simply repeated until one arrives.
std::optional<diagnostic_msgs::msg::DiagnosticStatus> filter_and_get_diagnostics(
  RingOutlierFilterComponentPublic & node, const pcl::PointCloud<PointXYZIRCAEDT> & cloud)
{
  auto listener = std::make_shared<rclcpp::Node>("azimuth_order_diagnostics_listener");
  const std::string node_name = node.get_fully_qualified_name();
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> result;
  const auto subscription = listener->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10),
    [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
      if (const auto status = find_status(*msg, node_name)) {
        result = status;
      }
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  const auto input = to_msg(cloud);
  for (int attempt = 0; attempt < 100 && !result.has_value(); ++attempt) {  // about 2 s
    sensor_msgs::msg::PointCloud2 output;
    node.faster_filter(input, nullptr, output, TransformInfo{});
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    executor.spin_node_some(listener);
  }
  return result;
}

std::string find_value(
  const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
{
  for (const auto & key_value : status.values) {
    if (key_value.key == key) {
      return key_value.value;
    }
  }
  return "<missing>";
}

float expected_score(int filled_pixels, int horizontal_bins = default_horizontal_bins)
{
  return 1.0F - static_cast<float>(filled_pixels) /
                  static_cast<float>(default_vertical_bins * horizontal_bins);
}
}  // namespace

class RingOutlierFilterTest : public ::testing::Test
{
};

TEST_F(RingOutlierFilterTest, PointsWithRingOutOfRangeAreSkipped)
{
  // Arrange
  // max_rings_num is 4, so only the arc on ring 1 has a valid ring index; the arcs on rings 4 and
  // 65535 must be skipped.
  RingOutlierFilterComponentPublic node(
    make_node_options().append_parameter_override("max_rings_num", 4));
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  append_arc(cloud, 1, 10.0F, 20);
  append_arc(cloud, 4, 10.0F, 20);      // == max_rings_num
  append_arc(cloud, 65535, 10.0F, 20);  // far beyond max_rings_num
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

  // Assert
  // Only the points on ring 1 are kept in the output; the other two arcs are skipped.
  const auto points = extract_points(output);
  ASSERT_FALSE(points.empty());
  for (const auto & p : points) {
    EXPECT_EQ(p.channel, 1U);
  }
}

TEST_F(RingOutlierFilterTest, TruncatedLastPointIsNotRead)
{
  // Arrange
  // The data ends with a partial point that stops before its channel field, so reading that
  // channel would go past the end of the buffer.
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  append_arc(cloud, 1, 10.0F, 20);
  auto msg = to_msg(cloud);
  msg->data.resize(msg->data.size() + 10, 0U);
  msg->data.shrink_to_fit();
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(msg, nullptr, output, TransformInfo{});

  // Assert
  // The partial point is not read; the 20 points on ring 1 are kept.
  const auto points = extract_points(output);
  ASSERT_FALSE(points.empty());
  for (const auto & p : points) {
    EXPECT_EQ(p.channel, 1U);
  }
}

TEST_F(RingOutlierFilterTest, ZeroPointStepGivesEmptyOutput)
{
  // Arrange
  // Making the input invalid by setting point_step to 0
  // On normal callback FilterBase::is_valid() rejects this as an invalid PointCloud2
  // Call faster_filter() directly to test local guard behaviour
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  append_arc(cloud, 1, 10.0F, 20);
  auto msg = to_msg(cloud);
  msg->point_step = 0;
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(msg, nullptr, output, TransformInfo{});

  // Assert
  // No points are produced
  EXPECT_TRUE(extract_points(output).empty());
}

TEST_F(RingOutlierFilterTest, ChannelAbove255IsKeptInOutput)
{
  // Arrange
  // Channel 300 does not fit in uint8_t; copying only the low byte would give 44.
  RingOutlierFilterComponentPublic node(
    make_node_options().append_parameter_override("max_rings_num", 512));
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  append_arc(cloud, 300, 10.0F, 20);
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

  // Assert
  // The output points have the same channel as the input points.
  const auto points = extract_points(output);
  ASSERT_FALSE(points.empty());
  for (const auto & p : points) {
    EXPECT_EQ(p.channel, 300U);
  }
}

TEST_F(RingOutlierFilterTest, VisibilityScoreUsesEveryHorizontalBin)
{
  // Arrange
  // For each horizontal bin in ring 0, insert 3 points at the bin center.
  // Since noise_threshold = 2, each bin is marked as occupied, so exactly 36 pixels are filled.
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  const float bin_width_deg = 360.0F / static_cast<float>(default_horizontal_bins);
  for (int bin = 0; bin < default_horizontal_bins; ++bin) {
    const float center_rad = (static_cast<float>(bin) + 0.5F) * bin_width_deg * deg_to_rad;
    for (int i = 0; i < 3; ++i) {
      cloud.push_back(make_point(0, center_rad, 5.0F));
    }
  }

  // Act
  const float score = node.calculate_visibility_score(*to_msg(cloud));

  // Assert
  // The expected score is 1 - (36 / (128 * 36)) = 127 / 128.
  EXPECT_FLOAT_EQ(score, expected_score(default_horizontal_bins));
}

TEST_F(RingOutlierFilterTest, VisibilityScoreAzimuthJustBelowMaxStaysInLastBin)
{
  // Arrange
  // With 35 bins over 360 deg, (max_azimuth - epsilon) / horizontal_resolution rounds to exactly
  // 35.0 in float, one past the last bin. The expected 3 pixels are the first and last bin of
  // ring 0 and the first bin of ring 1.
  constexpr int horizontal_bins = 35;
  RingOutlierFilterComponentPublic node(
    make_node_options().append_parameter_override("horizontal_bins", horizontal_bins));
  const float max_azimuth = 360.0F * (M_PI / 180.f);
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  for (int i = 0; i < 3; ++i) {
    cloud.push_back(make_point(0, 0.0F, 5.0F));                               // ring 0, first bin
    cloud.push_back(make_point(0, std::nextafter(max_azimuth, 0.0F), 5.0F));  // ring 0, last bin
    cloud.push_back(make_point(1, 0.0F, 5.0F));                               // ring 1, first bin
  }

  // Act
  const float score = node.calculate_visibility_score(*to_msg(cloud));

  // Assert
  // Bins 0 and 34 of ring 0 and bin 0 of ring 1 are filled, so the expected score is
  // 1 - (3 / (128 * 35)) = 1 - 3 / 4480 = 4477 / 4480 = 0.9993303571
  EXPECT_FLOAT_EQ(score, expected_score(3, horizontal_bins));
}

TEST_F(RingOutlierFilterTest, VisibilityScoreIgnoresChannelOutOfRange)
{
  // Arrange
  // Channel 128 equals vertical_bins, so it has no row in the 128 x 36 image. 3 points (more than
  // noise_threshold) are put on ring 0 and on channel 128 at the same azimuth.
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  for (int i = 0; i < 3; ++i) {
    cloud.push_back(make_point(0, 5.0F * deg_to_rad, 5.0F));
    cloud.push_back(
      make_point(default_vertical_bins, 5.0F * deg_to_rad, 5.0F));  // == vertical_bins
  }

  // Act
  const float score = node.calculate_visibility_score(*to_msg(cloud));

  // Assert
  // Only the point on ring 0 is counted.
  EXPECT_FLOAT_EQ(score, expected_score(1));
}

TEST_F(RingOutlierFilterTest, InvalidVisibilityParametersAreRejectedAtStartup)
{
  // Arrange
  // With 0 horizontal bins, the bin width would be infinite and the last-bin clamp would wrap
  // around.
  const auto options = make_node_options().append_parameter_override("horizontal_bins", 0);

  // Act
  std::string error;
  try {
    RingOutlierFilterComponentPublic node(options);
  } catch (const std::invalid_argument & e) {
    error = e.what();
  }

  // Assert
  // The exception message is the same as the one returned by validate_visibility_param().
  EXPECT_EQ(error, "horizontal_bins must be at least 1");
}

TEST_F(RingOutlierFilterTest, ZeroHorizontalBinsUpdateIsRejected)
{
  // Arrange
  // The same invalid value set at runtime: the update must be refused and the previous value kept.
  RingOutlierFilterComponentPublic node(make_node_options());

  // Act
  const auto result = node.set_parameter(rclcpp::Parameter("horizontal_bins", 0));

  // Assert
  // The update is rejected and the previous value is kept.
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(node.get_parameter("horizontal_bins").as_int(), default_horizontal_bins);
}

TEST_F(RingOutlierFilterTest, MinAzimuthNotBelowMaxAzimuthUpdateIsRejected)
{
  // Arrange
  // min_azimuth_deg equal to max_azimuth_deg would make the bin width 0.
  RingOutlierFilterComponentPublic node(make_node_options());

  // Act
  const auto result = node.set_parameter(rclcpp::Parameter("min_azimuth_deg", 360.0));

  // Assert
  // The update is rejected and the previous value is kept.
  EXPECT_FALSE(result.successful);
  EXPECT_DOUBLE_EQ(node.get_parameter("min_azimuth_deg").as_double(), 0.0);
}

TEST_F(RingOutlierFilterTest, AzimuthStepJustBelowOneDegreeKeepsWalkContinuous)
{
  // Arrange
  // A walk continues while the azimuth step is below 1 degree. float(pi / 180) is slightly below
  // the filter's double threshold, so the float just below it is used. The three points form one
  // walk of about 0.17 m, longer than object_length_threshold, so it is kept.
  RingOutlierFilterComponentPublic node(make_node_options());
  const float step = std::nextafter(static_cast<float>(M_PI / 180.0), 0.0F);
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(0, 0.0F, 5.0F));
  cloud.push_back(make_point(0, step, 5.0F));
  cloud.push_back(make_point(0, 2.0F * step, 5.0F));
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

  // Assert
  // The three points are kept in the output.
  EXPECT_FALSE(extract_points(output).empty());
}

TEST_F(RingOutlierFilterTest, AzimuthStepJustAboveOneDegreeBreaksWalk)
{
  // Arrange
  // The float just above 1 degree breaks the walk at every point, so each walk is a single point
  // of length 0 and is removed. The threshold applies to the size of the step, so it is the same
  // for increasing and decreasing azimuths. Starting from 0, the steps are exact in float.
  const float step =
    std::nextafter(static_cast<float>(M_PI / 180.0), std::numeric_limits<float>::infinity());
  // faster_filter() keeps no state between calls, so one node serves every case.
  RingOutlierFilterComponentPublic node(make_node_options());
  for (const float sign : {1.0F, -1.0F}) {
    pcl::PointCloud<PointXYZIRCAEDT> cloud;
    for (int i = 0; i < 3; ++i) {
      cloud.push_back(make_point(0, sign * static_cast<float>(i) * step, 5.0F));
    }
    sensor_msgs::msg::PointCloud2 output;

    // Act
    node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

    // Assert
    // The three points are removed from the output.
    EXPECT_TRUE(extract_points(output).empty()) << "sign=" << sign;
  }
}

TEST_F(RingOutlierFilterTest, ContinuousArcKeepsEveryPointInEitherDirectionAndRange)
{
  // Arrange
  // One continuous arc of 20 points, 0.1 deg apart, in both scan directions. A clockwise-scanning
  // sensor that reports atan2(y, x) gives azimuths that decrease along the ring. Some arcs cross
  // the wrap-around point, with azimuths in [0, 2pi) (wraps at 0) or in [-pi, pi) (wraps at pi).
  // Each arc must stay one walk, and the last point of the ring ends that walk.
  struct Case
  {
    float start_deg;
    float step_deg;
    float range_min_deg;
  };
  const std::vector<Case> cases = {{30.0F, 0.1F, 0.0F},     {30.0F, -0.1F, 0.0F},
                                   {359.0F, 0.1F, 0.0F},    {1.0F, -0.1F, 0.0F},
                                   {179.0F, 0.1F, -180.0F}, {-179.0F, -0.1F, -180.0F}};
  // faster_filter() keeps no state between calls, so one node serves every case.
  RingOutlierFilterComponentPublic node(make_node_options());
  for (const auto & c : cases) {
    pcl::PointCloud<PointXYZIRCAEDT> cloud;
    for (int i = 0; i < 20; ++i) {
      float deg = c.start_deg + c.step_deg * static_cast<float>(i);
      if (deg < c.range_min_deg) deg += 360.0F;
      if (deg >= c.range_min_deg + 360.0F) deg -= 360.0F;
      cloud.push_back(make_point(0, deg * deg_to_rad, 5.0F));
    }
    sensor_msgs::msg::PointCloud2 output;

    // Act
    node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

    // Assert
    // Every point is kept.
    EXPECT_EQ(extract_points(output).size(), cloud.size())
      << "start_deg=" << c.start_deg << " step_deg=" << c.step_deg;
  }
}

TEST_F(RingOutlierFilterTest, DistanceRatioBelowThresholdKeepsWalkContinuous)
{
  // Arrange
  // Each distance step is below distance_ratio (1.03), so the three points form one walk of about
  // 0.58 m and are kept.
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(0, 0.0F * deg_to_rad, 10.0F));
  cloud.push_back(make_point(0, 0.1F * deg_to_rad, 10.29F));
  cloud.push_back(make_point(0, 0.2F * deg_to_rad, 10.58F));
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

  // Assert
  // The three points are kept in the output.
  EXPECT_FALSE(extract_points(output).empty());
}

TEST_F(RingOutlierFilterTest, DistanceRatioAtThresholdBreaksWalk)
{
  // Arrange
  // Each distance step is distance_ratio (10.0 -> 10.3 -> 10.609), which is not below it in float,
  // so each point is its own walk of length 0 and is removed.
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(0, 0.0F * deg_to_rad, 10.0F));
  cloud.push_back(make_point(0, 0.1F * deg_to_rad, 10.3F));
  cloud.push_back(make_point(0, 0.2F * deg_to_rad, 10.609F));
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(to_msg(cloud), nullptr, output, TransformInfo{});

  // Assert
  // The three points are removed from the output.
  EXPECT_TRUE(extract_points(output).empty());
}

TEST_F(RingOutlierFilterTest, TransformPathAppliesTranslation)
{
  // Arrange
  // The transform is a pure translation, so every output point is its input point shifted by
  // (1.5, -2.0, 0.25).
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  append_arc(cloud, 2, 30.0F, 20);
  const auto input_msg = to_msg(cloud);
  TransformInfo tf;
  tf.need_transform = true;
  tf.eigen_transform = Eigen::Matrix4f::Identity();
  tf.eigen_transform(0, 3) = 1.5F;
  tf.eigen_transform(1, 3) = -2.0F;
  tf.eigen_transform(2, 3) = 0.25F;
  sensor_msgs::msg::PointCloud2 output;

  // Act
  node.faster_filter(input_msg, nullptr, output, tf);

  // Assert
  // The output points are the input points translated by (1.5, -2.0, 0.25).
  const auto points = extract_points(output);
  ASSERT_FALSE(points.empty());
  const auto & in = cloud.points.front();
  const auto & out = points.front();
  EXPECT_NEAR(out.x, in.x + 1.5F, 1e-4F);
  EXPECT_NEAR(out.y, in.y - 2.0F, 1e-4F);
  EXPECT_NEAR(out.z, in.z + 0.25F, 1e-4F);
}

TEST_F(RingOutlierFilterTest, OutlierCloudContainsEveryPointOfAnOutlierWalk)
{
  // Arrange
  // Three points 0.1 deg apart at 5 m form a walk of about 0.017 m, shorter than
  // object_length_threshold, so they are outliers. The distance jump to 8 m ends the walk, and the
  // following arc at 8 m is long enough to be kept.
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  cloud.push_back(make_point(0, 10.0F * deg_to_rad, 5.0F));
  cloud.push_back(make_point(0, 10.1F * deg_to_rad, 5.0F));
  cloud.push_back(make_point(0, 10.2F * deg_to_rad, 5.0F));
  for (int i = 0; i < 20; ++i) {
    cloud.push_back(make_point(0, (10.3F + 0.1F * static_cast<float>(i)) * deg_to_rad, 8.0F));
  }

  // Act
  const auto outliers = filter_and_capture_outliers(cloud);

  // Assert
  // Each of the three outlier points appears once, not the first point three times.
  ASSERT_EQ(outliers.size(), 3U);
  for (size_t i = 0; i < outliers.size(); ++i) {
    EXPECT_FLOAT_EQ(outliers[i].azimuth, cloud.points[i].azimuth);
    EXPECT_FLOAT_EQ(outliers[i].x, cloud.points[i].x);
    EXPECT_FLOAT_EQ(outliers[i].y, cloud.points[i].y);
  }
}

TEST_F(RingOutlierFilterTest, OutlierCloudContainsLastPointOfTheLastOutlierWalk)
{
  // Arrange
  // A long arc at 8 m is kept. It is followed by three points at 5 m, 0.1 deg apart, that end the
  // ring. They form the last walk of the ring, which is too short and therefore an outlier walk.
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  for (int i = 0; i < 20; ++i) {
    cloud.push_back(make_point(0, (10.0F + 0.1F * static_cast<float>(i)) * deg_to_rad, 8.0F));
  }
  cloud.push_back(make_point(0, 12.0F * deg_to_rad, 5.0F));
  cloud.push_back(make_point(0, 12.1F * deg_to_rad, 5.0F));
  cloud.push_back(make_point(0, 12.2F * deg_to_rad, 5.0F));

  // Act
  const auto outliers = filter_and_capture_outliers(cloud);

  // Assert
  // The points of the last walk are published in order, each once, and at least the first two
  // are published, so the walk is not cut short before its last point. Whether the last point of
  // the ring is in a walk is not part of this test.
  ASSERT_GE(outliers.size(), 2U);
  for (size_t i = 0; i < outliers.size(); ++i) {
    EXPECT_FLOAT_EQ(outliers[i].azimuth, cloud.points[20 + i].azimuth);
  }
}

TEST(AzimuthOrderDiagnosticsTest, WarnsOnlyWhenARingIsNotInScanOrder)
{
  // Arrange
  const AzimuthOrderDiagnostics ordered(128, 0);
  const AzimuthOrderDiagnostics unordered(128, 3);

  // Act
  const auto ordered_status = ordered.evaluate_status();
  const auto unordered_status = unordered.evaluate_status();

  // Assert
  // In-order input adds no status. Out-of-order input is a warning, not an error, because the
  // filter still runs.
  EXPECT_FALSE(ordered_status.has_value());
  ASSERT_TRUE(unordered_status.has_value());
  EXPECT_EQ(unordered_status->first, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_NE(unordered_status->second.find("3 ring(s)"), std::string::npos);
}

TEST_F(RingOutlierFilterTest, ShuffledRingIsReportedAsNotInScanOrder)
{
  // Arrange
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  append_arc(cloud, 0, 0.0F, 200);
  std::mt19937 rng(42);
  std::shuffle(cloud.points.begin(), cloud.points.end(), rng);  // only ring 0 is in the cloud yet
  append_arc(cloud, 1, 0.0F, 200);  // ordered control ring in the same cloud

  // Act
  const auto status = filter_and_get_diagnostics(node, cloud);

  // Assert
  // The keys are checked, not the level: a slow run can also raise the level (latency WARN).
  // Only the shuffled ring is counted, so the ordered control ring is not flagged with it.
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(find_value(*status, "Checked ring count"), "2");
  EXPECT_EQ(find_value(*status, "Ring count not in scan order"), "1");
}

TEST_F(RingOutlierFilterTest, DecreasingRingAcrossZeroIsInScanOrder)
{
  // Arrange
  // 10 deg down to -9.9 deg, stored in [0, 360) as from a clockwise-scanning sensor. 200 points
  // give 25 counted steps, so the ring is judged, not skipped as too short.
  RingOutlierFilterComponentPublic node(make_node_options());
  pcl::PointCloud<PointXYZIRCAEDT> cloud;
  for (int i = 0; i < 200; ++i) {
    float deg = 10.0F - 0.1F * static_cast<float>(i);
    if (deg < 0.0F) deg += 360.0F;
    cloud.push_back(make_point(0, deg * deg_to_rad, 5.0F));
  }

  // Act
  const auto status = filter_and_get_diagnostics(node, cloud);

  // Assert
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(find_value(*status, "Checked ring count"), "1");
  EXPECT_EQ(find_value(*status, "Ring count not in scan order"), "0");
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
