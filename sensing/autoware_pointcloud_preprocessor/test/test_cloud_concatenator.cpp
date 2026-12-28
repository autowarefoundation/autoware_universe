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

// Unit tests for the ROS-runtime-free CloudConcatenator: the collector lifecycle
// (matching, completion, arrival-driven timeout, flush) and the node-equivalent diagnostics built
// from its frames. No rclcpp is initialized anywhere here -- the whole pipeline runs
// deterministically from caller-provided arrival times.

#include "../src/concatenate_data/conversion.hpp"
#include "autoware/pointcloud_preprocessor/concatenate_data/cloud_concatenator.hpp"
#include "autoware/pointcloud_preprocessor/concatenate_data/concatenation_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/concatenate_data/time_utils.hpp"

#include <autoware/point_types/memory.hpp>
#include <autoware/point_types/point_traits.hpp>
#include <autoware/point_types/types.hpp>
#include <point_cloud_view/schema.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using autoware::pointcloud_preprocessor::build_diagnostic_status;
using autoware::pointcloud_preprocessor::ConcatenatedFrameStatus;
using autoware::pointcloud_preprocessor::ConcatenationDiagnosticsOptions;
using autoware::pointcloud_preprocessor::LateCloudPolicy;
using autoware::pointcloud_preprocessor::MatchingStrategyType;
using autoware::pointcloud_preprocessor::parse_matching_strategy;
using autoware::pointcloud_preprocessor::PointFormat;
using CloudConcatenator =
  autoware::pointcloud_preprocessor::CloudConcatenator<sensor_msgs::msg::PointCloud2>;

const std::vector<std::string> kInputTopics = {"lidar_top", "lidar_left", "lidar_right"};
constexpr char kOutputFrame[] = "base_link";
constexpr std::size_t kPointsPerCloud = 3;

// Advanced strategy config (mirrors the node parameters), one entry per input topic.
const std::vector<double> kOffsets = {0.0, 0.04, 0.08};
const std::vector<double> kNoise = {0.01, 0.01, 0.01};

// Minimal XYZIRC cloud (the layout the node accepts) in the output frame, so no extrinsic is
// needed.
sensor_msgs::msg::PointCloud2::ConstSharedPtr make_cloud(
  int32_t sec, uint32_t nanosec, const char * frame_id = kOutputFrame)
{
  auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
  cloud->header.stamp.sec = sec;
  cloud->header.stamp.nanosec = nanosec;
  cloud->header.frame_id = frame_id;
  cloud->height = 1;
  cloud->width = kPointsPerCloud;
  cloud->fields = autoware::point_types::create_fields_point_xyzirc();
  cloud->is_bigendian = false;
  cloud->point_step = sizeof(autoware::point_types::PointXYZIRC);
  cloud->row_step = cloud->point_step * cloud->width;
  cloud->is_dense = true;

  const autoware::point_types::PointXYZIRC points[kPointsPerCloud] = {
    {10.f, 0.f, 1.f, 0, 0, 0}, {0.f, 10.f, 2.f, 0, 0, 0}, {0.f, 0.f, 10.f, 0, 0, 0}};
  cloud->data.resize(sizeof(points));
  std::memcpy(cloud->data.data(), points, sizeof(points));
  return cloud;
}

// A copy of make_cloud() that a test can corrupt.
std::shared_ptr<sensor_msgs::msg::PointCloud2> make_mutable_cloud()
{
  return std::make_shared<sensor_msgs::msg::PointCloud2>(*make_cloud(10, 0));
}

CloudConcatenator make_naive_concatenator(double timeout_sec = 0.2)
{
  return CloudConcatenator(
    kInputTopics, kOutputFrame, PointFormat::XYZIRC, timeout_sec,
    /*is_motion_compensated=*/false,
    /*publish_synchronized_pointcloud=*/false,
    /*keep_input_frame_in_synchronized_pointcloud=*/false, MatchingStrategyType::naive);
}

CloudConcatenator make_advanced_concatenator(double timeout_sec = 0.2)
{
  return CloudConcatenator(
    kInputTopics, kOutputFrame, PointFormat::XYZIRC, timeout_sec,
    /*is_motion_compensated=*/false,
    /*publish_synchronized_pointcloud=*/false,
    /*keep_input_frame_in_synchronized_pointcloud=*/false, MatchingStrategyType::advanced, kOffsets,
    kNoise);
}

std::map<std::string, std::string> key_values_of(
  const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  std::map<std::string, std::string> values;
  for (const auto & kv : status.values) {
    values[kv.key] = kv.value;
  }
  return values;
}
}  // namespace

TEST(CloudConcatenatorConstruction, UnknownStrategyNameIsRejectedAtParse)
{
  // Arrange
  // Strategy names are validated once, at the string boundary; the concatenator itself only
  // accepts the typed enum.
  const auto parse_unknown_name = [] { return parse_matching_strategy("no_such_strategy"); };

  // Act & Assert
  EXPECT_THROW(static_cast<void>(parse_unknown_name()), std::invalid_argument);
}

TEST(CloudConcatenatorConstruction, DuplicateInputTopicIsRejected)
{
  // Arrange
  // topic_to_cloud is keyed by topic name, so a duplicate would make the completion condition
  // topic_to_cloud.size() == input_topics.size() unreachable and silently push every frame onto
  // the timeout path. Reject it at construction instead.
  const auto construct_with_duplicate_topic = [] {
    return CloudConcatenator(
      {"lidar_top", "lidar_left", "lidar_top"}, kOutputFrame, PointFormat::XYZIRC, 0.2, false,
      false, false, MatchingStrategyType::naive);
  };

  // Act & Assert
  EXPECT_THROW(static_cast<void>(construct_with_duplicate_topic()), std::invalid_argument);
}

TEST(CloudConcatenatorConstruction, AdvancedRequiresOffsetsAndNoiseWindow)
{
  // Arrange
  const auto construct_without_offsets = [] {
    return CloudConcatenator(
      kInputTopics, kOutputFrame, PointFormat::XYZIRC, 0.2, false, false, false,
      MatchingStrategyType::advanced);
  };

  // Act & Assert
  EXPECT_THROW(static_cast<void>(construct_without_offsets()), std::invalid_argument);
}

TEST(CloudConcatenatorConstruction, AdvancedRejectsMismatchedSizes)
{
  // Arrange
  // Size validation is delegated to AdvancedMatchingPolicy (shared with the node).
  const auto construct_with_too_few_offsets = [] {
    return CloudConcatenator(
      kInputTopics, kOutputFrame, PointFormat::XYZIRC, 0.2, false, false, false,
      MatchingStrategyType::advanced, std::vector<double>{0.0, 0.04}, kNoise);
  };

  // Act & Assert
  EXPECT_THROW(static_cast<void>(construct_with_too_few_offsets()), std::invalid_argument);
}

TEST(CloudConcatenator, ProcessCloudRejectsUnknownTopic)
{
  // Arrange
  auto concatenator = make_naive_concatenator();

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(
      concatenator.process_cloud("not_a_configured_topic", make_cloud(10, 0), 100.0)),
    std::invalid_argument);
}

// Each inconsistent layout below would make the XYZ conversion read past the data buffer.

TEST(CloudConcatenator, RejectsCloudWhoseDataIsNotAMultipleOfPointStep)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->data.resize(13);  // point_step is 16 (PointXYZIRC)

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)),
    std::invalid_argument);
}

TEST(CloudConcatenator, RejectsCloudWhoseWidthExceedsItsData)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->width = 1000;  // width * point_step exceeds the data

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)),
    std::invalid_argument);
}

TEST(CloudConcatenator, RejectsCloudWithAFieldPastPointStep)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->fields[0].offset = 1000;

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)),
    std::invalid_argument);
}

TEST(CloudConcatenator, RejectsCloudWithoutAzimuthField)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->fields.erase(cloud->fields.begin() + 2);  // fields are x, y, z, intensity, ...

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)),
    std::invalid_argument);
}

TEST(CloudConcatenator, RejectsCloudWithANonFloat32XField)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT64;

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)),
    std::invalid_argument);
}

TEST(CloudConcatenator, RejectsCloudWithZeroPointStep)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->point_step = 0;

  // Act & Assert
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)),
    std::invalid_argument);
}

TEST(CloudConcatenator, AcceptsCloudWithNoDataWhateverItsWidth)
{
  // Arrange
  // How the node's tests send a "null" cloud: width is set but data is empty.
  auto concatenator = make_naive_concatenator();
  auto cloud = make_mutable_cloud();
  cloud->data.clear();

  // Act & Assert
  EXPECT_NO_THROW(static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0)));
  const auto frames = concatenator.flush();
  ASSERT_EQ(frames.size(), 1U);
  ASSERT_NE(frames.front().result.concatenate_cloud_ptr, nullptr);
  const auto & output = *frames.front().result.concatenate_cloud_ptr;
  EXPECT_EQ(output.header, cloud->header);
  EXPECT_EQ(output.fields, cloud->fields);
  EXPECT_EQ(output.point_step, cloud->point_step);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.width, 0U);
  EXPECT_EQ(output.row_step, 0U);
  EXPECT_TRUE(output.is_dense);
  EXPECT_TRUE(output.data.empty());
}

TEST(CloudConcatenator, ReadsReorderedFieldsAndSkipsRowPadding)
{
  auto concatenator = make_naive_concatenator();
  const auto expected = make_cloud(10, 0);
  auto cloud = make_mutable_cloud();
  std::reverse(cloud->fields.begin(), cloud->fields.end());
  cloud->height = expected->width;
  cloud->width = 1;
  cloud->row_step = 2 * cloud->point_step;
  cloud->data.assign(cloud->height * cloud->row_step, 0xff);
  for (std::size_t row = 0; row < cloud->height; ++row) {
    std::memcpy(
      cloud->data.data() + row * cloud->row_step, expected->data.data() + row * cloud->point_step,
      cloud->point_step);
  }

  static_cast<void>(concatenator.process_cloud(kInputTopics[0], cloud, 100.0));
  const auto frames = concatenator.flush();
  ASSERT_EQ(frames.size(), 1U);
  ASSERT_NE(frames.front().result.concatenate_cloud_ptr, nullptr);
  EXPECT_EQ(*frames.front().result.concatenate_cloud_ptr, *expected);
}

TEST(PointCloudConversion, MissingChannelClearsAllExtraFields)
{
  auto input = make_mutable_cloud();
  input->fields.pop_back();  // channel
  input->data.at(offsetof(autoware::point_types::PointXYZIRC, intensity)) = 123;
  input->data.at(offsetof(autoware::point_types::PointXYZIRC, return_type)) = 1;

  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(autoware::pointcloud_preprocessor::convert_to_xyzirc(*input, output));

  auto expected = make_mutable_cloud();
  expected->is_dense = false;
  EXPECT_EQ(output, *expected);
}

TEST(PointCloudConversion, ReadsBigEndianFields)
{
  auto input = make_mutable_cloud();
  input->is_bigendian = true;
  input->width = 1;
  input->row_step = input->point_step;
  input->data = {
    0x3f, 0x80, 0x00, 0x00,  // x = 1
    0xc0, 0x00, 0x00, 0x00,  // y = -2
    0x40, 0x40, 0x00, 0x00,  // z = 3
    0xff, 0x05, 0x12, 0x34   // intensity, return_type, channel
  };

  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(autoware::pointcloud_preprocessor::convert_to_xyzirc(*input, output));
  EXPECT_EQ(output.header, input->header);
  EXPECT_EQ(output.fields, input->fields);
  EXPECT_FALSE(output.is_bigendian);
  EXPECT_FALSE(output.is_dense);
  const auto points = point_cloud_view::view<autoware::point_types::PointXYZIRC>(output);
  ASSERT_TRUE(points) << points.error().message;
  ASSERT_EQ(points->size(), 1U);
  const autoware::point_types::PointXYZIRC expected{1, -2, 3, 255, 5, 0x1234};
  EXPECT_EQ((*points)[0], expected);
}

TEST(CloudConcatenator, NaiveEmitsNothingUntilEveryTopicHasArrived)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));

  // Act
  const auto frames = concatenator.process_cloud("lidar_left", make_cloud(10, 1'000'000), 100.01);

  // Assert
  EXPECT_TRUE(frames.empty());
}

TEST(CloudConcatenator, UnsupportedInputLayoutIsRejected)
{
  // Arrange
  // The node drops such clouds before calling process_cloud; the offline API has no gate in front,
  // so the concatenator itself must refuse the cloud before it touches any collector.
  CloudConcatenator concatenator(
    kInputTopics, kOutputFrame, PointFormat::XYZIRCT, 0.2,
    /*is_motion_compensated=*/false,
    /*publish_synchronized_pointcloud=*/false,
    /*keep_input_frame_in_synchronized_pointcloud=*/false, MatchingStrategyType::naive);

  // Act & Assert: an XYZIRC cloud carries no time_stamp, so it cannot be rewritten into XYZIRCT.
  EXPECT_THROW(
    static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0)),
    std::invalid_argument);
  EXPECT_FALSE(concatenator.next_deadline().has_value());
}

TEST(CloudConcatenator, NaiveCompletesWhenAllTopicsArrive)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 1'000'000), 100.01));

  // Act
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 2'000'000), 100.02);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  ASSERT_TRUE(frames[0].result.concatenate_cloud_ptr != nullptr);
  EXPECT_EQ(frames[0].result.concatenate_cloud_ptr->width, kInputTopics.size() * kPointsPerCloud);
  EXPECT_EQ(frames[0].result.concatenate_cloud_ptr->header.frame_id, kOutputFrame);
}

TEST(CloudConcatenator, NaiveTimesOutIncompleteCollector)
{
  // Arrange
  // Only lidar_top is in the collector.
  auto concatenator = make_naive_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));

  // Act
  // A cloud arriving 0.5 s later (> 0.2 s timeout) closes the stale collector.
  const auto frames = concatenator.process_cloud("lidar_left", make_cloud(10, 0), 100.5);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kTimeout);
  EXPECT_EQ(frames[0].result.concatenate_cloud_ptr->width, kPointsPerCloud);  // only lidar_top
}

TEST(CloudConcatenator, CloseExpiredCollectorsWithoutACloud)
{
  // Arrange
  // The node-adoption hook: a timer drives the clock while no clouds arrive.
  auto concatenator = make_naive_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));

  // Act
  const auto frames = concatenator.close_expired_collectors(100.5);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kTimeout);
  EXPECT_EQ(frames[0].first_arrival_time, 100.0);
}

TEST(CloudConcatenator, CloseExpiredCollectorsKeepsACollectorBeforeItsDeadlineOpen)
{
  // Arrange
  auto concatenator = make_naive_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));

  // Act
  const auto frames = concatenator.close_expired_collectors(100.1);

  // Assert
  EXPECT_TRUE(frames.empty());
}

TEST(CloudConcatenator, CloseExpiredCollectorsAtExactlyNextDeadline)
{
  // Arrange
  // An epoch-scale arrival time: here (arrival + 0.1) - arrival rounds to just below 0.1, so an
  // elapsed-time comparison would leave the collector open at the instant the timer fires.
  auto concatenator = make_naive_concatenator(0.1);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 1700058338.2039454));
  const double deadline = concatenator.next_deadline().value();

  // Act
  const auto frames = concatenator.close_expired_collectors(deadline);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kTimeout);
  EXPECT_FALSE(concatenator.next_deadline().has_value());
}

TEST(CloudConcatenator, ClockGoingBackwardsClosesCollectorsOpenedBeforeIt)
{
  // Arrange
  // Under use_sim_time a restarted rosbag moves the node's clock backwards.
  auto concatenator = make_advanced_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));

  // Act
  const auto frames = concatenator.close_expired_collectors(50.0);

  // Assert
  // A collector opened before the jump must still close instead of waiting for its old deadline
  // to come around again.
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kTimeout);
  EXPECT_FALSE(concatenator.next_deadline().has_value());
}

TEST(CloudConcatenator, ClockGoingBackwardsKeepsLiveCollectorsOverStaleOnes)
{
  // Arrange
  // Two partial frames are open when the bag restarts.
  CloudConcatenator concatenator(
    kInputTopics, kOutputFrame, PointFormat::XYZIRC, /*timeout_sec=*/0.2, false, false, false,
    MatchingStrategyType::advanced, kOffsets, kNoise, /*max_open_collectors=*/3);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 500'000'000), 100.1));

  // Act
  // The restarted stream carries earlier stamps, so drop-oldest would evict its collectors rather
  // than the stale ones. After the jump, frame N+1 opens before frame N's other clouds arrive.
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(5, 0), 50.0));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(5, 100'000'000), 50.1));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(5, 40'000'000), 50.14));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(5, 80'000'000), 50.18);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 5.0);
  EXPECT_EQ(concatenator.stats().force_dropped_collectors, 0u);
}

TEST(CloudConcatenator, FlushEmitsOpenCollectorsOldestFirst)
{
  // Arrange
  // lidar_left's corrected stamp (10.16) is far outside lidar_top's window (~[9.99, 10.01]), so it
  // opens a second collector instead of joining the first.
  auto concatenator = make_advanced_concatenator(10.0);  // long timeout: nothing expires
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 200'000'000), 100.05));

  // Act
  const auto frames = concatenator.flush();

  // Assert
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kTimeout);
  EXPECT_EQ(frames[1].status, ConcatenatedFrameStatus::kTimeout);
  EXPECT_LT(frames[0].first_arrival_time, frames[1].first_arrival_time);  // oldest first
}

TEST(CloudConcatenator, AdvancedMatchesOffsetCorrectedTimestamps)
{
  // Arrange
  // Per-topic stamps staggered by exactly the offsets: corrected timestamps all map to 10.00 s.
  auto concatenator = make_advanced_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));

  // Act
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.02);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  EXPECT_EQ(frames[0].result.concatenate_cloud_ptr->width, kInputTopics.size() * kPointsPerCloud);
  // The frame carries the matching context of its collector.
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 10.0);
  EXPECT_DOUBLE_EQ(frames[0].noise_window, kNoise[0]);
  EXPECT_DOUBLE_EQ(frames[0].first_arrival_time, 100.00);
  ASSERT_TRUE(frames[0].result.concatenation_info_ptr != nullptr);
}

TEST(CloudConcatenator, NextDeadlineIsEmptyWhileNothingIsOpen)
{
  // Arrange
  auto concatenator = make_naive_concatenator(0.2);

  // Act
  const auto deadline = concatenator.next_deadline();

  // Assert
  EXPECT_FALSE(deadline.has_value());
}

TEST(CloudConcatenator, NextDeadlineTracksOldestOpenCollector)
{
  // Arrange
  auto concatenator = make_naive_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));

  // Act
  const auto deadline = concatenator.next_deadline();

  // Assert
  ASSERT_TRUE(deadline.has_value());
  EXPECT_DOUBLE_EQ(*deadline, 100.2);  // first arrival + timeout
}

TEST(CloudConcatenator, NextDeadlineIsEmptyAgainOnceCollectorsClose)
{
  // Arrange
  auto concatenator = make_naive_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));
  static_cast<void>(concatenator.close_expired_collectors(100.5));

  // Act
  const auto deadline = concatenator.next_deadline();

  // Assert
  EXPECT_FALSE(deadline.has_value());
}

TEST(CloudConcatenator, MaxOpenCollectorsDropsOldestUnpublished)
{
  // Arrange
  // Cap of 2 open collectors (the node uses its historical pool size). Two lidar_top clouds with
  // stamps far outside each other's windows fill it with two collectors.
  CloudConcatenator concatenator(
    kInputTopics, kOutputFrame, PointFormat::XYZIRC, /*timeout_sec=*/10.0, false, false, false,
    MatchingStrategyType::advanced, kOffsets, kNoise, /*max_open_collectors=*/2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(11, 0), 100.1));

  // Act
  // A third collector must evict the one with the oldest reference without emitting it.
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(12, 0), 100.2));
  const auto frames = concatenator.flush();

  // Assert
  EXPECT_EQ(concatenator.stats().force_dropped_collectors, 1u);
  // The survivors are the two newest collectors; flushing yields them oldest-first.
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 11.0);
  EXPECT_DOUBLE_EQ(frames[1].reference_time, 12.0);
}

TEST(ConcatenationDiagnostics, CompleteNaiveCollectorIsOk)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 0), 100.01));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 0), 100.02);

  // Act
  const auto status = build_diagnostic_status(frames.at(0), kInputTopics);

  // Assert
  const auto values = key_values_of(status);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "Concatenated pointcloud is published and includes all topics");
  EXPECT_EQ(values.at("Pointcloud concatenation succeeded"), "True");
  EXPECT_EQ(values.at("Concatenated pointcloud timestamp"), "10.000000000");
  for (const auto & topic : kInputTopics) {
    EXPECT_EQ(values.at("Concatenated: " + topic), "True");
    EXPECT_EQ(values.count("Timestamp: " + topic), 1u);
  }
  // Naive records the first arrival timestamp, not an advanced reference window.
  EXPECT_EQ(values.count("First pointcloud arrival timestamp"), 1u);
  EXPECT_EQ(values.count("Minimum reference timestamp"), 0u);
  // Runtime-only fields are not fabricated when no data is supplied.
  EXPECT_EQ(values.count("Processing time (ms)"), 0u);
  EXPECT_EQ(values.count("Pipeline latency (ms)"), 0u);
}

TEST(ConcatenationDiagnostics, TimeoutWithMissingTopicsIsError)
{
  // Arrange
  auto concatenator = make_naive_concatenator(0.2);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.0));
  const auto frames = concatenator.process_cloud("lidar_left", make_cloud(10, 0), 100.5);

  // Act
  const auto status = build_diagnostic_status(frames.at(0), kInputTopics);

  // Assert
  const auto values = key_values_of(status);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "Concatenated pointcloud is published but misses some topics");
  EXPECT_EQ(values.at("Pointcloud concatenation succeeded"), "False");
  EXPECT_EQ(values.at("Concatenated: lidar_top"), "True");
  EXPECT_EQ(values.at("Concatenated: lidar_left"), "False");
  EXPECT_EQ(values.count("Timestamp: lidar_left"), 0u);  // never arrived -> no entry
}

TEST(ConcatenationDiagnostics, AdvancedRecordsReferenceWindow)
{
  // Arrange
  auto concatenator = make_advanced_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.02);

  // Act
  const auto status = build_diagnostic_status(frames.at(0), kInputTopics);

  // Assert
  const auto values = key_values_of(status);
  EXPECT_EQ(values.at("Minimum reference timestamp"), "9.990000000");
  EXPECT_EQ(values.at("Maximum reference timestamp"), "10.010000000");
  EXPECT_EQ(values.count("First pointcloud arrival timestamp"), 0u);
}

TEST(ConcatenationDiagnostics, SummaryPathMatchesFramePath)
{
  // Arrange
  // The node builds diagnostics from a summary; the offline pipeline builds them from the frame.
  auto concatenator = make_advanced_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.02);
  const auto & frame = frames.at(0);

  ConcatenationDiagnosticsOptions options;
  options.processing_time_ms = 2.5;
  options.now_sec = 10.1;
  options.drop_previous_but_late = false;

  // The summary, filled the way the node fills it.
  autoware::pointcloud_preprocessor::ConcatenationDiagnosticsSummary summary;
  summary.concatenated_cloud_timestamp_sec =
    autoware::pointcloud_preprocessor::to_seconds(frame.result.concatenate_cloud_ptr->header.stamp);
  summary.is_concatenated_cloud_empty = false;
  summary.reference_window =
    autoware::pointcloud_preprocessor::ReferenceWindow{frame.reference_time, frame.noise_window};
  summary.topic_to_original_stamp = frame.result.topic_to_original_stamp_map;

  // Act
  const auto via_frame = build_diagnostic_status(frame, kInputTopics, options);
  const auto via_summary = build_diagnostic_status(summary, kInputTopics, options);

  // Assert
  // Both must produce the same status.
  EXPECT_EQ(via_frame.level, via_summary.level);
  EXPECT_EQ(via_frame.message, via_summary.message);
  EXPECT_EQ(key_values_of(via_frame), key_values_of(via_summary));
}

TEST(ConcatenationDiagnostics, FrameOverloadReportsSourcesWithoutATransform)
{
  // Arrange
  // No set_transform() was called, so a cloud in a sensor frame is dropped from the combine.
  auto concatenator = make_advanced_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(
    concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000, "lidar_left"), 100.01));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.02);

  // Act
  const auto status = build_diagnostic_status(frames.at(0), kInputTopics);

  // Assert
  // The frame overload must report it the way the node's summary does: not concatenated, and the
  // frame named, so the offline path cannot call a cloud concatenated when its points are not.
  const auto values = key_values_of(status);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(values.at("Concatenated: lidar_left"), "False");
  EXPECT_EQ(values.at("Concatenated: lidar_top"), "True");
  EXPECT_EQ(values.at("Frames without a transform to the output frame"), "lidar_left");
}

TEST(ConcatenationDiagnostics, OptionalLatencyAndProcessingTime)
{
  // Arrange
  auto concatenator = make_naive_concatenator();
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 0), 100.01));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 0), 100.02);

  ConcatenationDiagnosticsOptions options;
  options.processing_time_ms = 2.5;
  options.now_sec = 10.1;  // 0.1 s after the 10.0 s stamps -> 100 ms latency

  // Act
  const auto status = build_diagnostic_status(frames.at(0), kInputTopics, options);

  // Assert
  const auto values = key_values_of(status);
  EXPECT_EQ(values.at("Processing time (ms)"), "2.500000");
  EXPECT_EQ(values.at("Pipeline latency (ms)"), "100.000000");
  for (const auto & topic : kInputTopics) {
    EXPECT_EQ(values.at("Latency (ms): " + topic), "100.000000");
  }
}

// ---------------------------------------------------------------------------------------
// Clouds that arrive after their collector has already closed (LateCloudPolicy).
// ---------------------------------------------------------------------------------------

namespace
{
constexpr LateCloudPolicy kRejectLate{/*reject_late_clouds=*/true, /*replay_jump_sec=*/10.0};

CloudConcatenator make_concatenator(MatchingStrategyType strategy, LateCloudPolicy policy)
{
  const bool advanced = strategy == MatchingStrategyType::advanced;
  return CloudConcatenator(
    kInputTopics, kOutputFrame, PointFormat::XYZIRC, /*timeout_sec=*/0.2, false, false, false,
    strategy, advanced ? std::optional(kOffsets) : std::nullopt,
    advanced ? std::optional(kNoise) : std::nullopt,
    /*max_open_collectors=*/0, policy);
}

// Frame 10.00 times out with top and left at 100.25; right(10.08) arrives 0.06 s after that.
CloudConcatenator with_frame_closed_before_right(
  MatchingStrategyType strategy, LateCloudPolicy policy)
{
  auto concatenator = make_concatenator(strategy, policy);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));
  static_cast<void>(concatenator.close_expired_collectors(100.25));
  return concatenator;
}
}  // namespace

TEST(CloudConcatenatorLateClouds, AdvancedEmitsACloudWhoseFrameAlreadyClosedAtOnce)
{
  // Arrange
  auto concatenator = with_frame_closed_before_right(MatchingStrategyType::advanced, kRejectLate);

  // Act
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.26);

  // Assert
  // The same one-cloud frame the timeout would have produced, now, and no collector stays open.
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kLate);
  EXPECT_EQ(frames[0].result.concatenate_cloud_ptr->width, kPointsPerCloud);
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 10.0);
  EXPECT_FALSE(concatenator.next_deadline().has_value());
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 1u);
  EXPECT_EQ(concatenator.stats().last_late_topic, "lidar_right");
}

TEST(CloudConcatenatorLateClouds, ALateFrameDoesNotMoveTheWatermark)
{
  // Arrange
  // After the late right(10.08) went out, a cloud for the even older frame 9.90 arrives.
  auto concatenator = with_frame_closed_before_right(MatchingStrategyType::advanced, kRejectLate);
  static_cast<void>(concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.26));

  // Act
  const auto frames = concatenator.process_cloud("lidar_top", make_cloud(9, 900'000'000), 100.27);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kLate);
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 2u);
}

TEST(CloudConcatenatorLateClouds, WithoutThePolicyALateCloudOpensACollector)
{
  // Arrange
  auto concatenator =
    with_frame_closed_before_right(MatchingStrategyType::advanced, LateCloudPolicy{});

  // Act
  const auto on_arrival =
    concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.26);
  const auto later = concatenator.close_expired_collectors(100.50);

  // Assert
  // The historical behavior: a collector holds a slot for timeout_sec and goes out alone.
  EXPECT_TRUE(on_arrival.empty());
  ASSERT_EQ(later.size(), 1u);
  EXPECT_EQ(later[0].result.concatenate_cloud_ptr->width, kPointsPerCloud);
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 0u);
}

TEST(CloudConcatenatorLateClouds, ACloudForAStillOpenFrameIsNotLate)
{
  // Arrange
  // Frame 10.10 completes before frame 10.00 times out, so the watermark is ahead of frame 10.00
  // while its collector is still open; its right cloud must still join it.
  auto concatenator = make_concatenator(MatchingStrategyType::advanced, kRejectLate);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 100'000'000), 100.10));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 140'000'000), 100.11));
  static_cast<void>(concatenator.process_cloud("lidar_right", make_cloud(10, 180'000'000), 100.12));

  // Act
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.15);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 10.0);
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 0u);
  // Frame 10.10 had already completed, so nothing is left open.
  EXPECT_FALSE(concatenator.next_deadline().has_value());
}

TEST(CloudConcatenatorLateClouds, AReplayJumpResetsTheWatermark)
{
  // Arrange
  // Stamps jump back 15 s (> replay_jump_sec) while the arrival clock keeps going: a rosbag loop
  // on wall clock. The looped frame must be concatenated, not rejected as late.
  auto concatenator = make_concatenator(MatchingStrategyType::advanced, kRejectLate);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(20, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(20, 40'000'000), 100.01));
  static_cast<void>(concatenator.process_cloud("lidar_right", make_cloud(20, 80'000'000), 100.02));

  // Act
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(5, 0), 100.10));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(5, 40'000'000), 100.11));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(5, 80'000'000), 100.12);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 5.0);
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 0u);
}

TEST(CloudConcatenatorLateClouds, TheClockGoingBackResetsTheWatermark)
{
  // Arrange
  // A rosbag restarted under use_sim_time: the arrival clock goes from 100.x back to 50.x, the
  // frame left open before the jump is closed by that step, and the replayed frame (1 s before
  // the one already emitted, i.e. within replay_jump_sec) must still be concatenated.
  auto concatenator = make_concatenator(MatchingStrategyType::advanced, kRejectLate);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));
  static_cast<void>(concatenator.process_cloud("lidar_right", make_cloud(10, 80'000'000), 100.02));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 100'000'000), 100.10));

  // Act
  const auto closed_by_jump = concatenator.process_cloud("lidar_top", make_cloud(9, 0), 50.00);
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(9, 40'000'000), 50.01));
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(9, 80'000'000), 50.02);

  // Assert
  ASSERT_EQ(closed_by_jump.size(), 1u);
  EXPECT_EQ(closed_by_jump[0].status, ConcatenatedFrameStatus::kTimeout);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  EXPECT_DOUBLE_EQ(frames[0].reference_time, 9.0);
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 0u);
}

TEST(CloudConcatenatorLateClouds, NaiveEmitsACloudStampedBeforeTheEmittedFrameAtOnce)
{
  // Arrange
  // Naive has no offsets, so the frame is judged by header stamps: right(10.00) is at or before
  // the newest stamp of the emitted frame (10.04).
  auto concatenator = make_concatenator(MatchingStrategyType::naive, kRejectLate);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 40'000'000), 100.01));
  static_cast<void>(concatenator.close_expired_collectors(100.25));

  // Act
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 0), 100.26);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kLate);
  EXPECT_FALSE(concatenator.next_deadline().has_value());
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 1u);
}

TEST(CloudConcatenatorLateClouds, NaiveStillLetsALateCloudJoinAnOpenNewerFrame)
{
  // Arrange
  // Known limitation: naive matching uses arrival times only, so a late cloud that finds an open
  // collector missing its topic joins it before the policy is consulted. Top and left stream at
  // 10 Hz, right is held up; frame 10.00 times out at 100.20 while 10.10 and 10.20 are open.
  auto concatenator = make_concatenator(MatchingStrategyType::naive, kRejectLate);
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 0), 100.00));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 0), 100.01));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 100'000'000), 100.10));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 100'000'000), 100.11));
  static_cast<void>(concatenator.process_cloud("lidar_top", make_cloud(10, 200'000'000), 100.20));
  static_cast<void>(concatenator.process_cloud("lidar_left", make_cloud(10, 200'000'000), 100.21));

  // Act
  const auto frames = concatenator.process_cloud("lidar_right", make_cloud(10, 0), 100.26);

  // Assert
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].status, ConcatenatedFrameStatus::kComplete);
  EXPECT_DOUBLE_EQ(frames[0].result.topic_to_original_stamp_map.at("lidar_right"), 10.0);
  EXPECT_EQ(concatenator.stats().late_clouds_rejected, 0u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
