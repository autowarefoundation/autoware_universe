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

#include "autoware/cuda_pointcloud_preprocessor/cuda_pointcloud_preprocessor.hpp"
#include "autoware/cuda_pointcloud_preprocessor/point_types.hpp"
#include "autoware/cuda_pointcloud_preprocessor/queue_bounds.hpp"

#include <Eigen/Geometry>
#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_gtest_utils.hpp>
#include <autoware/point_types/types.hpp>
#include <autoware/pointcloud_preprocessor/distortion_corrector/distortion_corrector.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{
namespace
{

using autoware::point_types::PointXYZIRC;
using autoware::point_types::PointXYZIRCT;

constexpr auto kOutputFormat = CudaPointcloudPreprocessor::OutputPointFormat::XYZIRC;

PreprocessorCapacity make_capacity(const std::size_t max_input_point_count = 2)
{
  PreprocessorCapacity capacity;
  capacity.max_input_point_count = max_input_point_count;
  return capacity;
}

sensor_msgs::msg::PointField make_point_field(
  const std::string & name, const std::uint32_t offset, const std::uint8_t datatype)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

sensor_msgs::msg::PointCloud2 make_input_cloud(const std::vector<InputPointType> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "lidar";
  cloud.header.stamp.sec = 1;
  cloud.height = 1;
  cloud.width = points.size();
  cloud.fields = {
    make_point_field("x", offsetof(InputPointType, x), sensor_msgs::msg::PointField::FLOAT32),
    make_point_field("y", offsetof(InputPointType, y), sensor_msgs::msg::PointField::FLOAT32),
    make_point_field("z", offsetof(InputPointType, z), sensor_msgs::msg::PointField::FLOAT32),
    make_point_field(
      "intensity", offsetof(InputPointType, intensity), sensor_msgs::msg::PointField::UINT8),
    make_point_field(
      "return_type", offsetof(InputPointType, return_type), sensor_msgs::msg::PointField::UINT8),
    make_point_field(
      "channel", offsetof(InputPointType, channel), sensor_msgs::msg::PointField::UINT16),
    make_point_field(
      "azimuth", offsetof(InputPointType, azimuth), sensor_msgs::msg::PointField::FLOAT32),
    make_point_field(
      "elevation", offsetof(InputPointType, elevation), sensor_msgs::msg::PointField::FLOAT32),
    make_point_field(
      "distance", offsetof(InputPointType, distance), sensor_msgs::msg::PointField::FLOAT32),
    make_point_field(
      "time_stamp", offsetof(InputPointType, time_stamp), sensor_msgs::msg::PointField::UINT32)};
  cloud.is_bigendian = false;
  cloud.point_step = sizeof(InputPointType);
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  cloud.data.resize(cloud.row_step);
  std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  return cloud;
}

geometry_msgs::msg::TransformStamped make_identity_transform()
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "base_link";
  transform.child_frame_id = "lidar";
  transform.transform.rotation.w = 1.0;
  return transform;
}

InputPointType make_point(const float x, const std::uint32_t stamp, const std::uint16_t channel = 0)
{
  InputPointType point{};
  point.x = x;
  point.distance = x;
  point.channel = channel;
  point.time_stamp = stamp;
  return point;
}

builtin_interfaces::msg::Time make_stamp(const std::uint32_t nanosec, const std::int32_t sec = 0)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = sec;
  stamp.nanosec = nanosec;
  return stamp;
}

geometry_msgs::msg::TwistWithCovarianceStamped make_twist(
  const std::uint32_t nanosec, const std::int32_t sec = 0)
{
  geometry_msgs::msg::TwistWithCovarianceStamped twist;
  twist.header.stamp = make_stamp(nanosec, sec);
  return twist;
}

sensor_msgs::msg::Imu make_imu(const std::uint32_t nanosec)
{
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = make_stamp(nanosec);
  return imu;
}

geometry_msgs::msg::Vector3Stamped make_angular_velocity(
  const std::uint32_t nanosec, const std::int32_t sec = 0)
{
  geometry_msgs::msg::Vector3Stamped angular_velocity;
  angular_velocity.header.stamp = make_stamp(nanosec, sec);
  return angular_velocity;
}

std::shared_ptr<const geometry_msgs::msg::TwistWithCovarianceStamped> make_twist_ptr(
  const std::uint32_t nanosec)
{
  return std::make_shared<geometry_msgs::msg::TwistWithCovarianceStamped>(make_twist(nanosec));
}

std::shared_ptr<const sensor_msgs::msg::Imu> make_imu_ptr(const std::uint32_t nanosec)
{
  return std::make_shared<sensor_msgs::msg::Imu>(make_imu(nanosec));
}

// `points_per_ring` points on each of `ring_count` rings, distinct in every field so that a point
// landing in the wrong slot, or a stale one surviving, shows up in the output. Neighbours on a
// ring are 1 cm apart and at similar distances, so the ring outlier filter keeps them.
std::vector<InputPointType> make_ring_points(const int ring_count, const int points_per_ring)
{
  std::vector<InputPointType> points;
  points.reserve(static_cast<std::size_t>(ring_count) * points_per_ring);
  for (int i = 0; i < points_per_ring; ++i) {
    for (int ring = 0; ring < ring_count; ++ring) {
      auto point = make_point(1.0F + 0.01F * i, i, ring);
      point.y = 0.1F * ring;
      point.intensity = static_cast<std::uint8_t>(i);
      points.push_back(point);
    }
  }
  return points;
}

struct ProcessedCloud
{
  std::uint32_t width{};
  std::uint32_t point_step{};
  std::uint32_t row_step{};
  std::vector<sensor_msgs::msg::PointField> fields;
  std::vector<std::uint8_t> data;
  ProcessingStats stats;
};

struct MotionQueues
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> twists;
  std::deque<geometry_msgs::msg::Vector3Stamped> angular_velocities;
};

ProcessedCloud process_cloud(
  CudaPointcloudPreprocessor & preprocessor, const sensor_msgs::msg::PointCloud2 & input_cloud,
  const MotionQueues & queues,
  const geometry_msgs::msg::TransformStamped & transform = make_identity_transform())
{
  const auto output_cloud =
    preprocessor.process(input_cloud, transform, queues.twists, queues.angular_velocities);
  ProcessedCloud processed;
  processed.width = output_cloud->width;
  processed.point_step = output_cloud->point_step;
  processed.row_step = output_cloud->row_step;
  processed.fields = output_cloud->fields;
  processed.data.resize(output_cloud->row_step);
  if (!processed.data.empty()) {
    CHECK_CUDA_ERROR(cudaMemcpy(
      processed.data.data(), output_cloud->data.get(), processed.data.size(),
      cudaMemcpyDeviceToHost));
  }
  processed.stats = preprocessor.getProcessingStats();
  // The node hands the published cloud back the same way.
  preprocessor.preallocateOutput();
  return processed;
}

ProcessedCloud process_cloud(
  CudaPointcloudPreprocessor & preprocessor, const sensor_msgs::msg::PointCloud2 & input_cloud,
  const std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> & twist_queue = {},
  const std::deque<geometry_msgs::msg::Vector3Stamped> & angular_velocity_queue = {})
{
  return process_cloud(
    preprocessor, input_cloud, MotionQueues{twist_queue, angular_velocity_queue});
}

using Stamps = std::vector<std::uint32_t>;

/// The nanoseconds of the stamps of the queued messages.
template <typename MessageT>
Stamps stamps_of(const std::deque<MessageT> & queue)
{
  Stamps stamps;
  for (const auto & message : queue) {
    stamps.push_back(message.header.stamp.nanosec);
  }
  return stamps;
}

/// The nanoseconds of the stamps of the incoming messages.
template <typename MessageT>
Stamps stamps_of(const std::vector<std::shared_ptr<const MessageT>> & messages)
{
  Stamps stamps;
  for (const auto & message : messages) {
    stamps.push_back(message->header.stamp.nanosec);
  }
  return stamps;
}

// Constructing a CudaPointcloudPreprocessor allocates device memory, so the cases
// below need a CUDA device and self-skip where there is none (e.g. on CI).
class CudaPointcloudPreprocessorDeviceTest : public autoware::cuda_utils::CudaTest
{
};

TEST_F(CudaPointcloudPreprocessorDeviceTest, AcceptsValidCapacities)
{
  EXPECT_NO_THROW((CudaPointcloudPreprocessor{make_capacity(), kOutputFormat}));
}

TEST(CudaPointcloudPreprocessor, RejectsInvalidCapacities)
{
  auto capacity = make_capacity();
  capacity.max_input_point_count = 0;
  EXPECT_THROW((CudaPointcloudPreprocessor{capacity, kOutputFormat}), std::runtime_error);
}

// Rings have no capacity of their own: any ring index and any number of points per ring are
// processed, only `max_input_point_count` bounds a frame.
TEST_F(CudaPointcloudPreprocessorDeviceTest, KeepsEveryPointOfEveryRing)
{
  CudaPointcloudPreprocessor preprocessor{make_capacity(4), kOutputFormat};
  preprocessor.setRingOutlierFilterActive(false);
  preprocessor.setUndistortionType(CudaPointcloudPreprocessor::UndistortionType::Undistortion2D);

  const auto input_cloud = make_input_cloud(
    {make_point(1.0F, 0, 0), make_point(2.0F, 1, 0), make_point(3.0F, 2, 0),
     make_point(4.0F, 3, 65535)});

  const auto output = process_cloud(preprocessor, input_cloud);

  EXPECT_EQ(output.width, 4U);
  EXPECT_EQ(output.stats.max_points_per_ring, 3);
}

// The output is ring-major and keeps the input order within a ring, whatever order the rings
// are interleaved in on input (which is how a spinning lidar emits them).
TEST_F(CudaPointcloudPreprocessorDeviceTest, OrdersOutputByRingThenInputOrder)
{
  CudaPointcloudPreprocessor preprocessor{make_capacity(6), kOutputFormat};
  preprocessor.setRingOutlierFilterActive(false);
  preprocessor.setUndistortionType(CudaPointcloudPreprocessor::UndistortionType::Undistortion2D);

  const auto input_cloud = make_input_cloud(
    {make_point(1.0F, 0, 2), make_point(2.0F, 1, 0), make_point(3.0F, 2, 2), make_point(4.0F, 3, 1),
     make_point(5.0F, 4, 0), make_point(6.0F, 5, 2)});

  const auto output = process_cloud(preprocessor, input_cloud);

  ASSERT_EQ(output.width, 6U);
  std::vector<PointXYZIRC> points(6);
  std::memcpy(points.data(), output.data.data(), output.data.size());
  const std::vector<std::pair<std::uint16_t, float>> expected = {{0, 2.0F}, {0, 5.0F}, {1, 4.0F},
                                                                 {2, 1.0F}, {2, 3.0F}, {2, 6.0F}};
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(points.at(i).channel, expected.at(i).first) << "point " << i;
    EXPECT_EQ(points.at(i).x, expected.at(i).second) << "point " << i;
  }
}

// Of the entries older than the pointcloud, the newest is kept: the points take their velocity
// from it if nothing is stamped at or after them.
TEST(QueueBounds, KeepsOnlyTheNewestOldTwistBeforeComputingFreeCapacity)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{
    make_twist(50), make_twist(100), make_twist(200)};
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr> messages{
    make_twist_ptr(60), make_twist_ptr(40), make_twist_ptr(160), make_twist_ptr(170)};

  const auto dropped_count = detail::prepare_queue_update(queue, messages, 5U, 150U);

  EXPECT_EQ(stamps_of(queue), (Stamps{100U, 200U}));
  EXPECT_EQ(stamps_of(messages), (Stamps{60U, 160U, 170U}));
  EXPECT_EQ(dropped_count, 0U);
}

TEST(QueueBounds, KeepsTheNewestEntryIfAllAreOld)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{make_twist(50), make_twist(100)};
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr> messages;

  const auto dropped_count = detail::prepare_queue_update(queue, messages, 4U, 150U);

  EXPECT_EQ(stamps_of(queue), (Stamps{100U}));
  EXPECT_EQ(dropped_count, 0U);
}

TEST(QueueBounds, DropsOldestNewTwistsWhenCapacityIsExhausted)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{
    make_twist(100), make_twist(200)};
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr> messages{
    make_twist_ptr(210), make_twist_ptr(220), make_twist_ptr(230), make_twist_ptr(240)};

  const auto dropped_count = detail::prepare_queue_update(queue, messages, 4U, 100U);

  ASSERT_EQ(queue.size(), 2U);
  EXPECT_EQ(queue.front().header.stamp.nanosec, 100U);
  EXPECT_EQ(queue.back().header.stamp.nanosec, 200U);
  ASSERT_EQ(messages.size(), 2U);
  EXPECT_EQ(messages.at(0)->header.stamp.nanosec, 230U);
  EXPECT_EQ(messages.at(1)->header.stamp.nanosec, 240U);
  EXPECT_EQ(dropped_count, 2U);
}

TEST(QueueBounds, AppliesSamePruneAndDropRulesToImuQueue)
{
  std::deque<geometry_msgs::msg::Vector3Stamped> queue{
    make_angular_velocity(50), make_angular_velocity(100), make_angular_velocity(200)};
  std::vector<sensor_msgs::msg::Imu::ConstSharedPtr> messages{
    make_imu_ptr(40), make_imu_ptr(60), make_imu_ptr(210), make_imu_ptr(220), make_imu_ptr(230)};

  const auto dropped_count = detail::prepare_queue_update(queue, messages, 4U, 150U);

  EXPECT_EQ(stamps_of(queue), (Stamps{100U, 200U}));
  EXPECT_EQ(stamps_of(messages), (Stamps{220U, 230U}));
  EXPECT_EQ(dropped_count, 2U);
}

TEST(QueueBounds, SortsIncomingMessagesBeforeDroppingOldestOverflow)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{make_twist(100)};
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr> messages{
    make_twist_ptr(240), make_twist_ptr(210), make_twist_ptr(230), make_twist_ptr(220)};

  const auto dropped_count = detail::prepare_queue_update(queue, messages, 3U, 100U);

  ASSERT_EQ(queue.size(), 1U);
  EXPECT_EQ(queue.front().header.stamp.nanosec, 100U);
  ASSERT_EQ(messages.size(), 2U);
  EXPECT_EQ(messages.at(0)->header.stamp.nanosec, 230U);
  EXPECT_EQ(messages.at(1)->header.stamp.nanosec, 240U);
  EXPECT_EQ(dropped_count, 2U);
}

// Of two messages with the same stamp, the one that arrived first is used, as in the CPU
// distortion corrector.
TEST(QueueBounds, InsertsBehindQueuedMessagesWithTheSameStamp)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue;
  const auto insert = [&queue](const std::uint32_t nanosec, const double linear_x) {
    auto twist = make_twist(nanosec);
    twist.twist.twist.linear.x = linear_x;
    detail::insert_sorted(queue, twist);
  };

  insert(100, 1.0);
  insert(200, 2.0);
  insert(100, 3.0);
  insert(50, 4.0);

  std::vector<double> speeds;
  for (const auto & twist : queue) {
    speeds.push_back(twist.twist.twist.linear.x);
  }
  EXPECT_EQ(speeds, (std::vector<double>{4.0, 1.0, 3.0, 2.0}));
}

TEST(QueueBounds, AllowsIncomingMessageWithinBackwardJumpThreshold)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{make_twist(500'000'000U, 1)};

  EXPECT_FALSE(detail::is_backward_time_jump(queue, make_stamp(500'000'000U)));
}

TEST(QueueBounds, RejectsIncomingMessageBeyondBackwardJumpThreshold)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{make_twist(500'000'001U, 1)};

  EXPECT_TRUE(detail::is_backward_time_jump(queue, make_stamp(500'000'000U)));
}

/// Feeds `messages` into `queue` the way the node does before it processes a pointcloud stamped
/// `pointcloud_stamp_nsec`.
template <typename QueueT>
void update_queue(
  QueueT & queue, const std::vector<typename QueueT::value_type> & messages,
  const std::uint64_t pointcloud_stamp_nsec)
{
  std::vector<std::shared_ptr<const typename QueueT::value_type>> message_ptrs;
  for (const auto & message : messages) {
    message_ptrs.push_back(std::make_shared<const typename QueueT::value_type>(message));
  }
  detail::prepare_queue_update(queue, message_ptrs, 100U, pointcloud_stamp_nsec);
  for (const auto & message : message_ptrs) {
    if (detail::is_backward_time_jump(queue, message->header.stamp)) {
      queue.clear();
    }
    detail::insert_sorted(queue, *message);
  }
}

// When a bag restarts, one update can hold messages from both sides of the jump. Sorting puts the
// ones from before it last, so they must not stay in the queue as samples from the future.
TEST(QueueBounds, DiscardsMessagesFromBeforeABackwardTimeJump)
{
  constexpr std::uint64_t second = 1'000'000'000U;
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue;
  update_queue(queue, {make_twist(0, 10), make_twist(20, 10)}, 10 * second);
  update_queue(queue, {make_twist(40, 10), make_twist(0, 1)}, 10 * second);

  update_queue(queue, {make_twist(20, 1), make_twist(40, 1)}, 1 * second);

  EXPECT_EQ(stamps_of(queue), (Stamps{20U, 40U}));
  EXPECT_EQ(queue.back().header.stamp.sec, 1);
}

TEST(QueueBounds, RejectsAlreadyOverCapacityInternalQueue)
{
  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> queue{
    make_twist(100), make_twist(200), make_twist(300)};
  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr> messages;

  EXPECT_THROW(detail::prepare_queue_update(queue, messages, 2U, 100U), std::runtime_error);
}

// A frame must come out the same whether or not larger frames were processed before it: the
// buffers are sized to the capacity and keep whatever earlier frames wrote there, so a growing
// frame, one that shrinks back, a truncated one and a normal one are each compared against a
// fresh preprocessor's output for the same input.
TEST_F(CudaPointcloudPreprocessorDeviceTest, OutputDoesNotDependOnEarlierLargerFrames)
{
  constexpr int ring_count = 2;
  const auto capacity = make_capacity(1800);
  const auto configure = [](CudaPointcloudPreprocessor & preprocessor) {
    CropBoxParameters crop_box{};
    crop_box.min_x = -100.0F;
    crop_box.max_x = 100.0F;
    crop_box.min_y = -100.0F;
    crop_box.max_y = 100.0F;
    crop_box.min_z = -100.0F;
    crop_box.max_z = 100.0F;
    crop_box.negative = false;
    preprocessor.setCropBoxParameters({crop_box});
    RingOutlierFilterParameters ring_outlier_parameters{};
    ring_outlier_parameters.distance_ratio = 1.03F;
    ring_outlier_parameters.object_length_threshold = 0.05F;
    preprocessor.setRingOutlierFilterParameters(ring_outlier_parameters);
    preprocessor.setRingOutlierFilterActive(true);
    preprocessor.setUndistortionType(CudaPointcloudPreprocessor::UndistortionType::Undistortion2D);
    preprocessor.setUseImu(true);
  };

  // Points per ring: small, growing, shrinking well below, one truncated to
  // `max_input_point_count` (2 x 950 > 1800), and a normal frame again.
  const std::vector<std::vector<InputPointType>> frames = {
    make_ring_points(ring_count, 300), make_ring_points(ring_count, 700),
    make_ring_points(ring_count, 100), make_ring_points(ring_count, 950),
    make_ring_points(ring_count, 300)};
  // Twist and IMU samples after the cloud's stamp (1 s), so the undistortion runs too.
  const std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> twist_queue{
    make_twist(20'000'000U, 1), make_twist(40'000'000U, 1)};
  const std::deque<geometry_msgs::msg::Vector3Stamped> angular_velocity_queue{
    make_angular_velocity(30'000'000U, 1), make_angular_velocity(50'000'000U, 1)};

  CudaPointcloudPreprocessor sequenced{capacity, kOutputFormat};
  configure(sequenced);
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const auto input_cloud = make_input_cloud(frames.at(i));
    const auto from_sequence =
      process_cloud(sequenced, input_cloud, twist_queue, angular_velocity_queue);

    CudaPointcloudPreprocessor fresh{capacity, kOutputFormat};
    configure(fresh);
    const auto from_fresh = process_cloud(fresh, input_cloud, twist_queue, angular_velocity_queue);

    ASSERT_GT(from_fresh.width, 0U) << "frame " << i;
    EXPECT_EQ(from_sequence.width, from_fresh.width) << "frame " << i;
    EXPECT_EQ(from_sequence.data, from_fresh.data) << "frame " << i;
    EXPECT_EQ(
      from_sequence.stats.num_crop_box_passed_points, from_fresh.stats.num_crop_box_passed_points)
      << "frame " << i;
    EXPECT_EQ(from_sequence.stats.num_nan_points, from_fresh.stats.num_nan_points) << "frame " << i;
    EXPECT_EQ(from_sequence.stats.mismatch_count, from_fresh.stats.mismatch_count) << "frame " << i;
    EXPECT_EQ(from_sequence.stats.max_points_per_ring, from_fresh.stats.max_points_per_ring)
      << "frame " << i;
  }
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, TruncatesInputCloudToConfiguredMaximum)
{
  CudaPointcloudPreprocessor preprocessor{make_capacity(), kOutputFormat};
  preprocessor.setRingOutlierFilterActive(false);
  preprocessor.setUndistortionType(CudaPointcloudPreprocessor::UndistortionType::Undistortion2D);

  const auto input_cloud =
    make_input_cloud({make_point(1.0F, 0), make_point(2.0F, 1), make_point(3.0F, 2)});

  const auto output_cloud = preprocessor.process(
    input_cloud, make_identity_transform(),
    std::deque<geometry_msgs::msg::TwistWithCovarianceStamped>{},
    std::deque<geometry_msgs::msg::Vector3Stamped>{});

  ASSERT_NE(output_cloud, nullptr);
  EXPECT_EQ(output_cloud->height, 1U);
  EXPECT_EQ(output_cloud->width, 2U);
  EXPECT_EQ(output_cloud->row_step, 2U * sizeof(PointXYZIRC));
}

// ---------------------------------------------------------------------------------------------
// output_point_type == XYZIRCT
//
// Points are keyed by (channel, intensity), which make_ring_points keeps unique per frame, and get
// a time_stamp that is distinct across rings too, so a stamp landing on the wrong point shows up.

std::vector<InputPointType> make_stamped_ring_points(
  const int ring_count, const int points_per_ring)
{
  auto points = make_ring_points(ring_count, points_per_ring);
  for (auto & point : points) {
    point.time_stamp = static_cast<std::uint32_t>(point.intensity) * 1'000'000U + point.channel;
  }
  return points;
}

std::map<std::pair<std::uint16_t, std::uint8_t>, InputPointType> index_by_channel_and_intensity(
  const std::vector<InputPointType> & points)
{
  std::map<std::pair<std::uint16_t, std::uint8_t>, InputPointType> index;
  for (const auto & point : points) {
    index[{point.channel, point.intensity}] = point;
  }
  return index;
}

template <typename PointT>
std::vector<PointT> as_points(const ProcessedCloud & cloud)
{
  EXPECT_EQ(cloud.point_step, sizeof(PointT));
  std::vector<PointT> points(cloud.width);
  std::memcpy(points.data(), cloud.data.data(), cloud.width * sizeof(PointT));
  return points;
}

void expect_output_fields(const ProcessedCloud & cloud, const bool with_time_stamp)
{
  using sensor_msgs::msg::PointField;
  std::vector<PointField> expected = {
    make_point_field("x", 0, PointField::FLOAT32),
    make_point_field("y", 4, PointField::FLOAT32),
    make_point_field("z", 8, PointField::FLOAT32),
    make_point_field("intensity", 12, PointField::UINT8),
    make_point_field("return_type", 13, PointField::UINT8),
    make_point_field("channel", 14, PointField::UINT16)};
  if (with_time_stamp) {
    expected.push_back(make_point_field("time_stamp", 16, PointField::UINT32));
  }
  ASSERT_EQ(cloud.fields.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(cloud.fields[i].name, expected[i].name) << i;
    EXPECT_EQ(cloud.fields[i].offset, expected[i].offset) << expected[i].name;
    EXPECT_EQ(cloud.fields[i].datatype, expected[i].datatype) << expected[i].name;
    EXPECT_EQ(cloud.fields[i].count, 1U) << expected[i].name;
  }
}

CudaPointcloudPreprocessor make_passthrough_preprocessor(
  const std::size_t max_input_point_count,
  const CudaPointcloudPreprocessor::OutputPointFormat output_format)
{
  CudaPointcloudPreprocessor preprocessor{make_capacity(max_input_point_count), output_format};
  preprocessor.setRingOutlierFilterActive(false);
  preprocessor.setUndistortionType(CudaPointcloudPreprocessor::UndistortionType::Undistortion2D);
  return preprocessor;
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, XyzirctOutputCopiesEachPointsTimeStamp)
{
  const auto points = make_stamped_ring_points(3, 5);
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  const auto output = process_cloud(preprocessor, make_input_cloud(points));

  ASSERT_EQ(output.width, points.size());
  EXPECT_EQ(output.point_step, sizeof(PointXYZIRCT));
  EXPECT_EQ(output.row_step, points.size() * sizeof(PointXYZIRCT));
  expect_output_fields(output, true);
  const auto by_key = index_by_channel_and_intensity(points);
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    const auto & input = by_key.at({point.channel, point.intensity});
    EXPECT_FLOAT_EQ(point.x, input.x);
    EXPECT_FLOAT_EQ(point.y, input.y);
    EXPECT_FLOAT_EQ(point.z, input.z);
    EXPECT_EQ(point.return_type, input.return_type);
    EXPECT_EQ(point.time_stamp, input.time_stamp)
      << "ring " << point.channel << " point " << static_cast<int>(point.intensity);
  }
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, XyzircOutputIsThePrefixOfTheXyzirctOutput)
{
  const auto points = make_stamped_ring_points(2, 4);
  auto xyzirc = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRC);
  auto xyzirct = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  const auto input_cloud = make_input_cloud(points);
  const auto from_xyzirc = process_cloud(xyzirc, input_cloud);
  const auto from_xyzirct = process_cloud(xyzirct, input_cloud);

  ASSERT_EQ(from_xyzirc.width, from_xyzirct.width);
  EXPECT_EQ(from_xyzirc.point_step, sizeof(PointXYZIRC));
  EXPECT_EQ(from_xyzirct.point_step, sizeof(PointXYZIRCT));
  expect_output_fields(from_xyzirc, false);
  expect_output_fields(from_xyzirct, true);
  for (std::uint32_t i = 0; i < from_xyzirc.width; ++i) {
    EXPECT_EQ(
      0, std::memcmp(
           from_xyzirc.data.data() + i * sizeof(PointXYZIRC),
           from_xyzirct.data.data() + i * sizeof(PointXYZIRCT), sizeof(PointXYZIRC)))
      << i;
  }
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, UndistortionLeavesXyzirctTimeStampsUntouched)
{
  const auto points = make_stamped_ring_points(1, 6);  // stamps 0 ms .. 5 ms
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> twist_queue;
  for (const std::uint32_t nanosec : {0U, 3'000'000U, 10'000'000U}) {
    auto twist = make_twist(nanosec, 1);
    twist.twist.twist.linear.x = 10.0;  // 1 cm per ms
    twist_queue.push_back(twist);
  }

  const auto output = process_cloud(preprocessor, make_input_cloud(points), twist_queue);

  ASSERT_EQ(output.width, points.size());
  const auto by_key = index_by_channel_and_intensity(points);
  bool moved = false;
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    const auto & input = by_key.at({point.channel, point.intensity});
    EXPECT_EQ(point.time_stamp, input.time_stamp);
    moved |= std::fabs(point.x - input.x) > 1e-4F;
  }
  EXPECT_TRUE(moved) << "the twist did not move any point, so undistortion was not exercised";
}

// ---------------------------------------------------------------------------------------------
// Parity with the CPU distortion corrector, which builds the same motion table: both must move
// every point to the same place and flag the same points.

/// Twists every 20 ms and angular velocities every 10 ms that cover a cloud stamped at 1 s, with
/// motion along and around every axis, changing from sample to sample.
MotionQueues make_motion_queues()
{
  MotionQueues queues;
  for (int i = 0; i < 7; ++i) {
    auto twist = make_twist(i * 20'000'000U + 3'000'000U, 1);
    twist.twist.twist.linear.x = 10.0 + i;
    twist.twist.twist.linear.y = 0.3;
    twist.twist.twist.linear.z = -0.2;
    twist.twist.twist.angular.x = 0.02;
    twist.twist.twist.angular.y = -0.03;
    twist.twist.twist.angular.z = 0.1 + 0.02 * i;
    queues.twists.push_back(twist);
  }
  for (int i = 0; i < 14; ++i) {
    auto angular_velocity = make_angular_velocity(i * 10'000'000U + 7'000'000U, 1);
    angular_velocity.vector.x = 0.05 - 0.01 * i;
    angular_velocity.vector.y = 0.04;
    angular_velocity.vector.z = -0.2 + 0.03 * i;
    queues.angular_velocities.push_back(angular_velocity);
  }
  return queues;
}

/// Points at ranges of 5 m to 300 m in all directions, keyed by (channel, intensity). Their stamps
/// run against their order in the cloud, with the newest point first, so the result must not rely
/// on where a point sits in the cloud.
std::vector<InputPointType> make_points_with_newest_first(const int point_count = 256)
{
  std::vector<InputPointType> points;
  for (int i = 0; i < point_count; ++i) {
    const float range = 5.0F + 295.0F * static_cast<float>(i) / static_cast<float>(point_count - 1);
    const float azimuth = 0.7F * static_cast<float>(i);
    auto point = make_point(
      range * std::cos(azimuth), static_cast<std::uint32_t>(point_count - 1 - i) * 375'000U, i % 4);
    point.y = range * std::sin(azimuth);
    point.z = -2.0F + 0.02F * static_cast<float>(i);
    point.intensity = static_cast<std::uint8_t>(i / 4);
    points.push_back(point);
  }
  return points;
}

/// A lidar that is neither at the origin of the base frame nor aligned with it.
geometry_msgs::msg::TransformStamped make_lidar_transform()
{
  auto transform = make_identity_transform();
  transform.transform.translation.x = 1.2;
  transform.transform.translation.y = -0.4;
  transform.transform.translation.z = 2.1;
  const Eigen::Quaterniond rotation = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
                                      Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitY()) *
                                      Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitX());
  transform.transform.rotation.x = rotation.x();
  transform.transform.rotation.y = rotation.y();
  transform.transform.rotation.z = rotation.z();
  transform.transform.rotation.w = rotation.w();
  return transform;
}

struct CpuResult
{
  std::map<std::pair<std::uint16_t, std::uint8_t>, InputPointType> points;
  int mismatch_count{0};
};

/// What the CPU distortion corrector makes of `points`, given in the lidar frame of `transform`,
/// with the motion samples of `queues` arriving in order. As the CUDA preprocessor, it returns
/// the points in the base frame.
template <typename CorrectorT>
CpuResult undistort_on_cpu(
  const std::vector<InputPointType> & points, const MotionQueues & queues, const bool use_imu,
  const geometry_msgs::msg::TransformStamped & transform)
{
  CorrectorT corrector;
  auto base_link_transform = make_identity_transform();
  base_link_transform.child_frame_id = base_link_transform.header.frame_id;

  for (const auto & twist : queues.twists) {
    corrector.insert_twist(std::make_shared<geometry_msgs::msg::TwistWithCovarianceStamped>(twist));
  }
  corrector.set_imu_transform(base_link_transform);
  for (const auto & angular_velocity : queues.angular_velocities) {
    sensor_msgs::msg::Imu imu;
    imu.header = angular_velocity.header;
    imu.angular_velocity = angular_velocity.vector;
    corrector.insert_imu(std::make_shared<sensor_msgs::msg::Imu>(imu));
  }

  const auto & translation = transform.transform.translation;
  const auto & rotation = transform.transform.rotation;
  const Eigen::Isometry3d to_base_link =
    Eigen::Translation3d(translation.x, translation.y, translation.z) *
    Eigen::Quaterniond(rotation.w, rotation.x, rotation.y, rotation.z);
  auto base_link_points = points;
  for (auto & point : base_link_points) {
    const Eigen::Vector3f moved =
      (to_base_link * Eigen::Vector3d(point.x, point.y, point.z)).cast<float>();
    point.x = moved.x();
    point.y = moved.y();
    point.z = moved.z();
  }

  auto cloud = make_input_cloud(base_link_points);
  cloud.header.frame_id = base_link_transform.header.frame_id;
  corrector.undistort_pointcloud(use_imu, std::nullopt, base_link_transform, cloud);
  std::memcpy(base_link_points.data(), cloud.data.data(), cloud.data.size());
  return {
    index_by_channel_and_intensity(base_link_points), corrector.get_timestamp_mismatch_count()};
}

/// Expects the mismatch count of `expected` and every output point at its place in `expected`,
/// to within a few float steps at the range of the point: CPU and GPU evaluate the same
/// expressions, but contract them differently.
void expect_matches_cpu(const ProcessedCloud & output, const CpuResult & expected)
{
  EXPECT_EQ(output.stats.mismatch_count, expected.mismatch_count);
  ASSERT_EQ(output.width, expected.points.size());
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    const auto & expected_point = expected.points.at({point.channel, point.intensity});
    const float range = std::hypot(expected_point.x, expected_point.y, expected_point.z);
    const float tolerance = 1e-5F + 4.0F * std::numeric_limits<float>::epsilon() * range;
    EXPECT_NEAR(point.x, expected_point.x, tolerance);
    EXPECT_NEAR(point.y, expected_point.y, tolerance);
    EXPECT_NEAR(point.z, expected_point.z, tolerance);
  }
}

/// The largest distance by which a point of `output` differs from its input point `points`,
/// which are in the frame of the output.
float max_displacement(const ProcessedCloud & output, const std::vector<InputPointType> & points)
{
  const auto by_key = index_by_channel_and_intensity(points);
  float displacement = 0.0F;
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    const auto & input = by_key.at({point.channel, point.intensity});
    displacement =
      std::max(displacement, std::hypot(point.x - input.x, point.y - input.y, point.z - input.z));
  }
  return displacement;
}

template <typename CorrectorT>
void expect_undistortion_matches_cpu(
  const CudaPointcloudPreprocessor::UndistortionType undistortion_type, const bool use_imu)
{
  SCOPED_TRACE(use_imu ? "with IMU" : "without IMU");
  const auto points = make_points_with_newest_first();
  const auto queues = make_motion_queues();
  const auto transform = make_lidar_transform();

  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);
  preprocessor.setUndistortionType(undistortion_type);
  preprocessor.setUseImu(use_imu);
  const auto output = process_cloud(preprocessor, make_input_cloud(points), queues, transform);

  const auto expected = undistort_on_cpu<CorrectorT>(points, queues, use_imu, transform);
  expect_matches_cpu(output, expected);
  EXPECT_EQ(expected.mismatch_count, 0);
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, Undistortion2DMatchesCpuCorrectorForAnyPointOrder)
{
  using autoware::pointcloud_preprocessor::DistortionCorrector2D;
  const auto type = CudaPointcloudPreprocessor::UndistortionType::Undistortion2D;
  expect_undistortion_matches_cpu<DistortionCorrector2D>(type, false);
  expect_undistortion_matches_cpu<DistortionCorrector2D>(type, true);
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, Undistortion3DMatchesCpuCorrectorForAnyPointOrder)
{
  using autoware::pointcloud_preprocessor::DistortionCorrector3D;
  const auto type = CudaPointcloudPreprocessor::UndistortionType::Undistortion3D;
  expect_undistortion_matches_cpu<DistortionCorrector3D>(type, false);
  expect_undistortion_matches_cpu<DistortionCorrector3D>(type, true);
}

// Points along x, one every 5 ms, in the base frame.
std::vector<InputPointType> make_points_every_5_ms(const int point_count = 20)
{
  std::vector<InputPointType> points;
  for (int i = 0; i < point_count; ++i) {
    auto point = make_point(10.0F + static_cast<float>(i), i * 5'000'000U, 0);
    point.intensity = static_cast<std::uint8_t>(i);
    points.push_back(point);
  }
  return points;
}

// If no twist is stamped at or after the pointcloud, the points take their velocity from the
// newest one before it, for as long as that one is close enough. The queue has to keep it.
TEST_F(CudaPointcloudPreprocessorDeviceTest, UsesTheNewestTwistBeforeThePointcloud)
{
  const auto points = make_points_every_5_ms();
  const auto input_cloud = make_input_cloud(points);
  const std::uint64_t pointcloud_stamp_nsec = detail::to_nsec(input_cloud.header.stamp);

  MotionQueues queues;
  auto old_twist = make_twist(950'000'000U, 0);
  old_twist.twist.twist.linear.x = 99.0;
  auto twist = make_twist(980'000'000U, 0);
  twist.twist.twist.linear.x = 10.0;
  update_queue(queues.twists, {old_twist}, pointcloud_stamp_nsec - 100'000'000U);
  update_queue(queues.twists, {twist}, pointcloud_stamp_nsec);
  // Both precede the pointcloud. The queue kept one, and the newer one arrived after that.
  ASSERT_EQ(queues.twists.size(), 2U);

  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);
  const auto output = process_cloud(preprocessor, input_cloud, queues.twists);

  using autoware::pointcloud_preprocessor::DistortionCorrector2D;
  const auto expected =
    undistort_on_cpu<DistortionCorrector2D>(points, queues, false, make_identity_transform());
  expect_matches_cpu(output, expected);
  // The twist counts until 100 ms after its stamp, which is 80 ms into the cloud
  EXPECT_GT(expected.mismatch_count, 0);
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    if (point.time_stamp != 50'000'000U) continue;
    EXPECT_NEAR(point.x, points.at(point.intensity).x + 0.5F, 1e-5F);
  }
}

// An IMU that is enabled but delivers nothing must not pass as a successful correction.
TEST_F(CudaPointcloudPreprocessorDeviceTest, FlagsEveryPointIfTheImuIsUsedButSilent)
{
  const auto points = make_points_every_5_ms();
  auto queues = make_motion_queues();
  queues.angular_velocities.clear();

  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);
  preprocessor.setUseImu(true);
  const auto output = process_cloud(preprocessor, make_input_cloud(points), queues.twists);

  using autoware::pointcloud_preprocessor::DistortionCorrector2D;
  const auto expected =
    undistort_on_cpu<DistortionCorrector2D>(points, queues, true, make_identity_transform());
  expect_matches_cpu(output, expected);
  EXPECT_EQ(expected.mismatch_count, static_cast<int>(points.size()));
  EXPECT_GT(max_displacement(output, points), 1e-2F) << "the twist did not move any point";
}

// Queued angular velocities are ignored unless the IMU is used.
TEST_F(CudaPointcloudPreprocessorDeviceTest, IgnoresAngularVelocitiesIfTheImuIsNotUsed)
{
  const auto points = make_points_every_5_ms();
  const auto queues = make_motion_queues();

  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);
  const auto with_queue =
    process_cloud(preprocessor, make_input_cloud(points), queues.twists, queues.angular_velocities);
  const auto without_queue = process_cloud(preprocessor, make_input_cloud(points), queues.twists);

  EXPECT_EQ(with_queue.data, without_queue.data);
  EXPECT_EQ(with_queue.stats.mismatch_count, 0);
}

// A cloud that was not corrected for lack of motion samples must not pass as a corrected one.
TEST_F(CudaPointcloudPreprocessorDeviceTest, FlagsEveryPointWithoutMotionSamples)
{
  const auto points = make_points_every_5_ms();
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  const auto output = process_cloud(preprocessor, make_input_cloud(points));

  using autoware::pointcloud_preprocessor::DistortionCorrector2D;
  const auto expected =
    undistort_on_cpu<DistortionCorrector2D>(points, {}, false, make_identity_transform());
  expect_matches_cpu(output, expected);
  EXPECT_EQ(expected.mismatch_count, static_cast<int>(points.size()));
  EXPECT_EQ(max_displacement(output, points), 0.0F);
}

// The mismatch is counted over all undistorted points, so that is what it has to be divided by:
// the crop box removes points only afterwards.
TEST_F(CudaPointcloudPreprocessorDeviceTest, CountsMismatchesAmongAllUndistortedPoints)
{
  const auto points = make_points_every_5_ms();  // x = 10 .. 29
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);
  CropBoxParameters crop_box{};
  crop_box.min_x = 0.0F;
  crop_box.max_x = 19.5F;  // removes the first half of the points
  crop_box.min_y = -1.0F;
  crop_box.max_y = 1.0F;
  crop_box.min_z = -1.0F;
  crop_box.max_z = 1.0F;
  crop_box.negative = true;
  preprocessor.setCropBoxParameters({crop_box});

  const auto output = process_cloud(preprocessor, make_input_cloud(points));

  EXPECT_EQ(output.stats.num_crop_box_passed_points, static_cast<int>(points.size() / 2));
  EXPECT_EQ(output.stats.num_undistorted_points, static_cast<int>(points.size()));
  EXPECT_EQ(output.stats.mismatch_count, output.stats.num_undistorted_points);
}

// Every point but the first precedes the first point of the cloud.
TEST_F(CudaPointcloudPreprocessorDeviceTest, CorrectsPointsStampedBeforeTheFirstPointOfTheCloud)
{
  const std::vector<InputPointType> points = {
    make_point(1.0F, 50'000'000U, 0), make_point(2.0F, 10'000'000U, 1),
    make_point(3.0F, 30'000'000U, 2)};
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> twist_queue;
  for (const std::uint32_t nanosec : {0U, 100'000'000U}) {
    auto twist = make_twist(nanosec, 1);
    twist.twist.twist.linear.x = 10.0;  // 1 cm per ms
    twist_queue.push_back(twist);
  }

  const auto output = process_cloud(preprocessor, make_input_cloud(points), twist_queue);

  ASSERT_EQ(output.width, points.size());
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    const auto & input = points.at(point.channel);
    EXPECT_NEAR(point.x, input.x + 10.0F * 1e-9F * static_cast<float>(input.time_stamp), 1e-5F);
  }
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, CropBoxCompactionKeepsEachPointsOwnTimeStamp)
{
  const auto points = make_stamped_ring_points(2, 6);  // x = 1.00 .. 1.05 on both rings
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);
  CropBoxParameters crop_box{};
  crop_box.min_x = 0.995F;
  crop_box.max_x = 1.025F;  // removes the first three points of each ring
  crop_box.min_y = -1.0F;
  crop_box.max_y = 1.0F;
  crop_box.min_z = -1.0F;
  crop_box.max_z = 1.0F;
  crop_box.negative = true;
  preprocessor.setCropBoxParameters({crop_box});

  const auto output = process_cloud(preprocessor, make_input_cloud(points));

  ASSERT_EQ(output.width, 6U);
  const auto by_key = index_by_channel_and_intensity(points);
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    EXPECT_GE(point.intensity, 3);
    EXPECT_EQ(point.time_stamp, by_key.at({point.channel, point.intensity}).time_stamp);
  }
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, EmptyInputStillAdvertisesTheXyzirctLayout)
{
  auto preprocessor =
    make_passthrough_preprocessor(4, CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  const auto output = process_cloud(preprocessor, make_input_cloud({}));

  EXPECT_EQ(output.width, 0U);
  EXPECT_EQ(output.row_step, 0U);
  EXPECT_EQ(output.point_step, sizeof(PointXYZIRCT));
  expect_output_fields(output, true);
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, FullCapacityFrameFitsTwentyByteXyzirctPoints)
{
  // The output buffer is preallocated for the capacity, so a frame that fills it exactly and
  // keeps every point must fit with the 20-byte stride (visible under compute-sanitizer).
  const auto points = make_stamped_ring_points(16, 250);
  auto preprocessor = make_passthrough_preprocessor(
    points.size(), CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  const auto output = process_cloud(preprocessor, make_input_cloud(points));

  ASSERT_EQ(output.width, points.size());
  EXPECT_EQ(output.row_step, points.size() * sizeof(PointXYZIRCT));
  const auto by_key = index_by_channel_and_intensity(points);
  std::size_t mismatches = 0;
  for (const auto & point : as_points<PointXYZIRCT>(output)) {
    mismatches += point.time_stamp != by_key.at({point.channel, point.intensity}).time_stamp;
  }
  EXPECT_EQ(mismatches, 0U);
}

TEST_F(CudaPointcloudPreprocessorDeviceTest, TruncatesXyzirctOutputWithTheTwentyByteStride)
{
  auto preprocessor =
    make_passthrough_preprocessor(2, CudaPointcloudPreprocessor::OutputPointFormat::XYZIRCT);

  const auto output = process_cloud(
    preprocessor,
    make_input_cloud({make_point(1.0F, 0), make_point(2.0F, 1), make_point(3.0F, 2)}));

  EXPECT_EQ(output.width, 2U);
  EXPECT_EQ(output.row_step, 2U * sizeof(PointXYZIRCT));
}

}  // namespace
}  // namespace autoware::cuda_pointcloud_preprocessor
