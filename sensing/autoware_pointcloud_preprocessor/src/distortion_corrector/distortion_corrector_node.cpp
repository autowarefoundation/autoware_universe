// Copyright 2024 TIER IV, Inc.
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

#include "autoware/pointcloud_preprocessor/distortion_corrector/distortion_corrector_node.hpp"

#include "autoware/pointcloud_preprocessor/diagnostics/distortion_corrector_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/latency_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/distortion_corrector/distortion_corrector.hpp"
#include "autoware/pointcloud_preprocessor/utility/memory.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::pointcloud_preprocessor
{
namespace
{
geometry_msgs::msg::TransformStamped identity_transform(const std::string & frame_id)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = frame_id;
  transform.child_frame_id = frame_id;
  transform.transform.rotation.w = 1.0;
  return transform;
}
}  // namespace

/** @brief Constructor. */
DistortionCorrectorComponent::DistortionCorrectorComponent(const rclcpp::NodeOptions & options)
: Node("distortion_corrector_node", options)
{
  // initialize debug tool

  using autoware_utils::DebugPublisher;
  using autoware_utils::StopWatch;
  stop_watch_ptr_ = std::make_unique<StopWatch<std::chrono::milliseconds>>();
  debug_publisher_ = std::make_unique<DebugPublisher>(this, "distortion_corrector");
  stop_watch_ptr_->tic("cyclic_time");
  stop_watch_ptr_->tic("processing_time");

  // Parameter
  base_frame_ = declare_parameter<std::string>("base_frame");
  use_imu_ = declare_parameter<bool>("use_imu");
  use_3d_distortion_correction_ = declare_parameter<bool>("use_3d_distortion_correction");
  update_azimuth_and_distance_ = declare_parameter<bool>("update_azimuth_and_distance");
  processing_time_threshold_sec_ = declare_parameter<float>("processing_time_threshold_sec");
  timestamp_mismatch_fraction_threshold_ =
    declare_parameter<float>("timestamp_mismatch_fraction_threshold");

  // Publisher
  {
    rclcpp::PublisherOptions pub_options;
    pub_options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
    // Publisher
    undistorted_pointcloud_pub_ = this->create_publisher<PointCloud2>(
      "~/output/pointcloud", rclcpp::SensorDataQoS(), pub_options);
  }

  // Twist queue size needs to be larger than 'twist frequency' / 'pointcloud frequency'.
  // To avoid individual tuning, a sufficiently large value is hard-coded.
  // With 100, it can handle twist updates up to 1000Hz if the pointcloud is 10Hz.
  const uint16_t TWIST_QUEUE_SIZE = 100;

  // Subscriber
  twist_sub_ = autoware_utils::InterProcessPollingSubscriber<
    geometry_msgs::msg::TwistWithCovarianceStamped, autoware_utils::polling_policy::All>::
    create_subscription(this, "~/input/twist", rclcpp::QoS(TWIST_QUEUE_SIZE));
  imu_sub_ = autoware_utils::InterProcessPollingSubscriber<
    sensor_msgs::msg::Imu, autoware_utils::polling_policy::All>::
    create_subscription(this, "~/input/imu", rclcpp::QoS(TWIST_QUEUE_SIZE));
  pointcloud_sub_ = this->create_subscription<PointCloud2>(
    "~/input/pointcloud", rclcpp::SensorDataQoS(),
    std::bind(&DistortionCorrectorComponent::pointcloud_callback, this, std::placeholders::_1));

  // Setup the distortion corrector

  if (use_3d_distortion_correction_) {
    distortion_corrector_ = std::make_unique<DistortionCorrector3D>();
  } else {
    distortion_corrector_ = std::make_unique<DistortionCorrector2D>();
  }

  // Transform buffer used to look up the sensor/IMU extrinsics injected into the corrector.
  managed_tf_buffer_ = std::make_unique<managed_transform_buffer::ManagedTransformBuffer>();

  // Diagnostic
  diagnostics_interface_ =
    std::make_unique<autoware_utils::DiagnosticsInterface>(this, this->get_fully_qualified_name());
}

void DistortionCorrectorComponent::pointcloud_callback(PointCloud2::UniquePtr pointcloud_msg)
{
  stop_watch_ptr_->toc("processing_time", true);
  const auto points_sub_count = undistorted_pointcloud_pub_->get_subscription_count() +
                                undistorted_pointcloud_pub_->get_intra_process_subscription_count();

  if (points_sub_count < 1) {
    return;
  }

  std::vector<geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr> twist_msgs =
    twist_sub_->take_data();
  for (const auto & msg : twist_msgs) {
    distortion_corrector_->insert_twist(msg);
  }

  if (use_imu_) {
    std::vector<sensor_msgs::msg::Imu::ConstSharedPtr> imu_msgs = imu_sub_->take_data();
    if (!imu_msgs.empty()) {
      const auto imu_to_base_link =
        managed_tf_buffer_->getTransform<geometry_msgs::msg::TransformStamped>(
          base_frame_, imu_msgs.front()->header.frame_id, this->now(),
          rclcpp::Duration::from_seconds(1.0), this->get_logger());
      if (imu_to_base_link.has_value()) {
        distortion_corrector_->set_imu_transform(*imu_to_base_link);
        for (const auto & msg : imu_msgs) {
          distortion_corrector_->insert_imu(msg);
        }
      }
    }
  }

  // The lidar-to-base transform is resolved once and reused for all later clouds. Until it
  // resolves, the cloud is undistorted as if it were given in the base frame.
  if (!lidar_to_base_link_.has_value()) {
    lidar_to_base_link_ = managed_tf_buffer_->getTransform<geometry_msgs::msg::TransformStamped>(
      base_frame_, pointcloud_msg->header.frame_id, this->now(),
      rclcpp::Duration::from_seconds(1.0), this->get_logger());
  }
  const auto lidar_to_base_link = lidar_to_base_link_.value_or(identity_transform(base_frame_));

  update_angle_conversion(*pointcloud_msg);

  // Without the transform, the cloud passes as one in the base frame, for which the corrector
  // refuses to update azimuth and distance. They are left alone until it resolves.
  const auto undistortion_result = distortion_corrector_->undistort_pointcloud(
    use_imu_, lidar_to_base_link_.has_value() ? angle_conversion_opt_ : std::nullopt,
    lidar_to_base_link, *pointcloud_msg);
  log_undistortion_result(undistortion_result, *pointcloud_msg);

  const rclcpp::Time stamp(pointcloud_msg->header.stamp);

  const double cyclic_time_ms = stop_watch_ptr_->toc("cyclic_time", true);
  const double processing_time_ms = stop_watch_ptr_->toc("processing_time", true);
  const double pipeline_latency_ms =
    std::chrono::duration<double, std::milli>(
      std::chrono::nanoseconds((this->get_clock()->now() - stamp).nanoseconds()))
      .count();

  undistorted_pointcloud_pub_->publish(std::move(pointcloud_msg));
  if (debug_publisher_) {
    debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "debug/cyclic_time_ms", cyclic_time_ms);
    debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "debug/processing_time_ms", processing_time_ms);
    debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "debug/pipeline_latency_ms", pipeline_latency_ms);
  }

  auto latency_diagnostics = std::make_shared<LatencyDiagnostics>(
    stamp, processing_time_ms, pipeline_latency_ms, processing_time_threshold_sec_ * 1000.0);
  auto distortion_corrector_diagnostics = std::make_shared<DistortionCorrectorDiagnostics>(
    distortion_corrector_->get_timestamp_mismatch_count(),
    distortion_corrector_->get_timestamp_mismatch_fraction(), use_3d_distortion_correction_,
    update_azimuth_and_distance_, timestamp_mismatch_fraction_threshold_);

  publish_diagnostics({latency_diagnostics, distortion_corrector_diagnostics});
}

void DistortionCorrectorComponent::update_angle_conversion(PointCloud2 & pointcloud)
{
  if (!update_azimuth_and_distance_ || angle_conversion_opt_.has_value()) return;

  const auto angle_conversion = distortion_corrector_->try_compute_angle_conversion(pointcloud);
  if (angle_conversion.has_value()) {
    angle_conversion_opt_ = *angle_conversion;
    RCLCPP_INFO(
      this->get_logger(),
      "Success to get the conversion formula between Cartesian coordinates and LiDAR azimuth "
      "coordinates");
  } else {
    RCLCPP_WARN_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000 /* ms */, angle_conversion.error());
    RCLCPP_ERROR_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000 /* ms */,
      "Failed to get the angle conversion between Cartesian coordinates and LiDAR azimuth "
      "coordinates. This pointcloud will not update azimuth and distance");
  }
}

void DistortionCorrectorComponent::log_undistortion_result(
  const UndistortionResult & result, const PointCloud2 & pointcloud)
{
  switch (result.validity) {
    case PointcloudValidity::kEmpty:
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), *get_clock(), 10000 /* ms */, "Input pointcloud is empty.");
      break;
    case PointcloudValidity::kMissingTimeStampField:
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), *get_clock(), 10000 /* ms */,
        "Required field time stamp doesn't exist in the point cloud.");
      break;
    case PointcloudValidity::kIncompatibleLayout:
      RCLCPP_ERROR(
        get_logger(), "The pointcloud layout is not compatible with PointXYZIRCAEDT. Aborting");
      if (utils::is_data_layout_compatible_with_point_xyziradrt(pointcloud)) {
        RCLCPP_ERROR(
          get_logger(),
          "The pointcloud layout is compatible with PointXYZIRADRT. You may be using legacy "
          "code/data");
      }
      break;
    case PointcloudValidity::kValid:
      break;
  }

  if (result.twist_queue_empty) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), *get_clock(), 10000 /* ms */, "Twist queue is empty.");
  }
  if (result.twist_timestamp_too_late) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), *get_clock(), 10000 /* ms */,
      "Twist time_stamp is too late. Could not interpolate.");
  }
  if (result.imu_timestamp_too_late) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), *get_clock(), 10000 /* ms */,
      "IMU time_stamp is too late. Could not interpolate.");
  }
}

void DistortionCorrectorComponent::publish_diagnostics(
  const std::vector<std::shared_ptr<const DiagnosticsBase>> & diagnostics)
{
  diagnostics_interface_->clear();

  std::string message;
  int worst_level = diagnostic_msgs::msg::DiagnosticStatus::OK;

  for (const auto & diag : diagnostics) {
    diag->add_to_interface(*diagnostics_interface_);
    if (const auto status = diag->evaluate_status(); status.has_value()) {
      worst_level = std::max(worst_level, status->first);
      if (!message.empty()) {
        message += " / ";
      }
      message += status->second;
    }
  }

  if (message.empty()) {
    message = "Distortion correction successful";
  }

  diagnostics_interface_->update_level_and_message(static_cast<int8_t>(worst_level), message);
  diagnostics_interface_->publish(this->get_clock()->now());
}

}  // namespace autoware::pointcloud_preprocessor

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::pointcloud_preprocessor::DistortionCorrectorComponent)
