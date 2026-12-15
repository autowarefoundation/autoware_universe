// Copyright 2025 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/bevfusion/bevfusion_node.hpp"
#include "autoware/bevfusion/utils.hpp"

#include <image_transport/image_transport.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

// Contains implementations of functions other than constructor,destructor, topic callbacks for
// BEVFusionNode Separated to reduce code complexity of bevfusion_node.cpp
namespace
{
template <typename NodeT>
auto create_image_subscription(
  NodeT & node, const std::string & topic, const image_transport::Subscriber::Callback & callback,
  const std::string & transport, const rclcpp::QoS & qos)
{
  auto accepts_qos = [](auto && n) -> std::void_t<decltype(image_transport::create_subscription(
                                     n, topic, callback, transport, qos))> {};
  if constexpr (std::is_invocable_v<decltype(accepts_qos), NodeT &>) {
    return image_transport::create_subscription(node, topic, callback, transport, qos);
  } else {
    return image_transport::create_subscription(
      &node, topic, callback, transport, qos.get_rmw_qos_profile());
  }
}
}  // namespace

namespace autoware::bevfusion
{

void BEVFusionNode::validateParameters(
  const std::vector<float> & point_cloud_range, const std::vector<float> & voxel_size)
{
  if (point_cloud_range.size() != 6) {
    RCLCPP_ERROR(rclcpp::get_logger("bevfusion"), "The size of point_cloud_range != 6");
    throw std::runtime_error("The size of point_cloud_range != 6");
  }
  if (voxel_size.size() != 3) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("bevfusion"), "The size of voxel_size != 3");
    throw std::runtime_error("The size of voxel_size != 3");
  }
}

void BEVFusionNode::initializeSensorFusionSubscribers(
  std::int64_t num_cameras, const ImagePreProcessingParams & image_pre_processing_params)
{
  if (!sensor_fusion_) {
    return;
  }

  image_subs_.resize(num_cameras);
  camera_info_subs_.resize(num_cameras);
  lidar2camera_extrinsics_.resize(num_cameras);
  camera_data_ptrs_.resize(num_cameras);
  camera_matrices_ptrs_.resize(num_cameras);

  auto resolve_topic_name = [this](const std::string & query) {
    return this->get_node_topics_interface()->resolve_topic_name(query);
  };
  const std::string transport = use_compressed_images_ ? "compressed" : "raw";

  for (std::int64_t camera_id = 0; camera_id < num_cameras; ++camera_id) {
    // First construct CameraMatrices, CameraMatrices is shared by multiple CameraData for the same
    // camera_id
    camera_matrices_ptrs_[camera_id] = std::make_shared<CameraMatrices>();

    // Then construct CameraData
    camera_data_ptrs_[camera_id] = std::make_unique<CameraData>(
      this, static_cast<int>(camera_id), image_pre_processing_params,
      camera_matrices_ptrs_[camera_id]);

    // Explicitly resolve the topic name using the node name and namespace, please check
    // https://github.com/ros-perception/image_transport_plugins/issues/155
    const std::string base_topic = resolve_topic_name("~/input/image" + std::to_string(camera_id));
    const auto callback = std::bind(
      &BEVFusionNode::imageCallback, this, std::placeholders::_1,
      static_cast<std::size_t>(camera_id));
    image_subs_[camera_id] =
      create_image_subscription(*this, base_topic, callback, transport, rclcpp::SensorDataQoS{});

    camera_info_subs_[camera_id] = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "~/input/camera_info" + std::to_string(camera_id), rclcpp::SensorDataQoS{}.keep_last(1),
      [this, camera_id](const sensor_msgs::msg::CameraInfo & msg) {
        this->cameraInfoCallback(msg, camera_id);
      });
  }
}

bool BEVFusionNode::areAllSensorDataAvailable() const
{
  return extrinsics_available_ && images_available_ && intrinsics_available_;
}

bool BEVFusionNode::checkSensorFusionReadiness()
{
  if (!sensor_fusion_) {
    return true;
  }

  if (!areAllSensorDataAvailable()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Sensor fusion mode enabled but missing required data: extrinsics_available=%s, "
      "images_available=%s, intrinsics_available=%s. Skipping detection",
      extrinsics_available_ ? "true" : "false", images_available_ ? "true" : "false",
      intrinsics_available_ ? "true" : "false");
    return false;
  }

  return true;
}

void BEVFusionNode::precomputeIntrinsicsExtrinsics()
{
  if (!sensor_fusion_ || intrinsics_extrinsics_precomputed_) {
    return;
  }

  std::vector<sensor_msgs::msg::CameraInfo> camera_info_msgs;
  std::vector<Matrix4f> lidar2camera_extrinsics;

  try {
    std::transform(
      camera_data_ptrs_.begin(), camera_data_ptrs_.end(), std::back_inserter(camera_info_msgs),
      [](const auto & camera_data) { return camera_data->camera_info_value(); });
  } catch (const std::runtime_error & e) {
    RCLCPP_WARN_STREAM(
      rclcpp::get_logger("bevfusion"), "Camera info is not available for some cameras!");
    return;
  }

  std::transform(
    lidar2camera_extrinsics_.begin(), lidar2camera_extrinsics_.end(),
    std::back_inserter(lidar2camera_extrinsics), [](const auto & opt) { return *opt; });

  detector_ptr_->setIntrinsicsExtrinsics(camera_info_msgs, lidar2camera_extrinsics);
  intrinsics_extrinsics_precomputed_ = true;
}

void BEVFusionNode::computeCameraMasks(double lidar_stamp)
{
  camera_masks_.resize(camera_data_ptrs_.size());
  for (std::size_t i = 0; i < camera_masks_.size(); ++i) {
    auto camera_mask_timestamp = rclcpp::Time(camera_data_ptrs_[i]->image_msg()->header.stamp);
    camera_masks_[i] =
      (lidar_stamp - camera_mask_timestamp.seconds()) < max_camera_lidar_delay_ ? 1.0 : 0.f;
  }
}

void BEVFusionNode::publishDetectionResults(
  const autoware_perception_msgs::msg::DetectedObjects & output_msg,
  const std_msgs::msg::Header & header)
{
  const auto objects_sub_count =
    objects_pub_->get_subscription_count() + objects_pub_->get_intra_process_subscription_count();

  if (objects_sub_count > 0) {
    objects_pub_->publish(output_msg);
    published_time_pub_->publish_if_subscribed(objects_pub_, output_msg.header.stamp);
  }

  diagnostics_detector_trt_->publish(header.stamp);
}

void BEVFusionNode::publishDebugInfo(
  const std::unordered_map<std::string, double> & proc_timing, const std_msgs::msg::Header & header)
{
  if (!debug_publisher_ptr_ || !stop_watch_ptr_) {
    return;
  }

  const double cyclic_time_ms = stop_watch_ptr_->toc("cyclic", true);
  const double processing_time_ms = stop_watch_ptr_->toc("processing/total", true);
  last_processing_time_ms_ = processing_time_ms;
  const double pipeline_latency_ms =
    std::chrono::duration<double, std::milli>(
      std::chrono::nanoseconds((this->get_clock()->now() - header.stamp).nanoseconds()))
      .count();

  debug_publisher_ptr_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/cyclic_time_ms", cyclic_time_ms);
  debug_publisher_ptr_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/pipeline_latency_ms", pipeline_latency_ms);
  debug_publisher_ptr_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time/total_ms", processing_time_ms);

  for (const auto & [topic, time_ms] : proc_timing) {
    debug_publisher_ptr_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      topic, time_ms);
  }
}

void BEVFusionNode::addNoInferenceDiagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & stat, std::stringstream & message)
{
  stat.add("is_processing_time_ms_in_expected_range", true);
  stat.add("processing_time_ms", 0.0);
  stat.add("is_consecutive_processing_delay_in_range", true);
  stat.add("consecutive_processing_delay_ms", 0.0);
  message << "Waiting for the node to perform inference.";
}

diagnostic_msgs::msg::DiagnosticStatus::_level_type BEVFusionNode::checkProcessingTimeStatus(
  diagnostic_updater::DiagnosticStatusWrapper & stat, std::stringstream & message,
  const rclcpp::Time & timestamp_now)
{
  if (last_processing_time_ms_ > max_allowed_processing_time_ms_) {
    stat.add("is_processing_time_ms_in_expected_range", false);

    message.clear();
    message << "Processing time exceeds the acceptable limit of " << max_allowed_processing_time_ms_
            << " ms by "
            << (last_processing_time_ms_.value_or(0.0) - max_allowed_processing_time_ms_) << " ms.";

    if (!last_in_time_processing_timestamp_) {
      last_in_time_processing_timestamp_ = timestamp_now;
    }

    return diagnostic_msgs::msg::DiagnosticStatus::WARN;
  }

  stat.add("is_processing_time_ms_in_expected_range", true);
  last_in_time_processing_timestamp_ = timestamp_now;
  return diagnostic_msgs::msg::DiagnosticStatus::OK;
}

diagnostic_msgs::msg::DiagnosticStatus::_level_type BEVFusionNode::checkConsecutiveDelays(
  diagnostic_updater::DiagnosticStatusWrapper & stat, std::stringstream & message,
  const rclcpp::Time & timestamp_now,
  diagnostic_msgs::msg::DiagnosticStatus::_level_type current_level)
{
  // if the last in time processing timestamp is not set, return the current level
  if (!last_in_time_processing_timestamp_) {
    return current_level;
  }
  const double delayed_state_duration =
    std::chrono::duration<double, std::milli>(
      std::chrono::nanoseconds(
        (timestamp_now - last_in_time_processing_timestamp_.value()).nanoseconds()))
      .count();

  if (delayed_state_duration > max_acceptable_consecutive_delay_ms_) {
    stat.add("is_consecutive_processing_delay_in_range", false);
    message << " Processing delay has consecutively exceeded the acceptable limit continuously.";
    stat.add("consecutive_processing_delay_ms", delayed_state_duration);
    return diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  }

  stat.add("is_consecutive_processing_delay_in_range", true);
  stat.add("consecutive_processing_delay_ms", delayed_state_duration);
  return current_level;
}

// Check the processing time and delayed timestamp
// If the node is consistently delayed, publish an error diagnostic message
void BEVFusionNode::diagnoseProcessingTime(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  const rclcpp::Time timestamp_now = this->get_clock()->now();
  diagnostic_msgs::msg::DiagnosticStatus::_level_type diag_level =
    diagnostic_msgs::msg::DiagnosticStatus::OK;
  std::stringstream message{"OK"};

  if (!last_processing_time_ms_) {
    addNoInferenceDiagnostics(stat, message);
  } else {
    diag_level = checkProcessingTimeStatus(stat, message, timestamp_now);
    stat.add("processing_time_ms", last_processing_time_ms_.value_or(0.0));
    diag_level = checkConsecutiveDelays(stat, message, timestamp_now, diag_level);
  }

  stat.summary(diag_level, message.str());
}

}  // namespace autoware::bevfusion
