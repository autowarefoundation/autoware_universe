// Copyright 2026 NEWSLab, National Taiwan University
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

#include "autoware/cuda_pointcloud_preprocessor/cuda_crop_box_filter/cuda_crop_box_filter_node.hpp"

#include "autoware/cuda_pointcloud_preprocessor/crop_box_parameters.hpp"
#include "autoware/cuda_pointcloud_preprocessor/filter_diagnostics.hpp"
#include "autoware/cuda_pointcloud_preprocessor/transform_utils.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/crop_box_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/latency_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/pass_rate_diagnostics.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace autoware::cuda_pointcloud_preprocessor
{

CudaCropBoxFilterNode::CudaCropBoxFilterNode(const rclcpp::NodeOptions & node_options)
: Node("cuda_crop_box_filter", node_options),
  base_frame_(declare_parameter<std::string>("base_frame")),
  processing_time_threshold_sec_(declare_parameter<double>("processing_time_threshold_sec")),
  tf2_buffer_(get_clock()),
  tf2_listener_(tf2_buffer_)
{
  filter_ = std::make_unique<CudaCropBoxFilter>(
    declare_crop_box_parameters(*this), declare_parameter<int64_t>("max_mem_pool_size_in_byte"));

  pub_ =
    std::make_unique<cuda_blackboard::CudaBlackboardPublisher<cuda_blackboard::CudaPointCloud2>>(
      *this, "~/output/pointcloud");

  stop_watch_ = std::make_unique<autoware_utils::StopWatch<std::chrono::milliseconds>>();
  stop_watch_->tic("processing_time");
  debug_publisher_ = std::make_unique<autoware_utils::DebugPublisher>(this, get_name());
  diagnostics_interface_ =
    std::make_unique<autoware_utils::DiagnosticsInterface>(this, get_fully_qualified_name());

  sub_ =
    std::make_shared<cuda_blackboard::CudaBlackboardSubscriber<cuda_blackboard::CudaPointCloud2>>(
      *this, "~/input/pointcloud",
      std::bind(&CudaCropBoxFilterNode::pointcloud_callback, this, std::placeholders::_1),
      filter_->stream());
}

void CudaCropBoxFilterNode::pointcloud_callback(
  const cuda_blackboard::CudaPointCloud2::ConstSharedPtr msg)
{
  stop_watch_->toc("processing_time", true);

  std::optional<TransformStruct> transform;
  if (msg->header.frame_id != base_frame_) {
    try {
      transform = to_transform_struct(
        tf2_buffer_.lookupTransform(base_frame_, msg->header.frame_id, tf2::TimePointZero)
          .transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", ex.what());
      return;
    }
  }

  CudaCropBoxFilter::Result result;
  try {
    result = filter_->filter(*msg, transform);
  } catch (const std::invalid_argument & ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "%s", ex.what());
    return;
  }
  result.cloud->header.frame_id = base_frame_;

  const auto num_output_points = static_cast<int>(result.cloud->width);
  pub_->publish(std::move(result.cloud));
  publish_frame_diagnostics(*msg, num_output_points, result.num_nan_points);
}

void CudaCropBoxFilterNode::publish_frame_diagnostics(
  const cuda_blackboard::CudaPointCloud2 & input, const int num_output_points,
  const int num_nan_points)
{
  const double processing_time_ms = stop_watch_->toc("processing_time", true);
  const double pipeline_latency_ms = (now() - input.header.stamp).seconds() * 1e3;
  publish_diagnostics(
    *diagnostics_interface_,
    {std::make_shared<autoware::pointcloud_preprocessor::LatencyDiagnostics>(
       input.header.stamp, processing_time_ms, pipeline_latency_ms,
       processing_time_threshold_sec_ * 1e3),
     std::make_shared<autoware::pointcloud_preprocessor::PassRateDiagnostics>(
       static_cast<int>(input.width * input.height), num_output_points),
     std::make_shared<autoware::pointcloud_preprocessor::CropBoxDiagnostics>(num_nan_points)},
    "CudaCropBoxFilter operating normally", now());

  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", processing_time_ms);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/latency_ms", pipeline_latency_ms);
}

}  // namespace autoware::cuda_pointcloud_preprocessor

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::cuda_pointcloud_preprocessor::CudaCropBoxFilterNode)
