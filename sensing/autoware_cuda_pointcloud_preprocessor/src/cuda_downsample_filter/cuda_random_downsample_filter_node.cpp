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

#include "autoware/cuda_pointcloud_preprocessor/cuda_downsample_filter/cuda_random_downsample_filter_node.hpp"

#include "autoware/cuda_pointcloud_preprocessor/filter_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/latency_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/pass_rate_diagnostics.hpp"

#include <functional>
#include <memory>
#include <utility>

namespace autoware::cuda_pointcloud_preprocessor
{

CudaRandomDownsampleFilterNode::CudaRandomDownsampleFilterNode(
  const rclcpp::NodeOptions & node_options)
: Node("cuda_random_downsample_filter", node_options),
  processing_time_threshold_sec_(declare_parameter<double>("processing_time_threshold_sec"))
{
  const auto sample_num = declare_parameter<int64_t>("sample_num");
  const auto max_mem_pool_size_in_byte = declare_parameter<int64_t>("max_mem_pool_size_in_byte");
  filter_ = std::make_unique<CudaRandomDownsampleFilter>(sample_num, max_mem_pool_size_in_byte);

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
      std::bind(&CudaRandomDownsampleFilterNode::pointcloud_callback, this, std::placeholders::_1),
      filter_->stream());
}

void CudaRandomDownsampleFilterNode::pointcloud_callback(
  const cuda_blackboard::CudaPointCloud2::ConstSharedPtr msg)
{
  stop_watch_->toc("processing_time", true);

  auto output = filter_->filter(*msg);
  const auto num_output_points = static_cast<int>(output->width);
  pub_->publish(std::move(output));

  const double processing_time_ms = stop_watch_->toc("processing_time", true);
  const double pipeline_latency_ms = (now() - msg->header.stamp).seconds() * 1e3;
  publish_diagnostics(
    *diagnostics_interface_,
    {std::make_shared<autoware::pointcloud_preprocessor::LatencyDiagnostics>(
       msg->header.stamp, processing_time_ms, pipeline_latency_ms,
       processing_time_threshold_sec_ * 1e3),
     std::make_shared<autoware::pointcloud_preprocessor::PassRateDiagnostics>(
       static_cast<int>(msg->width * msg->height), num_output_points)},
    "CudaRandomDownsampleFilter operating normally", now());

  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", processing_time_ms);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/latency_ms", pipeline_latency_ms);
}

}  // namespace autoware::cuda_pointcloud_preprocessor

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(
  autoware::cuda_pointcloud_preprocessor::CudaRandomDownsampleFilterNode)
