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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_CROP_BOX_FILTER__CUDA_CROP_BOX_FILTER_NODE_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_CROP_BOX_FILTER__CUDA_CROP_BOX_FILTER_NODE_HPP_

#include "autoware/cuda_pointcloud_preprocessor/cuda_crop_box_filter/cuda_crop_box_filter.hpp"

#include <autoware_utils/ros/debug_publisher.hpp>
#include <autoware_utils/ros/diagnostics_interface.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <cuda_blackboard/cuda_adaptation.hpp>
#include <cuda_blackboard/cuda_blackboard_publisher.hpp>
#include <cuda_blackboard/cuda_blackboard_subscriber.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <chrono>
#include <memory>
#include <string>

namespace autoware::cuda_pointcloud_preprocessor
{

class CudaCropBoxFilterNode : public rclcpp::Node
{
public:
  explicit CudaCropBoxFilterNode(const rclcpp::NodeOptions & node_options);

private:
  void pointcloud_callback(const cuda_blackboard::CudaPointCloud2::ConstSharedPtr msg);

  void publish_frame_diagnostics(
    const cuda_blackboard::CudaPointCloud2 & input, int num_output_points, int num_nan_points);

  std::string base_frame_;
  double processing_time_threshold_sec_{};

  tf2_ros::Buffer tf2_buffer_;
  tf2_ros::TransformListener tf2_listener_;

  std::unique_ptr<CudaCropBoxFilter> filter_;
  std::unique_ptr<cuda_blackboard::CudaBlackboardPublisher<cuda_blackboard::CudaPointCloud2>> pub_;

  std::unique_ptr<autoware_utils::StopWatch<std::chrono::milliseconds>> stop_watch_;
  std::unique_ptr<autoware_utils::DebugPublisher> debug_publisher_;
  std::unique_ptr<autoware_utils::DiagnosticsInterface> diagnostics_interface_;

  // Last, so that no callback runs on destroyed members
  std::shared_ptr<cuda_blackboard::CudaBlackboardSubscriber<cuda_blackboard::CudaPointCloud2>> sub_;
};

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_CROP_BOX_FILTER__CUDA_CROP_BOX_FILTER_NODE_HPP_
