// Copyright 2020 Tier IV, Inc.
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

/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2009, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * $Id: filter.cpp 35876 2011-02-09 01:04:36Z rusu $
 *
 */

#include "autoware/pointcloud_preprocessor/filter.hpp"

#include "autoware/pointcloud_preprocessor/utility/memory.hpp"

#include <pcl_ros/transforms.hpp>

#include <pcl/common/io.h>

#include <memory>
#include <set>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace
{
// message_filters::Subscriber::subscribe() takes only rmw_qos_profile_t on Humble and Jazzy, and
// only rclcpp::QoS on Lyrical. The agnocast_wrapper subscriber takes rmw_qos_profile_t.
template <typename SubscriberT, typename NodeT>
void subscribe_with_qos(
  SubscriberT & subscriber, NodeT * node, const std::string & topic, const rclcpp::QoS & qos)
{
  // Cppcheck 2.13 cannot parse a bare decltype as the return type, and it wants const for auto &.
  auto accepts_qos = [](auto && s) -> std::void_t<decltype(s.subscribe(node, topic, qos))> {};
  if constexpr (std::is_invocable_v<decltype(accepts_qos), SubscriberT &>) {
    subscriber.subscribe(node, topic, qos);
  } else {
    subscriber.subscribe(node, topic, qos.get_rmw_qos_profile());
  }
}
}  // namespace

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
template <typename NodeT>
autoware::pointcloud_preprocessor::FilterBase<NodeT>::FilterBase(
  const std::string & filter_name, const rclcpp::NodeOptions & options)
: NodeT(filter_name, options), filter_field_name_(filter_name)
{
  // Set parameters (moved from NodeletLazy onInit)
  {
    tf_input_frame_ = static_cast<std::string>(this->declare_parameter("input_frame", ""));
    tf_output_frame_ = static_cast<std::string>(this->declare_parameter("output_frame", ""));
    max_queue_size_ = static_cast<std::size_t>(this->declare_parameter("max_queue_size", 5));

    // ---[ Optional parameters
    use_indices_ = static_cast<bool>(this->declare_parameter("use_indices", false));
    latched_indices_ = static_cast<bool>(this->declare_parameter("latched_indices", false));
    approximate_sync_ = static_cast<bool>(this->declare_parameter("approximate_sync", false));

    RCLCPP_DEBUG_STREAM(
      this->get_logger(),
      "Filter (as Component) successfully created with the following parameters:"
        << std::endl
        << " - approximate_sync : " << (approximate_sync_ ? "true" : "false") << std::endl
        << " - use_indices      : " << (use_indices_ ? "true" : "false") << std::endl
        << " - latched_indices  : " << (latched_indices_ ? "true" : "false") << std::endl
        << " - max_queue_size   : " << max_queue_size_);
  }

  // Set publisher
  {
    using PublisherOptionsT =
      std::conditional_t<kIsAgnocastNode, AUTOWARE_PUBLISHER_OPTIONS, rclcpp::PublisherOptions>;
    PublisherOptionsT pub_options;
    pub_options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
    pub_output_ = this->template create_publisher<PointCloud2>(
      "output", rclcpp::SensorDataQoS().keep_last(max_queue_size_), pub_options);
  }

  subscribe(filter_name);

  // Set tf_listener, tf_buffer.
  setup_tf();

  // Set parameter service callback
  set_param_res_filter_ = this->add_on_set_parameters_callback(
    std::bind(&FilterBase::filter_param_callback, this, std::placeholders::_1));

  published_time_publisher_ =
    std::make_unique<autoware_utils::BasicPublishedTimePublisher<NodeT>>(this);
  RCLCPP_DEBUG(this->get_logger(), "[Filter Constructor] successfully created.");
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::setup_tf()
{
  managed_tf_buffer_ = std::make_unique<managed_transform_buffer::ManagedTransformBuffer>();
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::subscribe()
{
  std::string filter_name = "";
  subscribe(filter_name);
}

template <typename NodeT>
template <
  template <typename...> class Policy, template <typename...> class AgnocastPolicy,
  typename Callback>
auto autoware::pointcloud_preprocessor::FilterBase<NodeT>::make_sync(Callback callback)
  -> std::shared_ptr<SyncPolicy<Policy, AgnocastPolicy>>
{
  auto sync = std::make_shared<SyncPolicy<Policy, AgnocastPolicy>>(
    SyncPolicyArg<Policy, AgnocastPolicy>(max_queue_size_), sub_input_filter_, sub_indices_filter_);
  sync->registerCallback(callback, this);
  return sync;
}

template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::subscribe(
  const std::string & filter_name)
{
  // TODO(sykwer): Change the corresponding node to subscribe to `faster_input_indices_callback`
  // each time a child class supports the faster version.
  // When all the child classes support the faster version, this workaround is deleted.
  std::set<std::string> supported_nodes = {
    "CropBoxFilter", "RingOutlierFilter", "VoxelGridDownsampleFilter", "ScanGroundFilter",
    "PointCloudDensifier"};
  auto callback = supported_nodes.find(filter_name) != supported_nodes.end()
                    ? &FilterBase::faster_input_indices_callback
                    : &FilterBase::input_indices_callback;

  if (use_indices_) {
    // Subscribe to the input using a filter
    subscribe_with_qos(
      sub_input_filter_, this, "input", rclcpp::SensorDataQoS().keep_last(max_queue_size_));
    subscribe_with_qos(
      sub_indices_filter_, this, "indices", rclcpp::SensorDataQoS().keep_last(max_queue_size_));

    if (approximate_sync_) {
      sync_input_indices_a_ =
        make_sync<sync_policies::ApproximateTime, agnocast_mf::sync_policies::ApproximateTime>(
          callback);
    } else {
      sync_input_indices_e_ =
        make_sync<sync_policies::ExactTime, agnocast_mf::sync_policies::ExactTime>(callback);
    }
  } else {
    // Subscribe in an old fashion to input only (no filters)
    // CAN'T use auto-type here.
    std::function<void(const PointCloud2ConstPtr)> cb =
      std::bind(callback, this, std::placeholders::_1, PointIndicesConstPtr());
    sub_input_ = this->template create_subscription<PointCloud2>(
      "input", rclcpp::SensorDataQoS().keep_last(max_queue_size_), cb);
  }
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::unsubscribe()
{
  if (use_indices_) {
    sub_input_filter_.unsubscribe();
    sub_indices_filter_.unsubscribe();
    if (approximate_sync_) {
      sync_input_indices_a_.reset();
    } else {
      sync_input_indices_e_.reset();
    }
  } else {
    sub_input_.reset();
  }
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// TODO(sykwer): Temporary Implementation: Delete this function definition when all the filter nodes
// conform to new API.
template <typename NodeT>
typename autoware::pointcloud_preprocessor::FilterBase<NodeT>::OutputMessagePtr
autoware::pointcloud_preprocessor::FilterBase<NodeT>::allocate_output_message()
{
  if constexpr (kIsAgnocastNode) {
    return ALLOCATE_OUTPUT_MESSAGE_UNIQUE(pub_output_);
  } else {
    return std::make_unique<PointCloud2>();
  }
}

template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::compute_publish(
  const PointCloud2ConstPtr & input, const IndicesPtr & indices)
{
  auto output = allocate_output_message();

  // Call the virtual method in the child
  filter(input, indices, *output);

  if (!convert_output_costly(output)) return;

  // Copy timestamp to keep it
  output->header.stamp = input->header.stamp;

  // Publish a boost shared ptr
  pub_output_->publish(std::move(output));
  published_time_publisher_->publish_if_subscribed(pub_output_, input->header.stamp);
}

//////////////////////////////////////////////////////////////////////////////////////////////
template <typename NodeT>
rcl_interfaces::msg::SetParametersResult
autoware::pointcloud_preprocessor::FilterBase<NodeT>::filter_param_callback(
  const std::vector<rclcpp::Parameter> & p)
{
  std::scoped_lock lock(mutex_);

  if (get_param(p, "input_frame", tf_input_frame_)) {
    RCLCPP_DEBUG(this->get_logger(), "Setting the input TF frame to: %s.", tf_input_frame_.c_str());
  }
  if (get_param(p, "output_frame", tf_output_frame_)) {
    RCLCPP_DEBUG(
      this->get_logger(), "Setting the output TF frame to: %s.", tf_output_frame_.c_str());
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";

  return result;
}

//////////////////////////////////////////////////////////////////////////////////////////////
// TODO(sykwer): Temporary Implementation: Delete this function definition when all the filter nodes
// conform to new API.
template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::input_indices_callback(
  const PointCloud2ConstPtr cloud, const PointIndicesConstPtr indices)
{
  if (!is_valid(cloud, this->get_logger(), *this->get_clock())) {
    RCLCPP_ERROR(this->get_logger(), "[input_indices_callback] Invalid input!");
    return;
  }

  /// DEBUG
  if (indices) {
    if (!is_valid_indices(indices, cloud->width * cloud->height, this->get_logger())) {
      RCLCPP_ERROR(this->get_logger(), "[input_indices_callback] Invalid indices!");
      return;
    }

    RCLCPP_DEBUG(
      this->get_logger(),
      "[input_indices_callback]\n"
      "   - PointCloud with %d data points (%s), stamp %f, and frame %s on input topic received.\n"
      "   - PointIndices with %zu values, stamp %f, and frame %s on indices topic received.",
      cloud->width * cloud->height, pcl::getFieldsList(*cloud).c_str(),
      rclcpp::Time(cloud->header.stamp).seconds(), cloud->header.frame_id.c_str(),
      indices->indices.size(), rclcpp::Time(indices->header.stamp).seconds(),
      indices->header.frame_id.c_str());
  } else {
    RCLCPP_DEBUG(
      this->get_logger(),
      "[input_indices_callback] PointCloud with %d data points and frame %s on input topic "
      "received.",
      cloud->width * cloud->height, cloud->header.frame_id.c_str());
  }
  ///

  // Check whether the user has given a different input TF frame
  tf_input_orig_frame_ = cloud->header.frame_id;
  PointCloud2ConstPtr cloud_tf;
  if (!tf_input_frame_.empty() && cloud->header.frame_id != tf_input_frame_) {
    RCLCPP_DEBUG(
      this->get_logger(), "[input_indices_callback] Transforming input dataset from %s to %s.",
      cloud->header.frame_id.c_str(), tf_input_frame_.c_str());
    // Save the original frame ID
    // Convert the cloud into the different frame
    PointCloud2 cloud_transformed;

    if (!transform_pointcloud(tf_input_frame_, *cloud, cloud_transformed)) {
      return;
    }
    cloud_tf = std::make_shared<PointCloud2>(cloud_transformed);
  } else {
    cloud_tf = cloud;
  }
  // Need setInputCloud () here because we have to extract x/y/z
  IndicesPtr vindices;
  if (indices) {
    vindices.reset(new std::vector<int>(indices->indices));
  }

  compute_publish(cloud_tf, vindices);
}

// Returns false in error cases
template <typename NodeT>
bool autoware::pointcloud_preprocessor::FilterBase<NodeT>::calculate_transform_matrix(
  const std::string & target_frame, const sensor_msgs::msg::PointCloud2 & from,
  TransformInfo & transform_info /*output*/)
{
  transform_info.need_transform = false;

  if (target_frame.empty() || from.header.frame_id == target_frame) return true;

  RCLCPP_DEBUG(
    this->get_logger(), "[get_transform_matrix] Transforming input dataset from %s to %s.",
    from.header.frame_id.c_str(), target_frame.c_str());

  auto eigen_transform_opt =
    lookup_transform_matrix(target_frame, from.header.frame_id, from.header.stamp);
  if (!eigen_transform_opt) {
    return false;
  }

  transform_info.eigen_transform = *eigen_transform_opt;
  transform_info.need_transform = true;
  return true;
}

// Returns false in error cases
template <typename NodeT>
bool autoware::pointcloud_preprocessor::FilterBase<NodeT>::prepare_input_frame(
  PointCloud2ConstPtr & cloud, TransformInfo & transform_info /*output*/)
{
  if (applies_transform_info()) {
    // For performance reason, defer the transform computation.
    // Do not use pcl_ros::transformPointCloud(). It's too slow due to the unnecessary copy.
    return calculate_transform_matrix(tf_input_frame_, *cloud, transform_info);
  }

  transform_info.need_transform = false;
  if (tf_input_frame_.empty() || cloud->header.frame_id == tf_input_frame_) return true;

  // Transform the cloud here, so that the filter does not have to. No transform happens in the
  // standard Autoware configuration, where input_frame is empty or the frame of the input.
  auto cloud_transformed = std::make_shared<PointCloud2>();
  if (!transform_pointcloud(tf_input_frame_, *cloud, *cloud_transformed)) return false;
  cloud = cloud_transformed;
  return true;
}

template <typename NodeT>
bool autoware::pointcloud_preprocessor::FilterBase<NodeT>::transform_pointcloud(
  const std::string & target_frame, const sensor_msgs::msg::PointCloud2 & in,
  sensor_msgs::msg::PointCloud2 & out)
{
  return managed_tf_buffer_->transformPointcloud(
    target_frame, in, out, in.header.stamp, rclcpp::Duration::from_seconds(1.0),
    this->get_logger());
}

template <typename NodeT>
std::optional<Eigen::Matrix4f>
autoware::pointcloud_preprocessor::FilterBase<NodeT>::lookup_transform_matrix(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & stamp)
{
  return managed_tf_buffer_->getTransform<Eigen::Matrix4f>(
    target_frame, source_frame, stamp, rclcpp::Duration::from_seconds(1.0), this->get_logger());
}

// Returns false in error cases
template <typename NodeT>
bool autoware::pointcloud_preprocessor::FilterBase<NodeT>::convert_output_costly(
  OutputMessagePtr & output)
{
  // In terms of performance, we should avoid using pcl_ros library function,
  // but this code path isn't reached in the main use case of Autoware, so it's left as is for now.
  if (!tf_output_frame_.empty() && output->header.frame_id != tf_output_frame_) {
    RCLCPP_DEBUG(
      this->get_logger(), "[convert_output_costly] Transforming output dataset from %s to %s.",
      output->header.frame_id.c_str(), tf_output_frame_.c_str());

    // Convert the cloud into the different frame
    auto cloud_transformed = allocate_output_message();

    if (!transform_pointcloud(tf_output_frame_, *output, *cloud_transformed)) {
      RCLCPP_ERROR(
        this->get_logger(),
        "[convert_output_costly] Error converting output dataset from %s to %s.",
        output->header.frame_id.c_str(), tf_output_frame_.c_str());
      return false;
    }

    output = std::move(cloud_transformed);
  }

  // Same as the comment above
  if (tf_output_frame_.empty() && output->header.frame_id != tf_input_orig_frame_) {
    // No tf_output_frame given, transform the dataset to its original frame
    RCLCPP_DEBUG(
      this->get_logger(), "[convert_output_costly] Transforming output dataset from %s back to %s.",
      output->header.frame_id.c_str(), tf_input_orig_frame_.c_str());

    auto cloud_transformed = allocate_output_message();

    if (!transform_pointcloud(tf_input_orig_frame_, *output, *cloud_transformed)) {
      return false;
    }

    output = std::move(cloud_transformed);
  }

  return true;
}

// TODO(sykwer): Temporary Implementation: Rename this function to `input_indices_callback()` when
// all the filter nodes conform to new API. Then delete the old `input_indices_callback()` defined
// above.
template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::faster_input_indices_callback(
  const PointCloud2ConstPtr cloud, const PointIndicesConstPtr indices)
{
  if (
    !utils::is_data_layout_compatible_with_point_xyzircaedt(*cloud) &&
    !utils::is_data_layout_compatible_with_point_xyzirc(*cloud)) {
    RCLCPP_ERROR(
      this->get_logger(),
      "The pointcloud layout is not compatible with PointXYZIRCAEDT or PointXYZIRC. Aborting");

    if (utils::is_data_layout_compatible_with_point_xyziradrt(*cloud)) {
      RCLCPP_ERROR(
        this->get_logger(),
        "The pointcloud layout is compatible with PointXYZIRADRT. You may be using legacy "
        "code/data");
    }

    if (utils::is_data_layout_compatible_with_point_xyzi(*cloud)) {
      RCLCPP_ERROR(
        this->get_logger(),
        "The pointcloud layout is compatible with PointXYZI. You may be using legacy "
        "code/data");
    }

    return;
  }

  if (!is_valid(cloud, this->get_logger(), *this->get_clock())) {
    RCLCPP_ERROR(this->get_logger(), "[input_indices_callback] Invalid input!");
    return;
  }

  if (indices) {
    if (!is_valid_indices(indices, cloud->width * cloud->height, this->get_logger())) {
      RCLCPP_ERROR(this->get_logger(), "[input_indices_callback] Invalid indices!");
      return;
    }

    RCLCPP_DEBUG(
      this->get_logger(),
      "[input_indices_callback]\n"
      "   - PointCloud with %d data points (%s), stamp %f, and frame %s on input topic received.\n"
      "   - PointIndices with %zu values, stamp %f, and frame %s on indices topic received.",
      cloud->width * cloud->height, pcl::getFieldsList(*cloud).c_str(),
      rclcpp::Time(cloud->header.stamp).seconds(), cloud->header.frame_id.c_str(),
      indices->indices.size(), rclcpp::Time(indices->header.stamp).seconds(),
      indices->header.frame_id.c_str());
  } else {
    RCLCPP_DEBUG(
      this->get_logger(),
      "[input_indices_callback] PointCloud with %d data points and frame %s on input topic "
      "received.",
      cloud->width * cloud->height, cloud->header.frame_id.c_str());
  }

  tf_input_orig_frame_ = cloud->header.frame_id;

  TransformInfo transform_info;
  PointCloud2ConstPtr cloud_to_filter = cloud;
  if (!prepare_input_frame(cloud_to_filter, transform_info)) return;

  // Need setInputCloud() here because we have to extract x/y/z
  IndicesPtr vindices;
  if (indices) {
    vindices.reset(new std::vector<int>(indices->indices));
  }

  auto output = allocate_output_message();

  // TODO(sykwer): Change to `filter()` call after when the filter nodes conform to new API.
  faster_filter(cloud_to_filter, vindices, *output, transform_info);

  if (!convert_output_costly(output)) return;

  output->header.stamp = cloud->header.stamp;
  pub_output_->publish(std::move(output));
  published_time_publisher_->publish_if_subscribed(pub_output_, cloud->header.stamp);
}

// TODO(sykwer): Temporary Implementation: Remove this interface when all the filter nodes conform
// to new API. It's not a pure virtual function so that a child class does not have to implement
// this function.
template <typename NodeT>
void autoware::pointcloud_preprocessor::FilterBase<NodeT>::faster_filter(
  const PointCloud2ConstPtr & input, const IndicesPtr & indices, PointCloud2 & output,
  const TransformInfo & transform_info)
{
  (void)input;
  (void)indices;
  (void)output;
  (void)transform_info;
}

template class autoware::pointcloud_preprocessor::FilterBase<rclcpp::Node>;
template class autoware::pointcloud_preprocessor::FilterBase<autoware::agnocast_wrapper::Node>;
