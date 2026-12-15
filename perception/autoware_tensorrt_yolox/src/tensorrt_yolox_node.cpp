// Copyright 2022 TIER IV, Inc.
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

#include "autoware/tensorrt_yolox/tensorrt_yolox_node.hpp"

#include <memory>
#include <string>
#include <type_traits>

// cspell: ignore semseg

namespace
{
template <typename NodeT>
auto create_image_publisher(NodeT & node, const std::string & topic)
{
  const rclcpp::QoS qos{rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default)};
  auto accepts_qos =
    [](auto && n) -> std::void_t<decltype(image_transport::create_publisher(n, topic, qos))> {};
  if constexpr (std::is_invocable_v<decltype(accepts_qos), NodeT &>) {
    return image_transport::create_publisher(node, topic, qos);
  } else {
    return image_transport::create_publisher(&node, topic);
  }
}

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

namespace autoware::tensorrt_yolox
{
TrtYoloXNode::TrtYoloXNode(const rclcpp::NodeOptions & node_options)
: Node("tensorrt_yolox", node_options)
{
  {
    stop_watch_ptr_ = std::make_unique<autoware_utils::StopWatch<std::chrono::milliseconds>>();
    debug_publisher_ = std::make_unique<autoware_utils::DebugPublisher>(this, this->get_name());
    stop_watch_ptr_->tic("cyclic_time");
    stop_watch_ptr_->tic("processing_time");
  }
  using std::placeholders::_1;
  using std::chrono_literals::operator""ms;

  TrtYoloXDetectorConfig config;
  config.model_path = this->declare_parameter<std::string>("model_path");
  config.precision = this->declare_parameter<std::string>("precision");
  config.score_threshold = static_cast<float>(this->declare_parameter<double>("score_threshold"));
  config.nms_threshold = static_cast<float>(this->declare_parameter<double>("nms_threshold"));
  config.calibration_algorithm = this->declare_parameter<std::string>("calibration_algorithm");
  config.dla_core_id = this->declare_parameter<int>("dla_core_id");
  config.quantize_first_layer = this->declare_parameter<bool>("quantize_first_layer");
  config.quantize_last_layer = this->declare_parameter<bool>("quantize_last_layer");
  config.profile_per_layer = this->declare_parameter<bool>("profile_per_layer");
  config.clip_value = this->declare_parameter<double>("clip_value");
  config.calibration_image_list_path =
    this->declare_parameter<std::string>("calibration_image_list_path");
  config.gpu_id = this->declare_parameter<uint8_t>("gpu_id");

  const auto label_path = this->declare_parameter<std::string>("label_path");
  const auto semseg_color_map_path =
    this->declare_parameter<std::string>("semantic_segmentation_color_map_path", "");
  // if the remap file path is an empty string, it will not do remap the labels
  const auto roi_remap_path = this->declare_parameter<std::string>("roi_remap_path", "");
  const auto roi_to_semseg_remap_path =
    this->declare_parameter<std::string>("roi_to_semantic_segmentation_remap_path", "");

  // read the label / remap / color-map files into structured data outside the detector
  try {
    config.roi_labels = load_label_maps(label_path, roi_remap_path, roi_to_semseg_remap_path);
    config.semseg_color_map = load_segmentation_colormap(semseg_color_map_path);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load label files: %s", e.what());
    rclcpp::shutdown();
    return;
  }

  config.is_roi_overlap_semseg = declare_parameter<bool>("is_roi_overlap_segmentation");
  config.is_publish_color_mask = declare_parameter<bool>("is_publish_color_mask");
  config.overlap_roi_score_threshold = declare_parameter<float>("overlap_roi_score_threshold");

  try {
    detector_ = std::make_unique<TrtYoloXDetector>(config);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return;
  }
  RCLCPP_INFO(this->get_logger(), "GPU %d is selected for the inference!", config.gpu_id);

  timer_ =
    rclcpp::create_timer(this, get_clock(), 100ms, std::bind(&TrtYoloXNode::onConnect, this));

  objects_pub_ = this->create_publisher<tier4_perception_msgs::msg::DetectedObjectsWithFeature>(
    "~/out/objects", 1);
  mask_pub_ = create_image_publisher(*this, "~/out/mask");
  color_mask_pub_ = create_image_publisher(*this, "~/out/color_mask");
  image_pub_ = create_image_publisher(*this, "~/out/image");

  if (declare_parameter("build_only", false)) {
    RCLCPP_INFO(this->get_logger(), "TensorRT engine file is built and exit.");
    rclcpp::shutdown();
  }
}

void TrtYoloXNode::onConnect()
{
  using std::placeholders::_1;
  if (
    objects_pub_->get_subscription_count() == 0 &&
    objects_pub_->get_intra_process_subscription_count() == 0 &&
    image_pub_.getNumSubscribers() == 0 && mask_pub_.getNumSubscribers() == 0 &&
    color_mask_pub_.getNumSubscribers() == 0) {
    image_sub_.shutdown();
  } else if (!image_sub_) {
    const auto callback = std::bind(&TrtYoloXNode::onImage, this, _1);
    image_sub_ =
      create_image_subscription(*this, "~/in/image", callback, "raw", rclcpp::SensorDataQoS{});
  }
}

void TrtYoloXNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  stop_watch_ptr_->toc("processing_time", true);

  const auto result = detector_->detect(*msg);
  if (!result) {
    RCLCPP_ERROR(this->get_logger(), "detection failed: %s", result.error().c_str());
    return;
  }

  if (result->mask) {
    mask_pub_.publish(*result->mask);
  }

  image_pub_.publish(result->image);

  objects_pub_->publish(result->objects);

  if (debug_publisher_) {
    const double processing_time_ms = stop_watch_ptr_->toc("processing_time", true);
    const double cyclic_time_ms = stop_watch_ptr_->toc("cyclic_time", true);
    const double pipeline_latency_ms =
      std::chrono::duration<double, std::milli>(
        std::chrono::nanoseconds(
          (this->get_clock()->now() - result->objects.header.stamp).nanoseconds()))
        .count();
    debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "debug/cyclic_time_ms", cyclic_time_ms);
    debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "debug/processing_time_ms", processing_time_ms);
    debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "debug/pipeline_latency_ms", pipeline_latency_ms);
  }

  if (result->color_mask) {
    color_mask_pub_.publish(*result->color_mask);
  }
}

}  // namespace autoware::tensorrt_yolox

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::tensorrt_yolox::TrtYoloXNode)
