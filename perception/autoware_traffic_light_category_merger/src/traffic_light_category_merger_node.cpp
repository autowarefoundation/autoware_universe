// Copyright 2025 TIER IV, Inc.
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

#include "traffic_light_category_merger_node.hpp"

#include <memory>

namespace
{
// message_filters on ROS 2 Lyrical and later takes rclcpp::QoS, and removed subscriber.h.
auto to_message_filters_qos(const rclcpp::QoS & qos)
{
#if __has_include(<message_filters/subscriber.h>)
  return qos.get_rmw_qos_profile();
#else
  return qos;
#endif
}
}  // namespace

namespace autoware::traffic_light
{

TrafficLightCategoryMergerNode::TrafficLightCategoryMergerNode(
  const rclcpp::NodeOptions & node_options)
: rclcpp::Node("traffic_light_category_merger_node", node_options),
  car_signal_sub_(this, "input/car_signals", to_message_filters_qos(rclcpp::QoS{1})),
  pedestrian_signal_sub_(this, "input/pedestrian_signals", to_message_filters_qos(rclcpp::QoS{1})),
  sync_(SyncPolicy(10), car_signal_sub_, pedestrian_signal_sub_)
{
  using std::placeholders::_1;
  using std::placeholders::_2;
  sync_.registerCallback(
    std::bind(&TrafficLightCategoryMergerNode::signals_callback, this, _1, _2));
  pub_traffic_light_signals_ =
    create_publisher<TrafficLightArray>("output/traffic_signals", rclcpp::QoS{1});
}

void TrafficLightCategoryMergerNode::signals_callback(
  const TrafficLightArray::ConstSharedPtr & car_signals_msg,
  const TrafficLightArray::ConstSharedPtr & pedestrian_signals_msg)
{
  const TrafficLightArray output =
    TrafficLightCategoryMerger::merge(*car_signals_msg, *pedestrian_signals_msg);
  pub_traffic_light_signals_->publish(output);
}

}  // namespace autoware::traffic_light

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::traffic_light::TrafficLightCategoryMergerNode)
