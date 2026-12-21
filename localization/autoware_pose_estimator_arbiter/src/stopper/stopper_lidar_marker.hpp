// Copyright 2023 Autoware Foundation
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

#ifndef STOPPER__STOPPER_LIDAR_MARKER_HPP_
#define STOPPER__STOPPER_LIDAR_MARKER_HPP_

#include "stopper/base_stopper.hpp"

#include <std_srvs/srv/set_bool.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::pose_estimator_arbiter::stopper
{
class StopperLidarMarker : public BaseStopper
{
  using SetBool = std_srvs::srv::SetBool;

public:
  explicit StopperLidarMarker(
    rclcpp::Node * node, const std::shared_ptr<const SharedData> shared_data,
    const std::vector<std::string> & instance_names)
  : BaseStopper(node, shared_data)
  {
    for (const auto & instance_name : instance_names) {
      auto client = node->create_client<SetBool>(instance_name + "/trigger_node_srv");
      trigger_clients_.push_back(TriggerClient{client, std::nullopt});
    }
  }

  // Called every timer cycle. Send the request only when the state changes, because
  // lidar_marker_localizer clears its pose buffer every time it is enabled.
  // Do not wait for the service, so as not to block the relay of the other pose estimators.
  // An instance whose service is not ready yet gets the request in a later cycle.
  void set_enable(bool enabled) override
  {
    std::string unavailable_services;
    for (auto & trigger_client : trigger_clients_) {
      if (trigger_client.sent_state == enabled) {
        continue;
      }
      if (!trigger_client.client->service_is_ready()) {
        unavailable_services += std::string(" ") + trigger_client.client->get_service_name();
        continue;
      }
      auto request = std::make_shared<SetBool::Request>();
      request->data = enabled;
      trigger_client.client->async_send_request(request);
      trigger_client.sent_state = enabled;
    }
    if (!unavailable_services.empty()) {
      RCLCPP_WARN_STREAM_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "Service not available:" << unavailable_services);
    }
  }

private:
  struct TriggerClient
  {
    rclcpp::Client<SetBool>::SharedPtr client;
    // state sent to the instance, or nullopt if nothing has been sent yet
    std::optional<bool> sent_state;
  };
  std::vector<TriggerClient> trigger_clients_;
};
}  // namespace autoware::pose_estimator_arbiter::stopper

#endif  // STOPPER__STOPPER_LIDAR_MARKER_HPP_
