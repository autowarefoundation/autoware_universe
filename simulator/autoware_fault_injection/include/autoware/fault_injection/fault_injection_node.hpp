// Copyright 2025 Tier IV, Inc.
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

#ifndef AUTOWARE__FAULT_INJECTION__FAULT_INJECTION_NODE_HPP_
#define AUTOWARE__FAULT_INJECTION__FAULT_INJECTION_NODE_HPP_

#include "autoware/fault_injection/diagnostic_storage.hpp"

#include <autoware/agnocast_wrapper/node.hpp>
#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <tier4_simulation_msgs/msg/simulation_events.hpp>

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::simulator::fault_injection
{
using diagnostic_msgs::msg::DiagnosticArray;
using tier4_simulation_msgs::msg::SimulationEvents;

class FaultInjectionNode : public autoware::agnocast_wrapper::Node
{
public:
  explicit FaultInjectionNode(rclcpp::NodeOptions node_options);

private:
  // Subscribers
  void on_simulation_events(const SimulationEvents & msg);
  void on_diagnostics(const DiagnosticArray & msg);
  AUTOWARE_SUBSCRIPTION_PTR(SimulationEvents) sub_simulation_events_;
  AUTOWARE_SUBSCRIPTION_PTR(DiagnosticArray) sub_diagnostics_;

  void publish_modified_diagnostics(const DiagnosticArray & msg);
  void apply_fault_injection(DiagnosticArray & msg);

  AUTOWARE_PUBLISHER_PTR(DiagnosticArray) pub_diagnostics_;

  std::vector<DiagConfig> read_event_diag_list();

  std::unordered_map<std::string, std::string> event_to_diag_map_;
  std::unordered_map<std::string, int8_t> diag_override_levels_;
  DiagnosticArray last_diagnostics_;
  bool has_last_diagnostics_{false};
  std::mutex diagnostics_state_mutex_;
};

}  // namespace autoware::simulator::fault_injection

#endif  // AUTOWARE__FAULT_INJECTION__FAULT_INJECTION_NODE_HPP_
