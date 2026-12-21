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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__FILTER_DIAGNOSTICS_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__FILTER_DIAGNOSTICS_HPP_

#include "autoware/pointcloud_preprocessor/diagnostics/diagnostics_base.hpp"

#include <autoware_utils/ros/diagnostics_interface.hpp>
#include <rclcpp/time.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{

/// Publishes the diagnostics of one frame as a single status: the worst level, with the messages of
/// all entries that report one, or `ok_message` if none does.
inline void publish_diagnostics(
  autoware_utils::DiagnosticsInterface & interface,
  const std::vector<std::shared_ptr<const autoware::pointcloud_preprocessor::DiagnosticsBase>> &
    diagnostics,
  const std::string & ok_message, const rclcpp::Time & stamp)
{
  interface.clear();

  int worst_level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  std::string message;
  for (const auto & diagnostic : diagnostics) {
    diagnostic->add_to_interface(interface);
    if (const auto status = diagnostic->evaluate_status(); status.has_value()) {
      worst_level = std::max(worst_level, status->first);
      if (!message.empty()) {
        message += " / ";
      }
      message += status->second;
    }
  }

  interface.update_level_and_message(
    static_cast<int8_t>(worst_level), message.empty() ? ok_message : message);
  interface.publish(stamp);
}

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__FILTER_DIAGNOSTICS_HPP_
