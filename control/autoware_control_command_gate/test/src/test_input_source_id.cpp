// Copyright 2026 The Autoware Contributors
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

#include "control_command_gate.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::control_command_gate
{

std::shared_ptr<ControlCmdGate> create_node(const int64_t input)
{
  const auto control_command_gate_dir =
    ament_index_cpp::get_package_share_directory("autoware_control_command_gate");
  const auto vehicle_info_util_dir =
    ament_index_cpp::get_package_share_directory("autoware_vehicle_info_utils");

  rclcpp::NodeOptions options;
  options.arguments(
    {"--ros-args", "--params-file", control_command_gate_dir + "/config/default.param.yaml",
     "--ros-args", "--params-file", vehicle_info_util_dir + "/config/vehicle_info.param.yaml"});
  options.append_parameter_override("inputs", std::vector<int64_t>{input});
  options.append_parameter_override("inputs_names." + std::to_string(input), "test");
  return std::make_shared<ControlCmdGate>(options);
}

// Returns the message of std::invalid_argument thrown by the constructor, or empty if not thrown.
std::string get_error(const int64_t input)
{
  try {
    create_node(input);
  } catch (const std::invalid_argument & e) {
    return e.what();
  }
  return "";
}

TEST(InputSourceId, Reserved)
{
  for (const auto input : std::vector<int64_t>{-1, 0, 1, 9}) {
    const auto error = get_error(input);
    EXPECT_NE(error.find("is reserved"), std::string::npos) << "input: " << input;
  }
}

TEST(InputSourceId, OutOfRange)
{
  for (const auto input : std::vector<int64_t>{65536, 4294967296}) {
    const auto error = get_error(input);
    EXPECT_NE(error.find("is out of range"), std::string::npos) << "input: " << input;
  }
}

TEST(InputSourceId, Valid)
{
  for (const auto input : std::vector<int64_t>{10, 65535}) {
    EXPECT_NO_THROW(create_node(input)) << "input: " << input;
  }
}

}  // namespace autoware::control_command_gate
