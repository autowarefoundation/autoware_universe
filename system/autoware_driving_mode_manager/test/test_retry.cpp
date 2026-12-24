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

#include "util/util.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

constexpr auto StopMode = AutowareMode{1001};
constexpr auto AutonomousMode = AutowareMode{1002};
constexpr auto EmergencyStop = AutowareMode{2001};
constexpr auto MainTrajectory = TrajectorySource{101};
constexpr auto StopCommand = CommandSource{11};
constexpr auto MainCommand = CommandSource{12};
constexpr auto EmergencyStopCommand = CommandSource{21};

const auto reset_message = std::string("reset temporary unavailable modes");

// A plugin without an always-available fallback mode, like the old default plugin.
// It returns EmergencyStop even if that mode is not available.
class NoFallbackPlugin : public Plugin
{
public:
  AutowareMode decide() override { return StopMode; }

  AutowareMode decide(const RequestModes & modes, const AutowareModeSet & available) override
  {
    for (const auto & mode : {modes.operation_mode, EmergencyStop}) {
      if (available.count(mode)) return mode;
    }
    return EmergencyStop;
  }

  void setup(DrivingModeConfigInterface & config) const override
  {
    config.define_autoware_mode(StopMode, OperationMode::kStop);
    config.define_autoware_mode(AutonomousMode, OperationMode::kAutonomous);
    config.define_autoware_mode(EmergencyStop, MrmBehavior{2});
    config.define_trajectory_source(MainTrajectory);
    config.define_command_source(StopCommand);
    config.define_command_source(MainCommand);
    config.define_command_source(EmergencyStopCommand);
    config.set_ignore_flags(StopMode, {false, false, false, false});
    config.set_ignore_flags(AutonomousMode, {false, false, false, false});
    config.set_ignore_flags(EmergencyStop, {false, false, false, false});
    config.bind_gates(StopMode, {MainTrajectory, StopCommand});
    config.bind_gates(AutonomousMode, {MainTrajectory, MainCommand});
    config.bind_gates(EmergencyStop, {std::nullopt, EmergencyStopCommand});
  }
};

struct ModeFlags
{
  bool available;
  bool active;
};
using FlagsMap = std::unordered_map<AutowareMode, ModeFlags>;

// Advance the time and feed the flags. Active flags are fed first so that a mode decided by
// the available flag callbacks does not see the stale active flag.
void step(MockInterface * mock, ManagerMain * main, const FlagsMap & flags)
{
  mock->stamp = mock->stamp + rclcpp::Duration::from_seconds(0.5);
  for (const auto & [mode, flag] : flags) {
    main->on_active_flag(mode, flag.active);
    main->on_stable_flag(mode, flag.active);
  }
  for (const auto & [mode, flag] : flags) {
    main->on_available_flag(mode, flag.available);
    main->on_continuable_flag(mode, flag.available);
  }
  main->update();
  mock->update();
}

size_t count_reset_messages(const MockInterface * mock)
{
  return std::count_if(
    mock->warn_messages.begin(), mock->warn_messages.end(),
    [](const std::string & message) { return message.find(reset_message) != std::string::npos; });
}

}  // namespace

TEST(TestRetry, RetryWhenAllModesTimeout)
{
  auto [mock, main] = create_main_logic(std::make_shared<NoFallbackPlugin>());
  wait_transition(mock, main.get());
  ASSERT_EQ(mock->command_source, StopCommand);

  // The stop mode becomes unavailable, and the other modes fail to be activated.
  FlagsMap flags;
  flags[StopMode] = {false, false};
  flags[AutonomousMode] = {true, false};
  flags[EmergencyStop] = {true, false};
  ASSERT_TRUE(main->change_operation_mode(OperationMode::kAutonomous).success);

  for (int i = 0; i < 20 && count_reset_messages(mock) == 0; ++i) {
    step(mock, main.get(), flags);
  }
  ASSERT_EQ(count_reset_messages(mock), 1u);
  ASSERT_TRUE(mock->mode_request);
  EXPECT_EQ(mock->mode_request->mode, AutonomousMode);
  EXPECT_EQ(mock->command_source, StopCommand);

  // The retried mode is activated this time.
  flags[AutonomousMode] = {true, true};
  for (int i = 0; i < 10; ++i) {
    step(mock, main.get(), flags);
  }
  EXPECT_EQ(mock->mode_request->mode, AutonomousMode);
  EXPECT_EQ(mock->trajectory_source, MainTrajectory);
  EXPECT_EQ(mock->command_source, MainCommand);
  EXPECT_EQ(count_reset_messages(mock), 1u);
}

TEST(TestRetry, NoResetWithoutTemporaryUnavailableModes)
{
  auto [mock, main] = create_main_logic(std::make_shared<NoFallbackPlugin>());
  wait_transition(mock, main.get());
  ASSERT_EQ(mock->command_source, StopCommand);

  // All modes are unavailable, but none of them is marked as temporarily unavailable.
  FlagsMap flags;
  flags[StopMode] = {false, true};
  flags[AutonomousMode] = {false, true};
  flags[EmergencyStop] = {false, true};
  step(mock, main.get(), flags);
  EXPECT_EQ(count_reset_messages(mock), 0u);
}
