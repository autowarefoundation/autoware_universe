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

#ifndef CORE__CONFIG_HPP_
#define CORE__CONFIG_HPP_

#include <autoware_driving_mode_manager/config.hpp>

#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace autoware::driving_mode_manager
{

class DrivingModeConfig : public DrivingModeConfigInterface
{
public:
  void define_autoware_mode(
    const AutowareMode & autoware_mode, const OperationMode & operation_mode,
    uint16_t priority) override;
  void define_autoware_mode(
    const AutowareMode & autoware_mode, const MrmBehavior & mrm_behavior,
    uint16_t priority) override;
  void define_trajectory_source(const TrajectorySource & source) override;
  void define_command_source(const CommandSource & source) override;
  void set_ignore_flags(const AutowareMode & autoware_mode, const Flags & flags) override;
  void ignore_mrm_state(const AutowareMode & autoware_mode) override;
  void bind_name(const AutowareMode & autoware_mode, const std::string & name) override;
  void bind_gates(const AutowareMode & autoware_mode, const Gates & gates) override;

  void finalize();

  std::vector<AutowareMode> autoware_modes() const;
  std::string name(const AutowareMode & autoware_mode) const;
  bool exists(const AutowareMode & autoware_mode) const;
  Gates gates(const AutowareMode & autoware_mode) const;
  Flags ignore_flags(const AutowareMode & autoware_mode) const;
  bool is_mrm_state_ignored(const AutowareMode & autoware_mode) const;
  std::optional<AutowareMode> to_autoware_mode(const OperationMode & operation_mode) const;
  std::optional<AutowareMode> to_autoware_mode(const MrmBehavior & mrm_behavior) const;
  std::optional<OperationMode> to_operation_mode(const AutowareMode & autoware_mode) const;
  std::optional<MrmBehavior> to_mrm_behavior(const AutowareMode & autoware_mode) const;
  uint16_t priority(const AutowareMode & autoware_mode) const;

private:
  struct AutowareModeConfig
  {
    uint16_t priority;
    std::string name;
    std::optional<OperationMode> operation_mode;
    std::optional<MrmBehavior> mrm_behavior;
    Gates gates;
    Flags ignore_flags = {false, false, false, false};
    bool ignore_mrm_state = false;
  };
  std::unordered_map<AutowareMode, AutowareModeConfig> autoware_modes_;
  std::unordered_set<TrajectorySource> trajectory_sources_;
  std::unordered_set<CommandSource> command_sources_;
  std::unordered_map<OperationMode, AutowareMode> operation_to_autoware_;
  std::unordered_map<MrmBehavior, AutowareMode> mrm_to_autoware_;
  std::vector<AutowareMode> autoware_modes_list_;
};

}  // namespace autoware::driving_mode_manager

#endif  // CORE__CONFIG_HPP_
