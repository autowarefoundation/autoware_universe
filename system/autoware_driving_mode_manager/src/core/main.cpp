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

#include "main.hpp"

#include "debug.hpp"

#include <rclcpp/logging.hpp>

#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::driving_mode_manager
{

ManagerMain::ManagerMain(ManagerInit & init)
{
  interface_ = std::move(init.interface_);
  interface_->init(this);

  plugin_ = std::move(init.plugin_);
  config_ = std::move(init.config_);
  status_ = std::move(init.status_);
  mrm_states_ = std::move(init.mrm_states_);

  gates_.status = init.gates();
  gates_.expect = init.gates();

  is_initial_request_ = true;
  request_.operation_mode = config_->to_autoware_mode(OperationMode::kStop).value_or(unknown_mode);
  request_.platform_mode = init.platform_mode_.value();
  request_.mrm_strategy = MrmStrategy::kNone;
  request_.mrm_behavior = unknown_mode;
  request_.autoware_mode = unknown_mode;

  interface_->log_debug("Driving mode manager is ready");
}

void ManagerMain::update()
{
  // Set true for ignored flags and operating for ignored MRM states.
  const auto stamp = interface_->now();
  for (const auto & mode : config_->autoware_modes()) {
    const auto & ignore = config_->ignore_flags(mode);
    const auto & data = status_->data(mode);
    if (ignore.available) data->available.update(stamp, true);
    if (ignore.active) data->active.update(stamp, true);
    if (ignore.stable) data->stable.update(stamp, true);
    if (ignore.continuable) data->continuable.update(stamp, true);
    if (config_->is_mrm_state_ignored(mode)) mrm_states_[mode] = MrmState::State::kOperating;
  }

  // Detect status timeout.
  status_->update(interface_->now(), 1.0);

  // Handle mode transition.
  update_autoware_mode();
  execute_tasks();

  // Publish status and request topics.
  publish_operation_mode();
  publish_mrm_state();
  publish_driving_mode_request();
  publish_diagnostics();

  // Publish debug topics.
  if (interface_->get_enable_debug_topics()) {
    publish_debug_flags();
    publish_debug_request();
  }
}

void ManagerMain::publish_operation_mode() const
{
  const auto is_available = [this](const OperationMode & operation_mode) {
    if (is_initial_request_) {
      return false;
    }
    const auto mode = config_->to_autoware_mode(operation_mode);
    return mode ? status_->is_available(mode.value()) : false;
  };

  const auto operation_mode = config_->to_operation_mode(request_.operation_mode);

  OperationModeState state;
  state.mode = operation_mode ? operation_mode.value() : OperationMode::kUnknown;
  state.is_autoware_control_enabled = (request_.platform_mode != PlatformMode::kManual);
  state.is_in_transition = !tasks_.empty();
  state.is_stop_mode_available = is_available(OperationMode::kStop);
  state.is_autonomous_mode_available = is_available(OperationMode::kAutonomous);
  state.is_local_mode_available = is_available(OperationMode::kLocal);
  state.is_remote_mode_available = is_available(OperationMode::kRemote);
  interface_->publish_operation_mode(state);
}

void ManagerMain::publish_mrm_state() const
{
  const auto behavior = config_->to_mrm_behavior(request_.autoware_mode);
  if (behavior) {
    const auto iter = mrm_states_.find(request_.autoware_mode);
    const auto state = iter != mrm_states_.end() ? iter->second : MrmState::State::kUnknown;
    interface_->publish_mrm_state(MrmState{state, behavior.value()});
  } else {
    interface_->publish_mrm_state(MrmState{MrmState::State::kNormal, MrmState::NoneBehavior});
  }
}

void ManagerMain::publish_driving_mode_request() const
{
  const auto & mode = request_.autoware_mode;
  interface_->publish_driving_mode_request({mode, config_->priority(mode)});
}

void ManagerMain::publish_diagnostics() const
{
  if (is_initial_request_) {
    interface_->publish_diagnostics(false, "initial request is in progress");
  } else {
    interface_->publish_diagnostics(true, "OK");
  }
}

void ManagerMain::publish_debug_flags() const
{
  DebugFlags flags;
  for (const auto & mode : config_->autoware_modes()) {
    DebugFlags::Item item;
    item.available = status_->is_available(mode);
    item.active = status_->is_active(mode);
    item.stable = status_->is_stable(mode);
    item.continuable = status_->is_continuable(mode);
    flags.items[mode] = item;
  }
  interface_->publish_debug_flags(flags);
}

void ManagerMain::publish_debug_request() const
{
  DebugStatus status;
  status.request = request_;
  status.initializing = is_initial_request_;
  status.transitioning = !tasks_.empty();
  status.unavailable_modes = temporary_unavailable_modes_;
  interface_->publish_debug_request(status);
}

void ManagerMain::on_trajectory_source(const TrajectorySource & source)
{
  if (gates_.expect.trajectory_source != source) {
    interface_->log_warn("trajectory source override: " + std::to_string(source.id));
    request_.autoware_mode = unknown_mode;
    temporary_unavailable_modes_.clear();
  }
  gates_.status.trajectory_source = source;
  gates_.expect.trajectory_source = source;
  execute_tasks();
}

void ManagerMain::on_command_source(const CommandSource & source)
{
  if (gates_.expect.command_source != source) {
    interface_->log_warn("command source override: " + std::to_string(source.id));
    request_.autoware_mode = unknown_mode;
    temporary_unavailable_modes_.clear();
  }
  gates_.status.command_source = source;
  gates_.expect.command_source = source;
  execute_tasks();
}

void ManagerMain::on_command_filter(const CommandFilter & filter)
{
  if (gates_.expect.command_filter != filter) {
    interface_->log_warn("command filter override: " + std::to_string(filter.flag));
    request_.autoware_mode = unknown_mode;
    temporary_unavailable_modes_.clear();
  }
  gates_.status.command_filter = filter;
  gates_.expect.command_filter = filter;
  execute_tasks();
}

void ManagerMain::on_vehicle_control_mode(const PlatformMode & mode)
{
  if (gates_.expect.platform_mode != mode) {
    interface_->log_warn("platform mode override: " + to_string(mode));
    request_.platform_mode = mode;
    tasks_.clear_platform_tasks();
    tasks_.clear_finalize_tasks();
    tasks_.add_finalize_tasks(std::make_unique<CommandFilterTask>(CommandFilter{false}));
  }
  gates_.status.platform_mode = mode;
  gates_.expect.platform_mode = mode;
  execute_tasks();
}

void ManagerMain::on_available_flag(const AutowareMode & mode, bool flag)
{
  if (const auto & data = status_->data(mode)) {
    data->available.update(interface_->now(), flag);
  }
  // This flag affects the decide function of the plugin.
  update_autoware_mode();
  execute_tasks();
}

void ManagerMain::on_active_flag(const AutowareMode & mode, bool flag)
{
  if (const auto & data = status_->data(mode)) {
    data->active.update(interface_->now(), flag);
  }
  // This flag only affects transition tasks.
  execute_tasks();
}

void ManagerMain::on_stable_flag(const AutowareMode & mode, bool flag)
{
  if (const auto & data = status_->data(mode)) {
    data->stable.update(interface_->now(), flag);
  }
  // This flag only affects transition tasks.
  execute_tasks();
}

void ManagerMain::on_continuable_flag(const AutowareMode & mode, bool flag)
{
  if (const auto & data = status_->data(mode)) {
    data->continuable.update(interface_->now(), flag);
  }
  // This flag affects the decide function of the plugin.
  update_autoware_mode();
  execute_tasks();
}

void ManagerMain::on_mrm_state(const AutowareMode & mode, const MrmState::State & state)
{
  mrm_states_[mode] = state;
}

ServiceResponse ManagerMain::change_mrm_request(const MrmRequest & request)
{
  if (is_initial_request_) {
    return ServiceResponse{false, "initial request is in progress"};
  }

  if (request.strategy == MrmStrategy::kNone || request.strategy == MrmStrategy::kDelegate) {
    request_.mrm_strategy = request.strategy;
    request_.mrm_behavior = unknown_mode;
    return ServiceResponse{true, ""};
  }
  if (request.strategy == MrmStrategy::kBehavior) {
    const auto behavior = config_->to_autoware_mode(request.behavior);
    if (!behavior) {
      return ServiceResponse{false, "unknown behavior"};
    }
    request_.mrm_strategy = request.strategy;
    request_.mrm_behavior = behavior.value();
    return ServiceResponse{true, ""};
  }
  return ServiceResponse{false, "unknown strategy"};
}

ServiceResponse ManagerMain::change_operation_mode(const OperationMode & operation_mode)
{
  if (is_initial_request_) {
    return ServiceResponse{false, "initial request is in progress"};
  }
  if (!tasks_.interruptible()) {
    return ServiceResponse{false, "mode transition is in progress"};
  }

  const auto mode = config_->to_autoware_mode(operation_mode);
  if (!mode) {
    return ServiceResponse{false, "operation mode is not supported"};
  }
  if (!status_->is_available(mode.value())) {
    return ServiceResponse{false, "operation mode is not available"};
  }

  request_.operation_mode = mode.value();
  temporary_unavailable_modes_.clear();
  return ServiceResponse{true, ""};
}

ServiceResponse ManagerMain::change_autoware_control(const AutowareControl & autoware_control)
{
  const auto to_platform_mode = [](const AutowareControl & autoware_control) {
    // clang-format off
    switch (autoware_control) {
      case AutowareControl::kEnable:  return PlatformMode::kAutoware;
      case AutowareControl::kDisable: return PlatformMode::kManual;
      default:                        return PlatformMode::kUnknown;
    }
    // clang-format on
  };
  const auto platform_mode = to_platform_mode(autoware_control);

  // If disable, request the manual mode immediately.
  if (platform_mode == PlatformMode::kManual) {
    request_.platform_mode = platform_mode;
    gates_.expect.platform_mode = platform_mode;
    interface_->change_platform_mode(platform_mode);
    return ServiceResponse{true, ""};
  }

  if (is_initial_request_) {
    return ServiceResponse{false, "initial request is in progress"};
  }
  if (!tasks_.interruptible()) {
    return ServiceResponse{false, "mode transition is in progress"};
  }

  // The check target is the normal behavior, operation mode. MRM is not included.
  const auto mode = request_.operation_mode;
  if (!status_->is_available(mode)) {
    return ServiceResponse{false, "current mode is not available"};
  }
  if (!status_->is_active(mode)) {
    return ServiceResponse{false, "current mode is not activated"};
  }

  tasks_.clear_platform_tasks();
  tasks_.add_platform_tasks(std::make_unique<CommandFilterTask>(CommandFilter{true}));
  tasks_.add_platform_tasks(std::make_unique<PlatformModeTask>(PlatformMode::kAutoware));

  tasks_.clear_finalize_tasks();
  tasks_.add_finalize_tasks(std::make_unique<WaitModeStableTask>(mode));
  tasks_.add_finalize_tasks(std::make_unique<CommandFilterTask>(CommandFilter{false}));

  request_.platform_mode = platform_mode;
  temporary_unavailable_modes_.clear();
  return ServiceResponse{true, ""};
}

void ManagerMain::update_autoware_mode()
{
  const auto diff_sets = [](const AutowareModeSet & a, const AutowareModeSet & b) {
    AutowareModeSet result;
    for (const auto & mode : a) result.insert(mode);
    for (const auto & mode : b) result.erase(mode);
    return result;
  };

  const auto available_modes = [this]() {
    AutowareModeSet available;
    for (const auto & mode : config_->autoware_modes()) {
      if (mode.id != request_.autoware_mode.id) {
        if (status_->is_available(mode)) available.insert(mode);
      } else {
        if (status_->is_continuable(mode)) available.insert(mode);
      }
    }
    return available;
  };

  AutowareModeSet available = diff_sets(available_modes(), temporary_unavailable_modes_);
  // Safety net for plugins that have no always-available fallback mode. If every mode has been
  // marked as temporarily unavailable due to transition timeouts, clear the marks to retry them.
  if (available.empty() && !temporary_unavailable_modes_.empty()) {
    temporary_unavailable_modes_.clear();
    available = available_modes();
    interface_->log_warn("reset temporary unavailable modes because no modes are available");
  }

  const auto mode = is_initial_request_ ? plugin_->decide() : plugin_->decide(request_, available);
  const auto prev = request_.autoware_mode;
  if (prev.id == mode.id) {
    return;
  }
  const auto prev_text = std::to_string(prev.id);
  const auto mode_text = std::to_string(mode.id);
  if (!config_->exists(mode)) {
    interface_->log_error("decision logic returns unknown mode: " + mode_text);
    return;
  }
  request_.autoware_mode = mode;
  interface_->log_info("Change Autoware mode: " + prev_text + " -> " + mode_text);

  const auto gates = config_->gates(mode);
  tasks_.clear_autoware_tasks();
  tasks_.add_autoware_tasks(std::make_unique<WaitModeActiveTask>(mode));
  tasks_.add_autoware_tasks(std::make_unique<CommandFilterTask>(CommandFilter{true}));
  if (gates.trajectory) {
    tasks_.add_autoware_tasks(std::make_unique<TrajectorySourceTask>(gates.trajectory.value()));
  }
  if (gates.command) {
    tasks_.add_autoware_tasks(std::make_unique<CommandSourceTask>(gates.command.value()));
  }

  tasks_.clear_finalize_tasks();
  if (request_.platform_mode != PlatformMode::kManual) {
    tasks_.add_finalize_tasks(std::make_unique<WaitModeStableTask>(mode));
  }
  tasks_.add_finalize_tasks(std::make_unique<CommandFilterTask>(CommandFilter{false}));
}

void ManagerMain::execute_tasks()
{
  while (!tasks_.empty()) {
    const auto result = tasks_.get()->execute(*interface_, gates_, *status_);
    switch (result) {
      case TaskResult::kFinished:
        interface_->log_debug(tasks_.get()->describe() + ": finished");
        tasks_.pop();
        break;
      case TaskResult::kRunning:
        interface_->log_debug(tasks_.get()->describe() + ": running");
        return;
      case TaskResult::kTimeout:
        interface_->log_debug(tasks_.get()->describe() + ": timeout");
        if (is_initial_request_) {
          request_.autoware_mode = unknown_mode;
        } else {
          temporary_unavailable_modes_.insert(request_.autoware_mode);
        }
        return;
      default:
        throw std::logic_error("invalid task result");
    }
  }
  interface_->log_debug("transition completed");
  if (request_.autoware_mode != unknown_mode) {
    is_initial_request_ = false;
  }
}

}  // namespace autoware::driving_mode_manager
