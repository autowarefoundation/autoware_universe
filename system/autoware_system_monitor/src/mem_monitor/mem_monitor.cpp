// Copyright 2020 Autoware Foundation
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

/**
 * @file memory_monitor.cpp
 * @brief Memory monitor class
 */

#include "system_monitor/mem_monitor/mem_monitor.hpp"

#include "system_monitor/boost_process.hpp"
#include "system_monitor/system_monitor_utility.hpp"

#include <fmt/format.h>

#include <string>
#include <utility>
#include <vector>

namespace bp = boost::process;

MemMonitor::MemMonitor(const rclcpp::NodeOptions & options)
: Node("mem_monitor", options),
  updater_(this),
  error_available_size_(
    declare_parameter<int>(
      "available_size", 1024,
      rcl_interfaces::msg::ParameterDescriptor().set__read_only(true).set__description(
        "Memory available size to generate error [MiB]. Cannot be changed after "
        "initialization.")) *
    1024 * 1024),
  warning_available_size_(0),
  swap_error_threshold_(
    declare_parameter<int>(
      "swap_error_threshold", 1024,
      rcl_interfaces::msg::ParameterDescriptor().set__read_only(true).set__description(
        "Swap usage size to generate error [MiB]. Cannot be changed after "
        "initialization.")) *
    1024 * 1024)
{
  // Define warning_available_size_
  int warning_margin =
    declare_parameter<int>(
      "warning_margin", 0,
      rcl_interfaces::msg::ParameterDescriptor().set__read_only(true).set__description(
        "Warning margin with error threshold [MiB] to generate Warn [MiB]. Cannot be changed after "
        "initialization.")) *
    1024 * 1024;
  if (warning_margin < 0) {
    warning_margin = 0;
  }
  warning_available_size_ = error_available_size_ + warning_margin;

  gethostname(hostname_, sizeof(hostname_));
  updater_.setHardwareID(hostname_);
  updater_.add("Memory Usage", this, &MemMonitor::checkUsage);

  // Enable ECC error detection if edac-utils package is installed
  if (!bp::search_path("edac-util").empty()) {
    updater_.add("Memory ECC", this, &MemMonitor::checkEcc);
  }

  // Publisher
  rclcpp::QoS durable_qos{1};
  durable_qos.transient_local();
  pub_memory_status_ = this->create_publisher<tier4_external_api_msgs::msg::MemoryStatus>(
    "~/memory_status", durable_qos);
}

void MemMonitor::update()
{
  updater_.force_update();
}

void MemMonitor::checkUsage(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  // Remember start time to measure elapsed time
  const auto t_start = SystemMonitorUtility::startMeasurement();

  // Get total amount of free and used memory

  // boost::process create file descriptor without O_CLOEXEC required for multithreading.
  // So create file descriptor with O_CLOEXEC and pass it to boost::process.
  int out_fd[2];
  if (pipe2(out_fd, O_CLOEXEC) != 0) {
    stat.summary(DiagStatus::ERROR, "pipe2 error");
    stat.add("pipe2", strerror(errno));
    return;
  }
  bp::pipe out_pipe{out_fd[0], out_fd[1]};
  bp::ipstream is_out{std::move(out_pipe)};

  int err_fd[2];
  if (pipe2(err_fd, O_CLOEXEC) != 0) {
    stat.summary(DiagStatus::ERROR, "pipe2 error");
    stat.add("pipe2", strerror(errno));
    return;
  }
  bp::pipe err_pipe{err_fd[0], err_fd[1]};
  bp::ipstream is_err{std::move(err_pipe)};

  bp::child c("free -tb", bp::std_out > is_out, bp::std_err > is_err);
  c.wait();
  if (c.exit_code() != 0) {
    std::ostringstream os;
    is_err >> os.rdbuf();
    stat.summary(DiagStatus::ERROR, "free error");
    stat.add("free", os.str().c_str());
    return;
  }

  std::string line;
  int index = 0;
  std::vector<std::string> list;
  float usage = 0.0f;
  size_t mem_total = 0;
  size_t mem_available = 0;
  size_t swap_used = 0;

  /*
   Output example of `free -tb`

             list[0]     list[1]     list[2]     list[3]     list[4]     list[5]     list[6]
   index 0 |               total        used        free      shared  buff/cache   available
   index 1 | Mem:       32809744    12554780    13090376      292840     7164588    19622092
   index 2 | Swap:      33554428     1767680    31786748
   index 3 | Total:     66364172    14322460    44877124
  */
  while (std::getline(is_out, line) && !line.empty()) {
    // Skip header
    if (index <= 0) {
      ++index;
      continue;
    }

    boost::split(list, line, boost::is_space(), boost::token_compress_on);

    // Physical memory
    if (index == 1) {
      mem_total = std::atoll(list[1].c_str());
      mem_available = std::atoll(list[6].c_str());

      // available divided by total is available memory including calculation for buff/cache,
      // so the subtraction of this from 1 gives real usage.
      usage = 1.0f - static_cast<double>(mem_available) / mem_total;
      stat.addf(fmt::format("{} usage", list[0]), "%.2f%%", usage * 1e+2);
    } else if (index == 2) {
      // Swap memory
      swap_used = std::atoll(list[2].c_str());
    }

    // Add additional information for each memory type and total
    stat.add(fmt::format("{} total", list[0]), toHumanReadable(list[1]));
    stat.add(fmt::format("{} used", list[0]), toHumanReadable(list[2]));
    stat.add(fmt::format("{} free", list[0]), toHumanReadable(list[3]));

    // Add an additional information for physical memory
    if (index == 1) {
      stat.add(fmt::format("{} shared", list[0]), toHumanReadable(list[4]));
      stat.add(fmt::format("{} buff/cache", list[0]), toHumanReadable(list[5]));
      stat.add(fmt::format("{} available", list[0]), toHumanReadable(list[6]));
    } else {
      // Swap (index 2) and Total (index 3) do not have their specific entry.
      // So do nothing here.
    }
    ++index;
  }

  const uint8_t level = determineDiagnosticLevel(mem_available, swap_used);
  stat.summary(level, usage_dict_.at(level));

  publishMemoryStatus(usage);

  // Measure elapsed time since start time and report
  SystemMonitorUtility::stopMeasurement(t_start, stat);
}

void MemMonitor::checkEcc(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  int out_fd[2];
  if (pipe2(out_fd, O_CLOEXEC) != 0) {
    stat.summary(DiagStatus::ERROR, "pipe2 error");
    stat.add("pipe2", strerror(errno));
    return;
  }
  bp::pipe out_pipe{out_fd[0], out_fd[1]};
  bp::ipstream is_out{std::move(out_pipe)};

  int err_fd[2];
  if (pipe2(err_fd, O_CLOEXEC) != 0) {
    stat.summary(DiagStatus::ERROR, "pipe2 error");
    stat.add("pipe2", strerror(errno));
    return;
  }
  bp::pipe err_pipe{err_fd[0], err_fd[1]};
  bp::ipstream is_err{std::move(err_pipe)};

  bp::child c("edac-util --quiet", bp::std_out > is_out, bp::std_err > is_err);
  c.wait();
  if (c.exit_code() != 0) {
    std::ostringstream os;
    is_err >> os.rdbuf();
    stat.summary(DiagStatus::ERROR, "edac-util error");
    stat.add("edac-util", os.str().c_str());
    return;
  }

  std::string line;

  /*
   Output example of `edac-util --quiet`
   edac-util generates output if error occurred, otherwise no output
   mc0: 3 Uncorrected Errors with no DIMM info
   mc0: 3 Corrected Errors with no DIMM info
   */
  while (std::getline(is_out, line)) {
    if (line.find("Uncorrected") != std::string::npos) {
      stat.summary(DiagStatus::ERROR, line);
      return;
    } else if (line.find("Corrected") != std::string::npos) {
      stat.summary(DiagStatus::WARN, line);
      return;
    }
  }

  stat.summary(DiagStatus::OK, "OK");
}

std::string MemMonitor::toHumanReadable(const std::string & str)
{
  const char * units[] = {"B", "K", "M", "G", "T"};
  int count = 0;
  double size = std::atol(str.c_str());

  while (size > 1024) {
    size /= 1024;
    ++count;
  }
  const char * format = (count >= 3 || (size > 0 && size < 10)) ? "{:.1f}{}" : "{:.0f}{}";
  return fmt::format(fmt::runtime(format), size, units[count]);
}

uint8_t MemMonitor::determineDiagnosticLevel(size_t mem_available, size_t swap_used)
{
  uint8_t level = DiagStatus::OK;
  if (mem_available < error_available_size_) {
    level = DiagStatus::ERROR;
  } else if (mem_available < warning_available_size_) {
    level = DiagStatus::WARN;
  }

  // Swap usage checking
  if (swap_used > 0) {
    if (level == DiagStatus::OK) {
      level = DiagStatus::WARN;
    }

    if (swap_used > swap_error_threshold_) {
      level = DiagStatus::ERROR;
    }
  }

  return level;
}

void MemMonitor::publishMemoryStatus(float usage)
{
  tier4_external_api_msgs::msg::MemoryStatus memory_status;
  memory_status.stamp = this->now();
  memory_status.hostname = hostname_;
  memory_status.usage = usage * 100;  // [%]
  pub_memory_status_->publish(memory_status);
}

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(MemMonitor)
