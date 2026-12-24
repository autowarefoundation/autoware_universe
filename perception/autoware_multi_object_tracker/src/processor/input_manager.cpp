// Copyright 2024 TIER IV, Inc.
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

#include "input_manager.hpp"

#include "autoware/multi_object_tracker/object_model/classes.hpp"
#include "autoware/multi_object_tracker/types.hpp"
#include "autoware/multi_object_tracker/uncertainty/uncertainty_processor.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

namespace autoware::multi_object_tracker
{
namespace
{
// rclcpp 29 (ROS 2 Kilted) and later throw on a negative time point. Sim time is 0 until the
// first /clock message, so clamp at zero.
rclcpp::Time seconds_before(const rclcpp::Time & time, const double seconds)
{
  const auto duration = rclcpp::Duration::from_seconds(seconds);
  if (time.nanoseconds() < duration.nanoseconds()) {
    return rclcpp::Time(0, 0, time.get_clock_type());
  }
  return time - duration;
}
}  // namespace

///////////////////////////
/////// InputStream ///////
///////////////////////////
InputStream::InputStream(
  const types::InputChannel & input_channel, std::shared_ptr<Odometry> odometry,
  rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
: channel_(input_channel), odometry_(odometry), logger_(logger), clock_(clock)
{
  // Initialize queue
  objects_que_.clear();

  // Initialize latency statistics
  latency_mean_ = 0.2;  // [s] (initial value)
  latency_var_ = 0.0;
  interval_mean_ = 0.0;  // [s] (initial value)
  interval_var_ = 0.0;

  latest_measurement_time_ = clock_->now();
  latest_message_time_ = clock_->now();
}

void InputStream::push(
  const types::DynamicObjectList & objects, const types::AssociationResult & association)
{
  push(objects, association, clock_->now());
}

void InputStream::push(
  const types::DynamicObjectList & objects, const types::AssociationResult & association,
  const rclcpp::Time & now)
{
  // Move the objects_with_uncertainty to the objects queue
  objects_que_.push_back(types::ObjectsWithAssociation{objects, association});
  while (objects_que_.size() > que_size_) {
    objects_que_.pop_front();
  }

  // update the timing statistics
  rclcpp::Time objects_time(objects.header.stamp);
  updateTimingStatus(now, objects_time);

  // trigger the function if it is set
  if (func_trigger_) {
    func_trigger_(channel_.index);
  }
}

bool InputStream::transformInPlace(types::DynamicObjectList & objects)
{
  auto transformed = odometry_->transformObjects(objects);
  if (!transformed) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000, "InputManager::processMessage %s: Failed to transform objects.",
      channel_.long_name.c_str());
    return false;
  }
  objects = std::move(*transformed);
  return true;
}

void InputStream::applyChannelConfig(types::DynamicObjectList & objects) const
{
  for (auto & object : objects.objects) {
    object.trust_extension = channel_.trust_extension;
  }
  if (!channel_.trust_existence_probability) {
    for (auto & object : objects.objects) {
      object.existence_probability = types::default_existence_probability;
    }
  }
}

std::optional<types::DynamicObjectList> InputStream::processMessage(
  AUTOWARE_MESSAGE_CONST_SHARED_PTR(autoware_perception_msgs::msg::DetectedObjects) msg)
{
  types::DynamicObjectList dynamic_objects = types::toDynamicObjectList(*msg, channel_.index);

  // Model the object uncertainty
  types::DynamicObjectList objects_with_uncertainty =
    uncertainty::modelUncertainty(dynamic_objects);

  // Transform the objects to the world frame
  if (!transformInPlace(objects_with_uncertainty)) {
    return std::nullopt;
  }
  dynamic_objects = std::move(objects_with_uncertainty);

  // object shape processing
  for (auto & object : dynamic_objects.objects) {
    // check object shape type, bounding box, cylinder, polygon
    const auto object_type = object.shape.type;
    if (object_type == autoware_perception_msgs::msg::Shape::CYLINDER) {
      // convert cylinder dimension to bounding box dimension
      object.shape.dimensions.y = object.shape.dimensions.x;
    }
  }

  // Normalize the object uncertainty
  uncertainty::normalizeUncertainty(dynamic_objects);

  // Apply channel configuration (trust_extension, existence probability)
  applyChannelConfig(dynamic_objects);

  return dynamic_objects;
}

std::optional<types::DynamicObjectList> InputStream::processMessage(
  AUTOWARE_MESSAGE_CONST_SHARED_PTR(autoware_perception_msgs::msg::TrackedObjects) msg)
{
  types::DynamicObjectList dynamic_objects = types::toDynamicObjectList(*msg, channel_.index);

  // Transform the objects to the world frame
  if (!transformInPlace(dynamic_objects)) {
    return std::nullopt;
  }

  // Apply channel configuration (trust_extension, existence probability)
  applyChannelConfig(dynamic_objects);

  return dynamic_objects;
}

void InputStream::updateTimingStatus(const rclcpp::Time & now, const rclcpp::Time & objects_time)
{
  // Define constants
  constexpr int SKIP_COUNT = 4;             // Skip the initial messages
  constexpr int INITIALIZATION_COUNT = 16;  // Initialization process count

  // Update latency statistics
  // skip initial messages for the latency statistics
  if (initial_count_ > SKIP_COUNT) {
    const double latency = (now - objects_time).seconds();
    if (initial_count_ < INITIALIZATION_COUNT) {
      // set higher gain for the initial messages
      constexpr double initial_gain = 0.5;
      latency_mean_ = (1.0 - initial_gain) * latency_mean_ + initial_gain * latency;
    } else {
      constexpr double gain = 0.05;
      latency_mean_ = (1.0 - gain) * latency_mean_ + gain * latency;
      const double latency_delta = latency - latency_mean_;
      latency_var_ = (1.0 - gain) * latency_var_ + gain * latency_delta * latency_delta;
    }
  }

  // Calculate interval, Update interval statistics
  if (initial_count_ > SKIP_COUNT) {
    const double interval = (now - latest_message_time_).seconds();
    if (interval < 0.0) {
      RCLCPP_WARN(
        logger_,
        "InputManager::updateTimingStatus %s: Negative interval detected, now: %f, "
        "latest_message_time_: %f",
        channel_.long_name.c_str(), now.seconds(), latest_message_time_.seconds());
    } else if (initial_count_ < INITIALIZATION_COUNT) {
      // Initialization
      constexpr double initial_gain = 0.5;
      interval_mean_ = (1.0 - initial_gain) * interval_mean_ + initial_gain * interval;
    } else {
      // The interval is considered regular if it is within 0.5 and 1.5 times the mean interval
      bool update_statistics = interval > 0.5 * interval_mean_ && interval < 1.5 * interval_mean_;
      if (update_statistics) {
        constexpr double gain = 0.05;
        interval_mean_ = (1.0 - gain) * interval_mean_ + gain * interval;
        const double interval_delta = interval - interval_mean_;
        interval_var_ = (1.0 - gain) * interval_var_ + gain * interval_delta * interval_delta;
      }
    }
  }

  // Update time
  latest_message_time_ = now;
  constexpr double delay_threshold = 3.0;  // [s]
  if (objects_time < seconds_before(latest_measurement_time_, delay_threshold)) {
    // If the given object time is older than the latest measurement time by more than the
    // threshold, the system time may have been reset. Reset the latest measurement time
    latest_measurement_time_ = objects_time;
    RCLCPP_WARN(
      logger_, "InputManager::updateTimingStatus %s: Resetting the latest measurement time to %f",
      channel_.long_name.c_str(), objects_time.seconds());
  } else {
    // Update only if the object time is newer than the latest measurement time
    latest_measurement_time_ =
      latest_measurement_time_ < objects_time ? objects_time : latest_measurement_time_;
  }

  // Update the initial count
  if (initial_count_ < INITIALIZATION_COUNT) {
    initial_count_++;
  }
}

void InputStream::getObjectsOlderThan(
  const rclcpp::Time & object_latest_time, const rclcpp::Time & object_earliest_time,
  types::ObjectsWithAssociationList & objects_with_associations)
{
  if (object_latest_time < object_earliest_time) {
    RCLCPP_WARN(
      logger_,
      "InputManager::getObjectsOlderThan %s: Invalid object time interval, object_latest_time: %f, "
      "object_earliest_time: %f",
      channel_.long_name.c_str(), object_latest_time.seconds(), object_earliest_time.seconds());
    return;
  }

  for (const auto & objects_pair : objects_que_) {
    const rclcpp::Time object_time = objects_pair.getTimestamp();
    // ignore objects older than the specified duration
    if (object_time < object_earliest_time) {
      continue;
    }

    // Add the object if the object is older than the specified latest time
    if (object_time <= object_latest_time) {
      objects_with_associations.push_back(objects_pair);
    }
  }

  // remove objects older than 'object_latest_time'
  while (!objects_que_.empty()) {
    const rclcpp::Time object_time = objects_que_.front().getTimestamp();
    if (object_time < object_latest_time) {
      objects_que_.pop_front();
    } else {
      break;
    }
  }
}

////////////////////////////
/////// InputManager ///////
////////////////////////////
InputManager::InputManager(
  std::shared_ptr<Odometry> odometry, rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock)
: odometry_(odometry), logger_(logger), clock_(clock)
{
  latest_exported_object_time_ = seconds_before(clock_->now(), 3.0);
}

void InputManager::init(const std::vector<types::InputChannel> & input_channels)
{
  // Check input sizes
  input_size_ = input_channels.size();
  if (input_size_ == 0) {
    RCLCPP_ERROR(logger_, "InputManager::init No input streams");
    return;
  }

  // Initialize input streams
  bool is_any_spawn_enabled = false;
  for (size_t i = 0; i < input_size_; i++) {
    InputStream input_stream(input_channels[i], odometry_, logger_, clock_);
    input_streams_.push_back(std::make_shared<InputStream>(input_stream));
    is_any_spawn_enabled |= input_streams_.at(i)->isSpawnEnabled();

    RCLCPP_INFO(
      logger_, "InputManager::init Initializing %s input stream index %lu",
      input_channels[i].long_name.c_str(), i);
  }

  // Check if any spawn enabled input streams
  if (!is_any_spawn_enabled) {
    RCLCPP_ERROR(logger_, "InputManager::init No spawn enabled input streams");
    return;
  }
  is_initialized_ = true;
}

void InputManager::push(
  const size_t channel_index, const types::DynamicObjectList & objects,
  const types::AssociationResult & association)
{
  push(channel_index, objects, association, clock_->now());
}

void InputManager::push(
  const size_t channel_index, const types::DynamicObjectList & objects,
  const types::AssociationResult & association, const rclcpp::Time & now)
{
  if (channel_index >= input_streams_.size()) {
    RCLCPP_WARN(
      logger_, "InputManager::push Invalid channel index: %lu, input_streams_ size: %lu",
      channel_index, input_streams_.size());
    return;
  }
  input_streams_.at(channel_index)->push(objects, association, now);
}

std::optional<types::DynamicObjectList> InputManager::processMessage(
  const size_t channel_index,
  AUTOWARE_MESSAGE_CONST_SHARED_PTR(autoware_perception_msgs::msg::DetectedObjects) msg)
{
  if (channel_index >= input_streams_.size()) {
    RCLCPP_WARN(
      logger_, "InputManager::processMessage Invalid channel index: %lu, input_streams_ size: %lu",
      channel_index, input_streams_.size());
    return std::nullopt;
  }
  return input_streams_.at(channel_index)->processMessage(msg);
}

std::optional<types::DynamicObjectList> InputManager::processMessage(
  const size_t channel_index,
  AUTOWARE_MESSAGE_CONST_SHARED_PTR(autoware_perception_msgs::msg::TrackedObjects) msg)
{
  if (channel_index >= input_streams_.size()) {
    RCLCPP_WARN(
      logger_, "InputManager::processMessage Invalid channel index: %lu, input_streams_ size: %lu",
      channel_index, input_streams_.size());
    return std::nullopt;
  }
  return input_streams_.at(channel_index)->processMessage(msg);
}

void InputManager::setTriggerFunction(std::function<void(size_t)> func_trigger)
{
  func_trigger_ = func_trigger;
  for (const auto & input_stream : input_streams_) {
    input_stream->setTriggerFunction(func_trigger);
  }
}

void InputManager::getObjectTimeInterval(
  const rclcpp::Time & now, rclcpp::Time & object_latest_time,
  rclcpp::Time & object_earliest_time) const
{
  // The newest measurement of the target stream, once its time statistics are initialized
  const auto & target_stream = input_streams_.at(target_stream_idx_);
  const std::optional<rclcpp::Time> target_latest_measurement =
    target_stream->isTimeInitialized()
      ? std::make_optional(target_stream->getLatestMeasurementTime())
      : std::nullopt;

  // 1. object_latest_time
  // The current time minus the target stream latency, kept at or above the target stream's
  // newest measurement
  const rclcpp::Time latency_based_latest_time =
    seconds_before(now, target_stream_latency_ - 0.1 * target_stream_latency_std_);
  object_latest_time = target_latest_measurement
                         ? std::max(latency_based_latest_time, *target_latest_measurement)
                         : latency_based_latest_time;

  // 2. object_earliest_time
  // The window start resumes from the export watermark; a watermark ahead of the window end
  // falls back to the default 1-second interval
  const rclcpp::Time earliest_time_default = seconds_before(object_latest_time, 1.0);
  const rclcpp::Time export_resume_time = latest_exported_object_time_ > object_latest_time
                                            ? earliest_time_default
                                            : latest_exported_object_time_;

  // The window start stays at or below the target stream's newest measurement: objects below the
  // window start are dropped by getObjectsOlderThan(), so the target's backlog is exported while
  // the latency estimate converges
  const rclcpp::Time target_covered_time =
    target_latest_measurement ? std::min(export_resume_time, *target_latest_measurement)
                              : export_resume_time;

  // Bounded to the 1-second interval
  object_earliest_time = std::max(target_covered_time, earliest_time_default);
}

bool InputManager::isStreamFresh(const InputStream & input_stream, const rclcpp::Time & now) const
{
  if (!input_stream.isTimeInitialized()) {
    return false;
  }

  double latency_mean, latency_var, interval_mean, interval_var;
  input_stream.getTimeStatistics(latency_mean, latency_var, interval_mean, interval_var);

  // The timeout is capped by the margin, so that a rate-dropped channel, which has a gradually
  // increasing interval, is not relaxed into the 'fresh' condition by its own statistics.
  // A channel slower than 'freshness_margin * 2.0' interval is always treated as not fresh.
  constexpr double freshness_margin = 0.2;  // [s]
  const double expected_interval = interval_mean > 1e-3 ? interval_mean : target_stream_interval_;
  const double freshness_timeout = std::min(expected_interval, freshness_margin) + freshness_margin;

  const double elapsed = (now - input_stream.getLatestMessageTime()).seconds();
  return 0.0 <= elapsed && elapsed <= freshness_timeout;
}

void InputManager::optimizeChannelTimings(const rclcpp::Time & now)
{
  // ANALYSIS: Get the streams statistics
  // select the fresh stream that has the maximum latency
  double latency_mean, latency_var, interval_mean, interval_var;
  bool is_candidate_found = false;
  uint candidate_stream_idx = target_stream_idx_;
  double candidate_latency_mean = -1.0;
  for (const auto & input_stream : input_streams_) {
    if (!isStreamFresh(*input_stream, now)) continue;
    input_stream->getTimeStatistics(latency_mean, latency_var, interval_mean, interval_var);
    if (!is_candidate_found || latency_mean > candidate_latency_mean) {
      is_candidate_found = true;
      candidate_stream_idx = input_stream->getIndex();
      candidate_latency_mean = latency_mean;
    }
  }

  if (!is_candidate_found) {
    // no fresh stream is available, keep the current target stream
    return;
  }

  // DECISION: Set the target stream index, which has the maximum latency
  // trigger will be called next time
  const auto & current_target_stream = input_streams_.at(target_stream_idx_);
  if (!isStreamFresh(*current_target_stream, now)) {
    // the current target stream is stale, fail over to the fresh candidate immediately
    target_stream_idx_ = candidate_stream_idx;
  } else if (candidate_stream_idx != target_stream_idx_) {
    // both streams are fresh: switch only if the candidate is clearly slower than the current
    // target, to avoid frequent flipping between streams of similar latency
    constexpr double latency_hysteresis = 0.03;  // [s]
    double target_latency_mean, target_latency_var, target_interval_mean, target_interval_var;
    current_target_stream->getTimeStatistics(
      target_latency_mean, target_latency_var, target_interval_mean, target_interval_var);
    if (candidate_latency_mean > target_latency_mean + latency_hysteresis) {
      target_stream_idx_ = candidate_stream_idx;
    }
  }

  // UPDATE: Refresh the timing statistics of the target stream
  input_streams_.at(target_stream_idx_)
    ->getTimeStatistics(latency_mean, latency_var, interval_mean, interval_var);

  // Shift the target latency gradually when it increases, because an increase moves the batch
  // window backward in time. A backward jump exports objects older than the tracker time, which
  // makes the trackers stale. The increase rate is much slower than the elapsed time, so the
  // batch window end (now - target_stream_latency_) keeps moving forward.
  constexpr double max_latency_increase_rate = 0.2;  // [s/s]
  const double elapsed = last_optimization_time_
                           ? std::clamp((now - *last_optimization_time_).seconds(), 0.0, 1.0)
                           : 0.0;
  target_stream_latency_ =
    latency_mean > target_stream_latency_
      ? std::min(latency_mean, target_stream_latency_ + max_latency_increase_rate * elapsed)
      : latency_mean;  // a decrease is applied immediately, it moves the window forward
  last_optimization_time_ = now;

  target_stream_latency_std_ = std::sqrt(latency_var);
  target_stream_interval_ = interval_mean;
  target_stream_interval_std_ = std::sqrt(interval_var);
}

bool InputManager::getObjects(
  const rclcpp::Time & now, types::ObjectsWithAssociationList & objects_with_associations)
{
  if (!is_initialized_) {
    RCLCPP_INFO(logger_, "InputManager::getObjects Input manager is not initialized");
    return false;
  }

  // Clear the objects
  objects_with_associations.clear();

  // Get the time interval for the objects
  rclcpp::Time object_latest_time;
  rclcpp::Time object_earliest_time;
  getObjectTimeInterval(now, object_latest_time, object_earliest_time);

  // Get objects from all input streams
  // adds up to the objects vector for efficient processing
  for (const auto & input_stream : input_streams_) {
    input_stream->getObjectsOlderThan(
      object_latest_time, object_earliest_time, objects_with_associations);
  }

  // Sort objects by timestamp
  std::sort(
    objects_with_associations.begin(), objects_with_associations.end(),
    [](const auto & a, const auto & b) {
      return (a.getTimestamp() - b.getTimestamp()).seconds() < 0;
    });

  // Update the latest exported object time
  bool is_any_object = !objects_with_associations.empty();
  if (is_any_object) {
    latest_exported_object_time_ = objects_with_associations.back().getTimestamp();
  } else {
    // check time jump back
    if (now < latest_exported_object_time_) {
      RCLCPP_WARN(
        logger_,
        "InputManager::getObjects Detected jump back in time, now: %f, "
        "latest_exported_object_time_: %f",
        now.seconds(), latest_exported_object_time_.seconds());
      // reset the latest exported object time to 3 seconds ago,
      const rclcpp::Time latest_exported_object_time_default = seconds_before(now, 3.0);
      latest_exported_object_time_ = latest_exported_object_time_default;
    } else {
      // No objects in the object list, no update for the latest exported object time
      RCLCPP_DEBUG(
        logger_,
        "InputManager::getObjects No objects in the object list, object time band from %f to %f",
        (now - object_earliest_time).seconds(), (now - object_latest_time).seconds());
    }
  }

  return is_any_object;
}

}  // namespace autoware::multi_object_tracker
