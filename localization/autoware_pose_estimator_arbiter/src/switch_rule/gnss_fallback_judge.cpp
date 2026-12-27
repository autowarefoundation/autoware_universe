// Copyright 2026 Autoware Foundation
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

#include "switch_rule/gnss_fallback_judge.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace autoware::pose_estimator_arbiter::switch_rule
{
namespace
{
constexpr double rad_to_deg = 180.0 / M_PI;

// The distance is accumulated in steps of this length, so that the noise of the pose at standstill
// is not counted
constexpr double distance_step_m = 0.5;

// Localization results are kept for this duration, which has to cover the delay of GNSS [s]
constexpr double history_sec = 1.0;

// Largest time difference between the GNSS pose and the localization result it is compared with [s]
constexpr double max_time_difference_sec = 0.1;

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double distance_2d(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

// A receiver that does not provide a covariance usually leaves it at zero
bool is_valid_variance(const double variance)
{
  return std::isfinite(variance) && variance > 0.0;
}
}  // namespace

void GnssFallbackJudge::on_ndt_pose(const double now)
{
  if (!is_ndt_available(now)) {
    ndt_available_since_ = now;
  }
  last_ndt_time_ = now;
}

void GnssFallbackJudge::on_gnss_pose(
  const double now, const double stamp, const geometry_msgs::msg::PoseWithCovariance & pose)
{
  last_gnss_time_ = now;
  gnss_stamp_ = stamp;
  gnss_pose_ = pose;
}

void GnssFallbackJudge::on_localization_pose(
  const double stamp, const geometry_msgs::msg::Pose & pose)
{
  // The time went back, e.g. the simulation was restarted
  if (!localization_poses_.empty() && stamp < localization_poses_.back().stamp) {
    localization_poses_.clear();
  }
  localization_poses_.push_back({stamp, pose});
  while (stamp - localization_poses_.front().stamp > history_sec) {
    localization_poses_.pop_front();
  }

  if (state_ != State::GNSS) {
    distance_anchor_.reset();
    return;
  }
  if (!distance_anchor_) {
    distance_anchor_ = pose.position;
    return;
  }
  const double step = distance_2d(pose.position, *distance_anchor_);
  if (step >= distance_step_m) {
    fallback_distance_ += step;
    distance_anchor_ = pose.position;
  }
}

void GnssFallbackJudge::reset()
{
  state_ = State::UNAVAILABLE;
  reason_ = "no pose has been received";
  last_ndt_time_.reset();
  localization_poses_.clear();
  gnss_is_confirmed_ = false;
  fallback_distance_ = 0.0;
  distance_anchor_.reset();
}

GnssFallbackJudge::State GnssFallbackJudge::update(const double now)
{
  const bool ndt_is_available = is_ndt_available(now);
  const bool ndt_has_recovered = has_ndt_recovered(now);

  // If NDT comes back only for a moment the distance is kept, or it would never reach its limit
  if (ndt_has_recovered) {
    fallback_distance_ = 0.0;
  }

  if (
    !gnss_is_confirmed_ && ndt_has_recovered && find_gnss_problem(now).empty() &&
    find_disagreement().empty()) {
    gnss_is_confirmed_ = true;
  }

  const auto use_ndt = [this]() {
    reason_ = "NDT is available";
    return state_ = State::NDT;
  };

  // While GNSS is in use, NDT has to be stable for a while to be trusted again
  if (ndt_is_available && (state_ != State::GNSS || ndt_has_recovered)) {
    return use_ndt();
  }

  std::string problem = find_gnss_problem(now);
  if (problem.empty() && !gnss_is_confirmed_) {
    problem = "GNSS has not been confirmed by NDT since the initialization";
  }
  if (problem.empty() && fallback_distance_ >= param_.max_fallback_distance_m) {
    problem = "the distance traveled without NDT is too long";
  }
  // While GNSS is in use, the localization result follows it: the comparison would tell nothing
  if (problem.empty() && state_ != State::GNSS) {
    problem = find_disagreement();
  }

  if (!problem.empty()) {
    if (ndt_is_available) {
      return use_ndt();
    }
    reason_ = "NDT is lost and GNSS cannot be used: " + problem;
    return state_ = State::UNAVAILABLE;
  }

  reason_ = "NDT is lost, GNSS is used";
  return state_ = State::GNSS;
}

bool GnssFallbackJudge::is_ndt_available(const double now) const
{
  return last_ndt_time_ && now - *last_ndt_time_ <= param_.ndt_timeout_sec;
}

bool GnssFallbackJudge::has_ndt_recovered(const double now) const
{
  return is_ndt_available(now) && now - ndt_available_since_ >= param_.ndt_recovery_sec;
}

std::string GnssFallbackJudge::find_gnss_problem(const double now) const
{
  if (!last_gnss_time_ || now - *last_gnss_time_ > param_.gnss_timeout_sec) {
    return "no recent GNSS pose";
  }

  const auto & covariance = gnss_pose_.covariance;
  const double var_x = covariance[0];
  const double var_y = covariance[7];
  const double var_z = covariance[14];
  const double var_yaw = covariance[35];
  if (
    !is_valid_variance(var_x) || !is_valid_variance(var_y) || !is_valid_variance(var_z) ||
    !is_valid_variance(var_yaw)) {
    return "the GNSS pose has no valid covariance";
  }
  if (std::sqrt(std::max(var_x, var_y)) > param_.gnss_max_stddev_xy_m) {
    return "the horizontal standard deviation of GNSS is too large";
  }
  if (std::sqrt(var_z) > param_.gnss_max_stddev_z_m) {
    return "the vertical standard deviation of GNSS is too large";
  }
  if (std::sqrt(var_yaw) * rad_to_deg > param_.gnss_max_stddev_yaw_deg) {
    return "the yaw standard deviation of GNSS is too large";
  }
  return {};
}

std::string GnssFallbackJudge::find_disagreement() const
{
  // The vehicle moves while GNSS is on its way: the latest localization result would be ahead of it
  const auto time_difference = [this](const StampedPose & p) {
    return std::abs(p.stamp - gnss_stamp_);
  };
  const auto nearest = std::min_element(
    localization_poses_.begin(), localization_poses_.end(),
    [&](const auto & a, const auto & b) { return time_difference(a) < time_difference(b); });
  if (
    nearest == localization_poses_.end() ||
    !(time_difference(*nearest) <= max_time_difference_sec)) {
    return "no localization result at the time of the GNSS pose";
  }

  const auto & gnss = gnss_pose_.pose;
  // The negated comparisons also reject NaN
  if (!(distance_2d(gnss.position, nearest->pose.position) <= param_.max_position_difference_m)) {
    return "the GNSS position is too far from the localization result";
  }
  const double yaw_difference =
    std::remainder(yaw_of(gnss.orientation) - yaw_of(nearest->pose.orientation), 2.0 * M_PI);
  if (!(std::abs(yaw_difference) * rad_to_deg <= param_.max_yaw_difference_deg)) {
    return "the GNSS yaw is too different from the localization result";
  }
  return {};
}
}  // namespace autoware::pose_estimator_arbiter::switch_rule
