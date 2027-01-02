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

#ifndef SWITCH_RULE__GNSS_FALLBACK_JUDGE_HPP_
#define SWITCH_RULE__GNSS_FALLBACK_JUDGE_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_with_covariance.hpp>

#include <deque>
#include <optional>
#include <string>

namespace autoware::pose_estimator_arbiter::switch_rule
{
struct GnssFallbackParam
{
  // NDT is regarded as lost when it has not published a pose for this duration [s]
  double ndt_timeout_sec{0.5};
  // NDT is trusted again when it has published poses without a loss for this duration [s]
  double ndt_recovery_sec{1.0};
  // GNSS is regarded as lost when no pose has been received for this duration [s]
  double gnss_timeout_sec{0.5};
  // Largest standard deviations of a usable GNSS pose
  double gnss_max_stddev_xy_m{0.1};
  double gnss_max_stddev_z_m{0.2};
  double gnss_max_stddev_yaw_deg{0.3};
  // Largest differences between the GNSS pose and the localization result when switching to GNSS
  double max_position_difference_m{0.5};
  double max_yaw_difference_deg{2.0};
  // Longest distance to travel without NDT [m]
  double max_fallback_distance_m{100.0};
};

// Decides whether the GNSS pose has to replace the NDT pose.
// It has no ROS interface: every time is given by the caller, in seconds.
class GnssFallbackJudge
{
public:
  enum class State {
    NDT,         // NDT is available
    GNSS,        // NDT is lost, or not stable yet, and GNSS replaces it
    UNAVAILABLE  // NDT is lost and GNSS cannot replace it
  };

  explicit GnssFallbackJudge(const GnssFallbackParam & param) : param_(param) {}

  // NDT publishes its pose only when it accepts the result of the scan matching
  void on_ndt_pose(double now);
  // The stamps are those of the messages: the poses are compared at the same time
  void on_gnss_pose(double now, double stamp, const geometry_msgs::msg::PoseWithCovariance & pose);
  void on_localization_pose(double stamp, const geometry_msgs::msg::Pose & pose);

  State update(double now);

  // To be called when the localization is initialized again: GNSS has to be confirmed again too
  void reset();

  [[nodiscard]] State state() const { return state_; }
  [[nodiscard]] const std::string & reason() const { return reason_; }
  [[nodiscard]] double fallback_distance() const { return fallback_distance_; }

private:
  [[nodiscard]] bool is_ndt_available(double now) const;
  [[nodiscard]] bool has_ndt_recovered(double now) const;
  // These return an empty string if there is no problem
  [[nodiscard]] std::string find_fallback_problem(double now) const;
  [[nodiscard]] std::string find_gnss_problem(double now) const;
  [[nodiscard]] std::string find_covariance_problem() const;
  [[nodiscard]] std::string find_disagreement() const;

  State change_state(State state, const std::string & reason);
  void confirm_gnss(double now);

  struct StampedPose
  {
    double stamp;
    geometry_msgs::msg::Pose pose;
  };

  GnssFallbackParam param_;

  State state_{State::UNAVAILABLE};
  std::string reason_{"no pose has been received"};

  std::optional<double> last_ndt_time_;
  double ndt_available_since_{0.0};
  std::optional<double> last_gnss_time_;
  double gnss_stamp_{0.0};
  geometry_msgs::msg::PoseWithCovariance gnss_pose_;
  std::deque<StampedPose> localization_poses_;  // the recent ones, oldest first

  // GNSS agreed with the localization result at least once while NDT was stable. The initial pose
  // may come from GNSS itself: without this the comparison made when switching would prove nothing.
  bool gnss_is_confirmed_{false};

  // Distance traveled with GNSS since NDT was lost. It is reset only when NDT is trusted again.
  double fallback_distance_{0.0};
  std::optional<geometry_msgs::msg::Point> distance_anchor_;
};
}  // namespace autoware::pose_estimator_arbiter::switch_rule

#endif  // SWITCH_RULE__GNSS_FALLBACK_JUDGE_HPP_
