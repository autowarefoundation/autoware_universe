// Copyright 2023 The Autoware Foundation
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

#ifndef AUTOWARE__MPC_LATERAL_CONTROLLER__STEERING_PREDICTOR_HPP_
#define AUTOWARE__MPC_LATERAL_CONTROLLER__STEERING_PREDICTOR_HPP_

#include "rclcpp/rclcpp.hpp"

#include "autoware_control_msgs/msg/lateral.hpp"

#include <memory>
#include <vector>

namespace autoware::motion::control::mpc_lateral_controller
{
using autoware_control_msgs::msg::Lateral;

class SteeringPredictor
{
public:
  SteeringPredictor(const double steer_tau, const double steer_delay);
  ~SteeringPredictor() = default;

  /// Apply the new delay to stored commands, keeping the last estimate and its time.
  void updateModel(double steer_tau, double input_delay);

  /**
   * @brief Calculate the predicted steering based on the given vehicle model.
   * @param now The time of this computation.
   * @return The predicted steering angle.
   */
  double calcSteerPrediction(const rclcpp::Time & now);

  /**
   * @brief Store the steering command in the buffer.
   * @param steer The steering command to be stored.
   * @param now The time the command is sent.
   */
  void storeSteerCmd(const double steer, const rclcpp::Time & now);

  /// Last command issued, or zero before the first command.
  double lastSteerCmd() const
  {
    return m_ctrl_cmd_vec.empty() ? 0.0 : m_ctrl_cmd_vec.back().steering_tire_angle;
  }

private:
  // The previously predicted steering value.
  double m_steer_prediction_prev = 0.0;

  // Previous computation time.
  rclcpp::Time m_time_prev = rclcpp::Time(0, 0, RCL_ROS_TIME);

  // time constant for the steering dynamics
  double m_steer_tau;

  // time delay for the steering dynamics
  double m_input_delay;

  // Buffer of sent control commands.
  std::vector<Lateral> m_ctrl_cmd_vec;

  /**
   * @brief Get the sum of all steering commands over the given time range.
   * @param t_start The start time of the range.
   * @param t_end The end time of the range.
   * @param time_constant The time constant for the sum calculation.
   * @return The sum of the steering commands.
   */
  double getSteerCmdSum(
    const rclcpp::Time & t_start, const rclcpp::Time & t_end, const double time_constant) const;

  /**
   * @brief Set previously calculated steering
   */
  void setPrevResult(const double & steering);
};

}  // namespace autoware::motion::control::mpc_lateral_controller

#endif  // AUTOWARE__MPC_LATERAL_CONTROLLER__STEERING_PREDICTOR_HPP_
