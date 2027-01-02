// Copyright 2018-2021 The Autoware Foundation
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

#include "autoware/mpc_lateral_controller/mpc.hpp"

#include "autoware/interpolation/linear_interpolation.hpp"
#include "autoware/motion_utils/trajectory/trajectory.hpp"
#include "autoware/mpc_lateral_controller/mpc_utils.hpp"
#include "autoware_utils/geometry/geometry.hpp"
#include "autoware_utils/math/unit_conversion.hpp"
#include "rclcpp/rclcpp.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::motion::control::mpc_lateral_controller
{
using autoware_utils::calc_distance2d;
using autoware_utils::normalize_radian;
using autoware_utils::rad2deg;

namespace
{

bool interpolateReferenceStateAtTime(
  const MPCTrajectory & traj, const double target_time, Pose * pose, double * nearest_time,
  size_t * nearest_index)
{
  if (!pose || !nearest_time || !nearest_index) {
    return false;
  }
  if (traj.empty()) {
    return false;
  }

  const std::vector<double> out_time{
    std::clamp(target_time, traj.relative_time.front(), traj.relative_time.back())};
  MPCTrajectory interpolated;
  if (!MPCUtils::linearInterpMPCTrajectory(traj.relative_time, traj, out_time, interpolated)) {
    return false;
  }
  if (interpolated.empty()) {
    return false;
  }

  pose->position.x = interpolated.x.front();
  pose->position.y = interpolated.y.front();
  pose->position.z = interpolated.z.front();
  pose->orientation = autoware_utils_geometry::create_quaternion_from_yaw(interpolated.yaw.front());
  *nearest_time = interpolated.relative_time.front();

  const auto upper =
    std::lower_bound(traj.relative_time.begin(), traj.relative_time.end(), *nearest_time);
  if (upper == traj.relative_time.end()) {
    *nearest_index = traj.size() - 1;
  } else {
    *nearest_index = static_cast<size_t>(std::distance(traj.relative_time.begin(), upper));
  }
  return true;
}

struct NearestSegmentIndices
{
  size_t prev_idx{};
  size_t next_idx{};
};

NearestSegmentIndices calcNearestSegmentIndices(
  const Trajectory & autoware_trajectory, const Pose & self_pose, const size_t nearest_index)
{
  NearestSegmentIndices indices{nearest_index, nearest_index};
  if (autoware_trajectory.points.size() < 2) {
    return indices;
  }

  if (nearest_index == 0) {
    indices.prev_idx = 0;
    indices.next_idx = 1;
  } else if (nearest_index == autoware_trajectory.points.size() - 1) {
    indices.prev_idx = autoware_trajectory.points.size() - 2;
    indices.next_idx = autoware_trajectory.points.size() - 1;
  } else {
    const double signed_length = autoware::motion_utils::calcLongitudinalOffsetToSegment(
      autoware_trajectory.points, nearest_index, self_pose.position);
    if (signed_length <= 0.0) {
      indices.prev_idx = nearest_index - 1;
      indices.next_idx = nearest_index;
    } else {
      indices.prev_idx = nearest_index;
      indices.next_idx = nearest_index + 1;
    }
  }
  return indices;
}

Trajectory buildNearestSegmentTrajectory(
  const Trajectory & autoware_trajectory, const size_t nearest_index,
  const NearestSegmentIndices & indices)
{
  Trajectory nearest_segment_trajectory;
  nearest_segment_trajectory.points.push_back(autoware_trajectory.points.at(indices.prev_idx));
  if (nearest_index != indices.prev_idx && nearest_index != indices.next_idx) {
    nearest_segment_trajectory.points.push_back(autoware_trajectory.points.at(nearest_index));
  }
  if (indices.next_idx != indices.prev_idx) {
    nearest_segment_trajectory.points.push_back(autoware_trajectory.points.at(indices.next_idx));
  }
  return nearest_segment_trajectory;
}

void setHeader(
  MpcResult & result, const builtin_interfaces::msg::Time & stamp, const std::string & frame_id)
{
  result.ctrl_cmd.stamp = stamp;
  for (auto & control : result.ctrl_cmd_horizon.controls) {
    control.stamp = stamp;
  }
  result.diagnostic.stamp = stamp;
  result.predicted_trajectory.header.stamp = stamp;
  result.predicted_trajectory.header.frame_id = frame_id;
  if (result.debug_msgs) {
    result.debug_msgs->predicted_trajectory_frenet.header.stamp = stamp;
    result.debug_msgs->predicted_trajectory_frenet.header.frame_id = frame_id;
    result.debug_msgs->resampled_reference_trajectory.header.stamp = stamp;
    result.debug_msgs->resampled_reference_trajectory.header.frame_id = frame_id;
    result.debug_msgs->nearest_pose.header.stamp = stamp;
    result.debug_msgs->nearest_pose.header.frame_id = frame_id;
    result.debug_msgs->nearest_segment_trajectory.header.stamp = stamp;
    result.debug_msgs->nearest_segment_trajectory.header.frame_id = frame_id;
    result.debug_msgs->nearest_info.stamp = stamp;
  }
}

size_t delaySampleCount(const double delay, const double period, const size_t max_size)
{
  if (!std::isfinite(period) || period <= 0.0) {
    throw std::invalid_argument("MPC control period must be positive and finite");
  }
  if (!std::isfinite(delay) || delay < 0.0) {
    throw std::invalid_argument("Invalid MPC input delay");
  }

  const double steps = std::round(delay / period);
  if (steps >= static_cast<double>(max_size)) {
    throw std::invalid_argument("MPC input delay exceeds the buffer capacity");
  }
  return static_cast<size_t>(steps);
}

void resizeInputBuffer(std::deque<double> & buffer, const size_t count, const double last_command)
{
  while (buffer.size() > count) {
    buffer.pop_front();
  }
  if (buffer.size() < count) {
    // Hold the oldest command over missing cycles. At zero delay only the last command is known.
    const double oldest = buffer.empty() ? last_command : buffer.front();
    buffer.insert(buffer.begin(), count - buffer.size(), oldest);
  }
}

}  // namespace

void MPC::setParameters(const MPCParam & param)
{
  const auto count = delaySampleCount(param.input_delay, m_ctrl_period, m_input_buffer.max_size());
  m_param = param;
  m_param.input_delay = static_cast<double>(count) * m_ctrl_period;
  if (m_steering_predictor) {
    m_steering_predictor->updateModel(m_param.steer_tau, m_param.input_delay);
  } else {
    initializeSteeringPredictor();
  }
  resizeInputBuffer(m_input_buffer, count, m_steering_predictor->lastSteerCmd());
}

MpcResult MPC::calculateMPC(
  const SteeringReport & current_steer, const Odometry & current_kinematics,
  const builtin_interfaces::msg::Time & stamp)
{
  // since the reference trajectory does not take into account the current velocity of the ego
  // vehicle, it needs to calculate the trajectory velocity considering the longitudinal dynamics.
  const auto reference_trajectory =
    applyVelocityDynamicsFilter(m_reference_trajectory, current_kinematics);

  // get the necessary data
  const auto get_data_result =
    getData(reference_trajectory, current_steer, current_kinematics, rclcpp::Time(stamp));
  if (!get_data_result) {
    MpcResult failure_result{false, fmt::format("getting MPC Data ({}).", get_data_result.error())};
    setHeader(failure_result, stamp, m_reference_trajectory_frame_id);
    return failure_result;
  }
  const auto & mpc_data_raw = get_data_result.value();

  // Calculate nearest pose for debugging purposes
  PoseStamped nearest_pose{};
  std::optional<MpcDebugTopicMessage> debug_msgs{};
  if (m_publish_debug_trajectories) {
    nearest_pose.pose = mpc_data_raw.nearest_pose;
    // Populate the parts that are already known so that debug topics keep being published with
    // consistent timestamps even if the MPC fails before the remaining fields are computed below.
    debug_msgs = MpcDebugTopicMessage{
      Trajectory{}, Trajectory{}, nearest_pose, mpc_data_raw.nearest_segment_trajectory,
      mpc_data_raw.nearest_info};
  }

  // For temporal mode, shift the internal MPC time origin to the ego-projected nearest point.
  // This keeps planner-provided time intervals while making t=0 correspond to "current ego".
  MPCTrajectory mpc_reference_trajectory = reference_trajectory;
  MPCData mpc_data = mpc_data_raw;
  if (m_use_temporal_trajectory) {
    const double nearest_time_offset = mpc_data_raw.nearest_time;
    for (auto & t : mpc_reference_trajectory.relative_time) {
      t -= nearest_time_offset;
    }
    mpc_data.nearest_time = 0.0;
  }

  // calculate initial state of the error dynamics
  const auto x0 = getInitialState(mpc_data);

  // apply time delay compensation to the initial state
  const auto delay_compensation_result =
    updateStateForDelayCompensation(mpc_reference_trajectory, mpc_data.nearest_time, x0);
  if (!delay_compensation_result) {
    MpcResult failure_result{
      false, fmt::format("delay compensation ({}).", delay_compensation_result.error())};
    failure_result.debug_msgs = debug_msgs;
    setHeader(failure_result, stamp, m_reference_trajectory_frame_id);
    return failure_result;
  }
  const auto & x0_delayed = delay_compensation_result.value();

  // resample reference trajectory with mpc sampling time
  const double mpc_start_time = mpc_data.nearest_time + m_param.input_delay;
  const double prediction_dt =
    getPredictionDeltaTime(mpc_start_time, mpc_reference_trajectory, current_kinematics);

  const auto resample_result =
    resampleMPCTrajectoryByTime(mpc_start_time, prediction_dt, mpc_reference_trajectory);
  if (!resample_result) {
    MpcResult failure_result{
      false, fmt::format("trajectory resampling ({}).", resample_result.error())};
    failure_result.debug_msgs = debug_msgs;
    setHeader(failure_result, stamp, m_reference_trajectory_frame_id);
    return failure_result;
  }
  const auto & mpc_resampled_ref_trajectory = resample_result.value();

  // Calculate resampled reference trajectory for debugging purposes
  Trajectory resampled_reference_trajectory{};
  if (m_publish_debug_trajectories) {
    resampled_reference_trajectory =
      MPCUtils::convertToAutowareTrajectory(mpc_resampled_ref_trajectory);
    debug_msgs->resampled_reference_trajectory = resampled_reference_trajectory;
  }

  // generate mpc matrix : predict equation Xec = Aex * x0 + Bex * Uex + Wex
  const auto mpc_matrix = generateMPCMatrix(mpc_resampled_ref_trajectory, prediction_dt);

  // solve Optimization problem
  const auto opt_result = executeOptimization(
    mpc_matrix, x0_delayed, prediction_dt, mpc_resampled_ref_trajectory,
    current_kinematics.twist.twist.linear.x);
  if (!opt_result) {
    MpcResult failure_result{false, fmt::format("optimization failure ({}).", opt_result.error())};
    failure_result.debug_msgs = debug_msgs;
    setHeader(failure_result, stamp, m_reference_trajectory_frame_id);
    return failure_result;
  }
  const auto & Uex = opt_result.value();

  // apply filters for the input limitation and low pass filter
  const double u_saturated = std::clamp(Uex(0), -m_steer_lim, m_steer_lim);
  const double u_filtered = m_lpf_steering_cmd.filter(u_saturated);

  // set control command
  Lateral ctrl_cmd{};
  ctrl_cmd.steering_tire_angle = static_cast<float>(u_filtered);
  ctrl_cmd.steering_tire_rotation_rate = static_cast<float>(calcDesiredSteeringRate(
    mpc_matrix, x0_delayed, Uex, u_filtered, current_steer.steering_tire_angle, prediction_dt));

  // save the control command for the steering prediction
  m_steering_predictor->storeSteerCmd(u_filtered, rclcpp::Time(stamp));

  // save input to buffer for delay compensation
  m_input_buffer.push_back(ctrl_cmd.steering_tire_angle);
  m_input_buffer.pop_front();

  // save previous input for the mpc rate limit
  m_raw_steer_cmd_pprev = m_raw_steer_cmd_prev;
  m_raw_steer_cmd_prev = Uex(0);

  /* calculate predicted trajectory */
  Eigen::VectorXd initial_state = m_use_delayed_initial_state ? x0_delayed : x0;
  const auto predicted_trajectory = calculatePredictedTrajectory(
    mpc_matrix, initial_state, Uex, mpc_resampled_ref_trajectory, prediction_dt, "world");

  // Calculate predicted trajectory in Frenet coordinate for debugging purposes
  if (m_publish_debug_trajectories) {
    debug_msgs->predicted_trajectory_frenet = calculatePredictedTrajectory(
      mpc_matrix, initial_state, Uex, mpc_resampled_ref_trajectory, prediction_dt, "frenet");
  }

  // prepare diagnostic message
  const auto diagnostic =
    generateDiagData(reference_trajectory, mpc_data, mpc_matrix, ctrl_cmd, Uex, current_kinematics);

  // create LateralHorizon command
  LateralHorizon ctrl_cmd_horizon{};
  ctrl_cmd_horizon.time_step_ms = prediction_dt * 1000.0;
  ctrl_cmd_horizon.controls.push_back(ctrl_cmd);
  for (auto it = std::next(Uex.begin()); it != Uex.end(); ++it) {
    Lateral lateral{};
    lateral.steering_tire_angle = static_cast<float>(std::clamp(*it, -m_steer_lim, m_steer_lim));
    lateral.steering_tire_rotation_rate =
      (lateral.steering_tire_angle - ctrl_cmd_horizon.controls.back().steering_tire_angle) /
      prediction_dt;
    ctrl_cmd_horizon.controls.push_back(lateral);
  }

  MpcResult result{true,       "",        ctrl_cmd, ctrl_cmd_horizon, predicted_trajectory,
                   diagnostic, debug_msgs};
  setHeader(result, stamp, m_reference_trajectory_frame_id);
  return result;
}

Float32MultiArrayStamped MPC::generateDiagData(
  const MPCTrajectory & reference_trajectory, const MPCData & mpc_data,
  const MPCMatrix & mpc_matrix, const Lateral & ctrl_cmd, const VectorXd & Uex,
  const Odometry & current_kinematics) const
{
  Float32MultiArrayStamped diagnostic;

  // prepare diagnostic message
  const double nearest_k = reference_trajectory.k.at(mpc_data.nearest_idx);
  const double nearest_smooth_k = reference_trajectory.smooth_k.at(mpc_data.nearest_idx);
  const double wb = m_vehicle_model_ptr->getWheelbase();
  const double current_velocity = current_kinematics.twist.twist.linear.x;
  const double wz_predicted = current_velocity * std::tan(mpc_data.predicted_steer) / wb;
  const double wz_measured = current_velocity * std::tan(mpc_data.steer) / wb;
  const double wz_command = current_velocity * std::tan(ctrl_cmd.steering_tire_angle) / wb;
  const int iteration_num = m_qpsolver_ptr->getTakenIter();
  const double runtime = m_qpsolver_ptr->getRunTime();
  const double objective_value = m_qpsolver_ptr->getObjVal();

  typedef decltype(diagnostic.data)::value_type DiagnosticValueType;
  const auto append_diag = [&](const auto & val) -> void {
    diagnostic.data.push_back(static_cast<DiagnosticValueType>(val));
  };
  append_diag(ctrl_cmd.steering_tire_angle);      // [0] final steering command (MPC + LPF)
  append_diag(Uex(0));                            // [1] mpc calculation result
  append_diag(mpc_matrix.Uref_ex(0));             // [2] feed-forward steering value
  append_diag(std::atan(nearest_smooth_k * wb));  // [3] feed-forward steering value raw
  append_diag(mpc_data.steer);                    // [4] current steering angle
  append_diag(mpc_data.lateral_err);              // [5] lateral error
  append_diag(tf2::getYaw(current_kinematics.pose.pose.orientation));  // [6] current_pose yaw
  append_diag(tf2::getYaw(mpc_data.nearest_pose.orientation));         // [7] nearest_pose yaw
  append_diag(mpc_data.yaw_err);                                       // [8] yaw error
  append_diag(reference_trajectory.vx.at(mpc_data.nearest_idx));       // [9] reference velocity
  append_diag(current_velocity);                                       // [10] measured velocity
  append_diag(wz_command);                           // [11] angular velocity from steer command
  append_diag(wz_measured);                          // [12] angular velocity from measured steer
  append_diag(current_velocity * nearest_smooth_k);  // [13] angular velocity from path curvature
  append_diag(nearest_smooth_k);          // [14] nearest path curvature (used for feed-forward)
  append_diag(nearest_k);                 // [15] nearest path curvature (not smoothed)
  append_diag(mpc_data.predicted_steer);  // [16] predicted steer
  append_diag(wz_predicted);              // [17] angular velocity from predicted steer
  append_diag(iteration_num);             // [18] iteration number
  append_diag(runtime);                   // [19] runtime of the latest problem solved
  append_diag(objective_value);           // [20] objective value of the latest problem solved
  append_diag(mpc_data.temporal_predicted_time);                // [21] temporal predicted time
  append_diag(mpc_data.temporal_observed_time);                 // [22] temporal observed time
  append_diag(mpc_data.temporal_fused_time);                    // [23] temporal fused time
  append_diag(mpc_data.temporal_observation_used ? 1.0 : 0.0);  // [24] observation used
  append_diag(mpc_data.temporal_window_min);                    // [25] temporal window min
  append_diag(mpc_data.temporal_window_max);                    // [26] temporal window max
  append_diag(m_dlat_before_lpf);   // [27] lateral error derivative before the low pass filter
  append_diag(m_dyaw_before_lpf);   // [28] yaw error derivative before the low pass filter
  append_diag(m_dlat);              // [29] lateral error derivative
  append_diag(m_dyaw);              // [30] yaw error derivative
  append_diag(m_qp_solve_time_ms);  // [31] wall time the solver call took [ms]

  return diagnostic;
}

void MPC::setReferenceTrajectory(
  const Trajectory & trajectory_msg, const TrajectoryFilteringParam & param,
  const Odometry & current_kinematics)
{
  const size_t nearest_seg_idx =
    autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      trajectory_msg.points, current_kinematics.pose.pose, ego_nearest_dist_threshold,
      ego_nearest_yaw_threshold);
  const double ego_offset_to_segment = autoware::motion_utils::calcLongitudinalOffsetToSegment(
    trajectory_msg.points, nearest_seg_idx, current_kinematics.pose.pose.position);

  const auto mpc_traj_raw =
    MPCUtils::convertToMPCTrajectory(trajectory_msg, m_use_temporal_trajectory);

  // resampling
  // Note: For temporal trajectories, skip distance-based resampling to preserve timestamps.
  // Time-based resampling will be performed later in calculateMPC().
  MPCTrajectory mpc_traj_resampled;
  if (m_use_temporal_trajectory) {
    mpc_traj_resampled = mpc_traj_raw;
  } else {
    const auto [success_resample, resampled] = MPCUtils::resampleMPCTrajectoryByDistance(
      mpc_traj_raw, param.traj_resample_dist, nearest_seg_idx, ego_offset_to_segment);
    if (!success_resample) {
      AW_MPC_WARN_THROTTLE(
        *m_writer, 3.0, "[setReferenceTrajectory] spline error when resampling by distance");
      return;
    }
    mpc_traj_resampled = resampled;
  }

  const auto is_forward_shift =
    autoware::motion_utils::isDrivingForward(mpc_traj_resampled.toTrajectoryPoints());

  // if driving direction is unknown, use previous value
  m_is_forward_shift = is_forward_shift ? is_forward_shift.value() : m_is_forward_shift;

  // path smoothing
  MPCTrajectory mpc_traj_smoothed = mpc_traj_resampled;  // smooth filtered trajectory
  const int mpc_traj_resampled_size = static_cast<int>(mpc_traj_resampled.size());
  if (
    param.enable_path_smoothing && mpc_traj_resampled_size > 2 * param.path_filter_moving_ave_num) {
    using MoveAverageFilter::filt_vector;
    if (
      !filt_vector(param.path_filter_moving_ave_num, mpc_traj_smoothed.x) ||
      !filt_vector(param.path_filter_moving_ave_num, mpc_traj_smoothed.y) ||
      !filt_vector(param.path_filter_moving_ave_num, mpc_traj_smoothed.yaw) ||
      !filt_vector(param.path_filter_moving_ave_num, mpc_traj_smoothed.vx)) {
      AW_MPC_DEBUG(*m_writer, "path callback: filtering error. stop filtering.");
      mpc_traj_smoothed = mpc_traj_resampled;
    }
  }

  /*
   * Extend terminal points
   * Note: The current MPC does not properly take into account the attitude angle at the end of the
   * path. By extending the end of the path in the attitude direction, the MPC can consider the
   * attitude angle well, resulting in improved control performance. If the trajectory is
   * well-defined considering the end point attitude angle, this feature is not necessary.
   */
  if (param.extend_trajectory_for_end_yaw_control) {
    MPCUtils::extendTrajectoryInYawDirection(
      mpc_traj_raw.yaw.back(), param.traj_resample_dist, m_is_forward_shift, mpc_traj_smoothed);
  }

  // calculate yaw angle
  const bool use_input_yaw_for_short_segment = m_use_temporal_trajectory;
  MPCUtils::calcTrajectoryYawFromXY(
    *m_writer, mpc_traj_smoothed, m_is_forward_shift, use_input_yaw_for_short_segment);
  MPCUtils::convertEulerAngleToMonotonic(mpc_traj_smoothed.yaw);

  // calculate curvature
  if (m_use_temporal_trajectory) {
    MPCUtils::calcTrajectoryCurvatureBySpatialResample(
      param.curvature_smoothing_num_traj, param.curvature_smoothing_num_ref_steer,
      param.traj_resample_dist, mpc_traj_smoothed);
  } else {
    MPCUtils::calcTrajectoryCurvature(
      param.curvature_smoothing_num_traj, param.curvature_smoothing_num_ref_steer,
      mpc_traj_smoothed);
  }

  // stop velocity at a terminal point
  mpc_traj_smoothed.vx.back() = 0.0;

  // add a extra point on back with extended time to make the mpc stable.
  auto last_point = mpc_traj_smoothed.back();
  last_point.relative_time += 100.0;  // extra time to prevent mpc calc failure due to short time
  last_point.vx = 0.0;                // stop velocity at a terminal point
  mpc_traj_smoothed.push_back(last_point);

  mpc_traj_smoothed.stamp = trajectory_msg.header.stamp;

  m_reference_trajectory = mpc_traj_smoothed;
  m_reference_trajectory_frame_id = trajectory_msg.header.frame_id;
}

void MPC::resetPrevResult(const SteeringReport & current_steer)
{
  // Consider limit. The prev value larger than limitation breaks the optimization constraint and
  // results in optimization failure.
  const float steer_lim_f = static_cast<float>(m_steer_lim);
  m_raw_steer_cmd_prev = std::clamp(current_steer.steering_tire_angle, -steer_lim_f, steer_lim_f);
  m_raw_steer_cmd_pprev = std::clamp(current_steer.steering_tire_angle, -steer_lim_f, steer_lim_f);
}

tl::expected<MPCData, std::string> MPC::getData(
  const MPCTrajectory & traj, const SteeringReport & current_steer,
  const Odometry & current_kinematics, const rclcpp::Time & stamp)
{
  const auto current_pose = current_kinematics.pose.pose;

  MPCData data;
  if (m_use_temporal_trajectory) {
    const double traj_start_time = traj.relative_time.front();
    const double traj_end_time = traj.relative_time.back();

    const rclcpp::Time traj_stamp(traj.stamp);
    const double elapsed_time = (stamp - traj_stamp).seconds();
    const double fused_time = std::clamp(elapsed_time, traj_start_time, traj_end_time);
    data.temporal_predicted_time = fused_time;
    data.temporal_fused_time = fused_time;

    if (!interpolateReferenceStateAtTime(
          traj, fused_time, &(data.nearest_pose), &(data.nearest_time), &(data.nearest_idx))) {
      return tl::make_unexpected("error in calculating temporal nearest pose");
    }
    m_prev_nearest_time = data.nearest_time;
  } else {
    if (!MPCUtils::calcNearestPoseInterp(
          traj, current_pose, &(data.nearest_pose), &(data.nearest_idx), &(data.nearest_time),
          ego_nearest_dist_threshold, ego_nearest_yaw_threshold)) {
      return tl::make_unexpected("error in calculating nearest pose");
    }
    m_prev_nearest_time.reset();
  }

  // get data
  data.steer = static_cast<double>(current_steer.steering_tire_angle);
  data.lateral_err = MPCUtils::calcLateralError(current_pose, data.nearest_pose);
  data.yaw_err = normalize_radian(
    tf2::getYaw(current_pose.orientation) - tf2::getYaw(data.nearest_pose.orientation));

  // get predicted steer
  data.predicted_steer = m_steering_predictor->calcSteerPrediction(stamp);

  if (m_publish_debug_trajectories) {
    const auto autoware_traj = MPCUtils::convertToAutowareTrajectory(traj);
    if (!traj.empty() && !autoware_traj.points.empty()) {
      const size_t nearest_idx = std::min(data.nearest_idx, traj.size() - 1);
      const auto nearest_segment_indices =
        calcNearestSegmentIndices(autoware_traj, current_pose, nearest_idx);
      data.nearest_segment_prev_idx = nearest_segment_indices.prev_idx;
      data.nearest_segment_next_idx = nearest_segment_indices.next_idx;
      data.nearest_segment_trajectory =
        buildNearestSegmentTrajectory(autoware_traj, nearest_idx, nearest_segment_indices);
      data.nearest_info = buildNearestInfoMessage(
        traj, current_pose, data, nearest_idx, data.nearest_segment_prev_idx,
        data.nearest_segment_next_idx);
    }
  }

  // check trajectory time length
  const double required_prediction_time = [&]() {
    if (m_use_temporal_trajectory) {
      return m_param.prediction_dt * static_cast<double>(m_param.prediction_horizon - 1);
    }
    return m_param.min_prediction_length / static_cast<double>(m_param.prediction_horizon - 1);
  }();
  auto end_time =
    data.nearest_time + m_param.input_delay + m_ctrl_period + required_prediction_time;
  if (end_time > traj.relative_time.back()) {
    return tl::make_unexpected("path is too short for prediction.");
  }
  return data;
}

Float32MultiArrayStamped MPC::buildNearestInfoMessage(
  const MPCTrajectory & traj, const Pose & self_pose, const MPCData & mpc_data,
  const size_t nearest_idx, const size_t prev_idx, const size_t next_idx) const
{
  const double prev_t = traj.relative_time.at(prev_idx);
  const double next_t = traj.relative_time.at(next_idx);
  const double dt = next_t - prev_t;
  const double ratio = (std::fabs(dt) < std::numeric_limits<double>::epsilon())
                         ? 0.0
                         : std::clamp((mpc_data.nearest_time - prev_t) / dt, 0.0, 1.0);

  const double dx = self_pose.position.x - mpc_data.nearest_pose.position.x;
  const double dy = self_pose.position.y - mpc_data.nearest_pose.position.y;
  const double distance = std::hypot(dx, dy);
  const double nearest_yaw = tf2::getYaw(mpc_data.nearest_pose.orientation);
  const double longitudinal_error = std::cos(nearest_yaw) * dx + std::sin(nearest_yaw) * dy;

  Float32MultiArrayStamped info_msg;
  info_msg.data.reserve(15);
  info_msg.data.push_back(static_cast<float>(nearest_idx));            // [0] nearest_idx
  info_msg.data.push_back(static_cast<float>(mpc_data.nearest_time));  // [1] nearest_time [s]
  info_msg.data.push_back(static_cast<float>(prev_idx));               // [2] prev_idx
  info_msg.data.push_back(static_cast<float>(next_idx));               // [3] next_idx
  info_msg.data.push_back(static_cast<float>(prev_t));                 // [4] prev_time [s]
  info_msg.data.push_back(static_cast<float>(next_t));                 // [5] next_time [s]
  info_msg.data.push_back(static_cast<float>(ratio));                  // [6] interpolation ratio
  info_msg.data.push_back(static_cast<float>(distance));  // [7] ego-nearest distance [m]
  info_msg.data.push_back(
    static_cast<float>(longitudinal_error));  // [8] signed longitudinal error [m]
  info_msg.data.push_back(
    static_cast<float>(mpc_data.temporal_predicted_time));  // [9] temporal predicted time [s]
  info_msg.data.push_back(
    static_cast<float>(mpc_data.temporal_observed_time));  // [10] temporal observed time [s]
  info_msg.data.push_back(
    static_cast<float>(mpc_data.temporal_fused_time));  // [11] temporal fused time [s]
  info_msg.data.push_back(
    static_cast<float>(mpc_data.temporal_observation_used ? 1.0 : 0.0));  // [12] used
  info_msg.data.push_back(
    static_cast<float>(mpc_data.temporal_window_min));  // [13] temporal window min [s]
  info_msg.data.push_back(
    static_cast<float>(mpc_data.temporal_window_max));  // [14] temporal window max [s]
  return info_msg;
}

tl::expected<MPCTrajectory, std::string> MPC::resampleMPCTrajectoryByTime(
  const double ts, const double prediction_dt, const MPCTrajectory & input) const
{
  MPCTrajectory output;
  std::vector<double> mpc_time_v;
  for (double i = 0; i < static_cast<double>(m_param.prediction_horizon); ++i) {
    mpc_time_v.push_back(ts + i * prediction_dt);
  }
  if (!MPCUtils::linearInterpMPCTrajectory(input.relative_time, input, mpc_time_v, output)) {
    return tl::make_unexpected("mpc resample error");
  }
  return output;
}

VectorXd MPC::getInitialState(const MPCData & data)
{
  const int DIM_X = m_vehicle_model_ptr->getDimX();
  VectorXd x0 = VectorXd::Zero(DIM_X);

  const auto & lat_err = data.lateral_err;
  const auto & steer = m_use_steer_prediction ? data.predicted_steer : data.steer;
  const auto & yaw_err = data.yaw_err;

  const auto vehicle_model = m_vehicle_model_ptr->modelName();
  if (vehicle_model == "kinematics") {
    x0 << lat_err, yaw_err, steer;
  } else if (vehicle_model == "kinematics_no_delay") {
    x0 << lat_err, yaw_err;
  } else if (vehicle_model == "dynamics") {
    double dlat = (lat_err - m_lateral_error_prev) / m_ctrl_period;
    double dyaw = (yaw_err - m_yaw_error_prev) / m_ctrl_period;
    m_lateral_error_prev = lat_err;
    m_yaw_error_prev = yaw_err;
    m_dlat_before_lpf = dlat;
    m_dyaw_before_lpf = dyaw;
    dlat = m_lpf_lateral_error.filter(dlat);
    dyaw = m_lpf_yaw_error.filter(dyaw);
    m_dlat = dlat;
    m_dyaw = dyaw;
    x0 << lat_err, dlat, yaw_err, dyaw;
  } else {
    AW_MPC_ERROR(*m_writer, "vehicle_model_type is undefined");
  }
  return x0;
}

tl::expected<VectorXd, std::string> MPC::updateStateForDelayCompensation(
  const MPCTrajectory & traj, const double & start_time, const VectorXd & x0_orig)
{
  const int DIM_X = m_vehicle_model_ptr->getDimX();
  const int DIM_U = m_vehicle_model_ptr->getDimU();
  const int DIM_Y = m_vehicle_model_ptr->getDimY();

  MatrixXd Ad(DIM_X, DIM_X);
  MatrixXd Bd(DIM_X, DIM_U);
  MatrixXd Wd(DIM_X, 1);
  MatrixXd Cd(DIM_Y, DIM_X);

  const double sign_vx = m_is_forward_shift ? 1 : -1;

  MatrixXd x_curr = x0_orig;
  double mpc_curr_time = start_time;
  for (size_t i = 0; i < m_input_buffer.size(); ++i) {
    double k, v = 0.0;
    try {
      // NOTE: When driving backward, the curvature's sign should be reversed.
      k = autoware::interpolation::lerp(traj.relative_time, traj.k, mpc_curr_time) * sign_vx;
      v = autoware::interpolation::lerp(traj.relative_time, traj.vx, mpc_curr_time);
    } catch (const std::exception & e) {
      AW_MPC_ERROR(*m_writer, "mpc resample failed at delay compensation, stop mpc: {}", e.what());
      return tl::make_unexpected(std::string(e.what()));
    }

    // get discrete state matrix A, B, C, W
    m_vehicle_model_ptr->setVelocity(v);
    m_vehicle_model_ptr->setCurvature(k);
    m_vehicle_model_ptr->calculateDiscreteMatrix(Ad, Bd, Cd, Wd, m_ctrl_period);
    MatrixXd ud = MatrixXd::Zero(DIM_U, 1);
    ud(0, 0) = m_input_buffer.at(i);  // for steering input delay
    x_curr = Ad * x_curr + Bd * ud + Wd;
    mpc_curr_time += m_ctrl_period;
  }
  return x_curr;
}

MPCTrajectory MPC::applyVelocityDynamicsFilter(
  const MPCTrajectory & input, const Odometry & current_kinematics) const
{
  const auto autoware_traj = MPCUtils::convertToAutowareTrajectory(input);
  if (autoware_traj.points.empty()) {
    return input;
  }

  const size_t nearest_seg_idx =
    autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      autoware_traj.points, current_kinematics.pose.pose, ego_nearest_dist_threshold,
      ego_nearest_yaw_threshold);

  MPCTrajectory output = input;
  MPCUtils::dynamicSmoothingVelocity(
    nearest_seg_idx, current_kinematics.twist.twist.linear.x, m_param.acceleration_limit,
    m_param.velocity_time_constant, output, m_use_temporal_trajectory);

  auto last_point = output.back();
  last_point.relative_time += 100.0;  // extra time to prevent mpc calc failure due to short time
  last_point.vx = 0.0;                // stop velocity at a terminal point
  output.push_back(last_point);
  return output;
}

/*
 * predict equation: Xec = Aex * x0 + Bex * Uex + Wex
 * cost function: J = Xex' * Qex * Xex + (Uex - Uref)' * R1ex * (Uex - Uref_ex) + Uex' * R2ex * Uex
 * Qex = diag([Q,Q,...]), R1ex = diag([R,R,...])
 */
MPCMatrix MPC::generateMPCMatrix(
  const MPCTrajectory & reference_trajectory, const double prediction_dt)
{
  const int N = m_param.prediction_horizon;
  const double DT = prediction_dt;
  const int DIM_X = m_vehicle_model_ptr->getDimX();
  const int DIM_U = m_vehicle_model_ptr->getDimU();
  const int DIM_Y = m_vehicle_model_ptr->getDimY();

  MPCMatrix m;
  m.Aex = MatrixXd::Zero(DIM_X * N, DIM_X);
  m.Bex = MatrixXd::Zero(DIM_X * N, DIM_U * N);
  m.Wex = MatrixXd::Zero(DIM_X * N, 1);
  m.Cex = MatrixXd::Zero(DIM_Y * N, DIM_X * N);
  m.Qex = MatrixXd::Zero(DIM_Y * N, DIM_Y * N);
  m.R1ex = MatrixXd::Zero(DIM_U * N, DIM_U * N);
  m.R2ex = MatrixXd::Zero(DIM_U * N, DIM_U * N);
  m.Uref_ex = MatrixXd::Zero(DIM_U * N, 1);

  // weight matrix depends on the vehicle model
  MatrixXd Q = MatrixXd::Zero(DIM_Y, DIM_Y);
  MatrixXd R = MatrixXd::Zero(DIM_U, DIM_U);
  MatrixXd Q_adaptive = MatrixXd::Zero(DIM_Y, DIM_Y);
  MatrixXd R_adaptive = MatrixXd::Zero(DIM_U, DIM_U);

  MatrixXd Ad(DIM_X, DIM_X);
  MatrixXd Bd(DIM_X, DIM_U);
  MatrixXd Wd(DIM_X, 1);
  MatrixXd Cd(DIM_Y, DIM_X);
  MatrixXd Uref(DIM_U, 1);

  const double sign_vx = m_is_forward_shift ? 1 : -1;

  // predict dynamics for N times
  for (int i = 0; i < N; ++i) {
    const double ref_vx = reference_trajectory.vx.at(i);
    const double ref_vx_squared = ref_vx * ref_vx;

    // NOTE: When driving backward, the curvature's sign should be reversed.
    const double ref_k = reference_trajectory.k.at(i) * sign_vx;
    const double ref_smooth_k = reference_trajectory.smooth_k.at(i) * sign_vx;

    // get discrete state matrix A, B, C, W
    m_vehicle_model_ptr->setVelocity(ref_vx);
    m_vehicle_model_ptr->setCurvature(ref_k);
    m_vehicle_model_ptr->calculateDiscreteMatrix(Ad, Bd, Cd, Wd, DT);

    Q = MatrixXd::Zero(DIM_Y, DIM_Y);
    R = MatrixXd::Zero(DIM_U, DIM_U);
    const auto mpc_weight = getWeight(ref_k);
    Q(0, 0) = mpc_weight.lat_error;
    Q(1, 1) = mpc_weight.heading_error;
    R(0, 0) = mpc_weight.steering_input;

    Q_adaptive = Q;
    R_adaptive = R;
    if (i == N - 1) {
      Q_adaptive(0, 0) = m_param.nominal_weight.terminal_lat_error;
      Q_adaptive(1, 1) = m_param.nominal_weight.terminal_heading_error;
    }
    Q_adaptive(1, 1) += ref_vx_squared * mpc_weight.heading_error_squared_vel;
    R_adaptive(0, 0) += ref_vx_squared * mpc_weight.steering_input_squared_vel;

    // update mpc matrix
    int idx_x_i = i * DIM_X;
    int idx_u_i = i * DIM_U;
    int idx_y_i = i * DIM_Y;
    if (i == 0) {
      m.Aex.block(0, 0, DIM_X, DIM_X) = Ad;
      m.Bex.block(0, 0, DIM_X, DIM_U) = Bd;
      m.Wex.block(0, 0, DIM_X, 1) = Wd;
    } else {
      int idx_x_i_prev = (i - 1) * DIM_X;
      m.Aex.block(idx_x_i, 0, DIM_X, DIM_X) = Ad * m.Aex.block(idx_x_i_prev, 0, DIM_X, DIM_X);
      for (int j = 0; j < i; ++j) {
        int idx_u_j = j * DIM_U;
        m.Bex.block(idx_x_i, idx_u_j, DIM_X, DIM_U) =
          Ad * m.Bex.block(idx_x_i_prev, idx_u_j, DIM_X, DIM_U);
      }
      m.Wex.block(idx_x_i, 0, DIM_X, 1) = Ad * m.Wex.block(idx_x_i_prev, 0, DIM_X, 1) + Wd;
    }
    m.Bex.block(idx_x_i, idx_u_i, DIM_X, DIM_U) = Bd;
    m.Cex.block(idx_y_i, idx_x_i, DIM_Y, DIM_X) = Cd;
    m.Qex.block(idx_y_i, idx_y_i, DIM_Y, DIM_Y) = Q_adaptive;
    m.R1ex.block(idx_u_i, idx_u_i, DIM_U, DIM_U) = R_adaptive;

    // get reference input (feed-forward)
    m_vehicle_model_ptr->setCurvature(ref_smooth_k);
    m_vehicle_model_ptr->calculateReferenceInput(Uref);
    if (std::fabs(Uref(0, 0)) < autoware_utils::deg2rad(m_param.zero_ff_steer_deg)) {
      Uref(0, 0) = 0.0;  // ignore curvature noise
    }
    m.Uref_ex.block(i * DIM_U, 0, DIM_U, 1) = Uref;
  }

  // add lateral jerk : weight for (v * {u(i) - u(i-1)} )^2
  for (int i = 0; i < N - 1; ++i) {
    const double ref_vx = reference_trajectory.vx.at(i);
    const double ref_k = reference_trajectory.k.at(i) * sign_vx;
    const double j = ref_vx * ref_vx * getWeight(ref_k).lat_jerk / (DT * DT);
    const Eigen::Matrix2d J = (Eigen::Matrix2d() << j, -j, -j, j).finished();
    m.R2ex.block(i, i, 2, 2) += J;
  }

  addSteerWeightR(prediction_dt, m.R2ex);

  return m;
}

/*
 * solve quadratic optimization.
 * cost function: J = Xex' * Qex * Xex + (Uex - Uref)' * R1ex * (Uex - Uref_ex) + Uex' * R2ex * Uex
 *                , Qex = diag([Q,Q,...]), R1ex = diag([R,R,...])
 * constraint matrix : lb < U < ub, lbA < A*U < ubA
 * current considered constraint
 *  - steering limit
 *  - steering rate limit
 *
 * (1)lb < u < ub && (2)lbA < Au < ubA --> (3)[lb, lbA] < [I, A]u < [ub, ubA]
 * (1)lb < u < ub ...
 * [-u_lim] < [ u0 ] < [u_lim]
 * [-u_lim] < [ u1 ] < [u_lim]
 *              ~~~
 * [-u_lim] < [ uN ] < [u_lim] (*N... DIM_U)
 * (2)lbA < Au < ubA ...
 * [prev_u0 - au_lim*ctp] < [   u0  ] < [prev_u0 + au_lim*ctp] (*ctp ... ctrl_period)
 * [    -au_lim * dt    ] < [u1 - u0] < [     au_lim * dt    ]
 * [    -au_lim * dt    ] < [u2 - u1] < [     au_lim * dt    ]
 *                            ~~~
 * [    -au_lim * dt    ] < [uN-uN-1] < [     au_lim * dt    ] (*N... DIM_U)
 */
tl::expected<VectorXd, std::string> MPC::executeOptimization(
  const MPCMatrix & m, const VectorXd & x0, const double prediction_dt, const MPCTrajectory & traj,
  const double current_velocity)
{
  VectorXd Uex;

  if (!isValid(m)) {
    return tl::make_unexpected("invalid model matrix");
  }

  const int DIM_U_N = m_param.prediction_horizon * m_vehicle_model_ptr->getDimU();

  // cost function: 1/2 * Uex' * H * Uex + f' * Uex,  H = B' * C' * Q * C * B + R
  const MatrixXd CB = m.Cex * m.Bex;
  const MatrixXd QCB = m.Qex * CB;
  // MatrixXd H = CB.transpose() * QCB + m.R1ex + m.R2ex; // This calculation is heavy. looking for
  // a good way.  //NOLINT
  MatrixXd H = MatrixXd::Zero(DIM_U_N, DIM_U_N);
  H.triangularView<Eigen::Upper>() = CB.transpose() * QCB;
  H.triangularView<Eigen::Upper>() += m.R1ex + m.R2ex;
  H.triangularView<Eigen::Lower>() = H.transpose();
  MatrixXd f = (m.Cex * (m.Aex * x0 + m.Wex)).transpose() * QCB - m.Uref_ex.transpose() * m.R1ex;
  addSteerWeightF(prediction_dt, f);

  MatrixXd A = MatrixXd::Identity(DIM_U_N, DIM_U_N);
  for (int i = 1; i < DIM_U_N; i++) {
    A(i, i - 1) = -1.0;
  }

  // steering angle limit
  VectorXd lb = VectorXd::Constant(DIM_U_N, -m_steer_lim);  // min steering angle
  VectorXd ub = VectorXd::Constant(DIM_U_N, m_steer_lim);   // max steering angle

  // steering angle rate limit
  VectorXd steer_rate_limits = calcSteerRateLimitOnTrajectory(traj, current_velocity);
  VectorXd ubA = steer_rate_limits * prediction_dt;
  VectorXd lbA = -steer_rate_limits * prediction_dt;
  ubA(0) = m_raw_steer_cmd_prev + steer_rate_limits(0) * m_ctrl_period;
  lbA(0) = m_raw_steer_cmd_prev - steer_rate_limits(0) * m_ctrl_period;

  auto t_start = std::chrono::system_clock::now();
  const auto solve_result = m_qpsolver_ptr->solve(H, f.transpose(), A, lb, ub, lbA, ubA, Uex);
  auto t_end = std::chrono::system_clock::now();
  if (!solve_result.success) {
    AW_MPC_WARN(*m_writer, "{}", solve_result.warning_message);
    return tl::make_unexpected("qp solver error");
  }
  if (!solve_result.warning_message.empty()) {
    AW_MPC_WARN_THROTTLE(*m_writer, 1.0, "{}", solve_result.warning_message);
  }

  m_qp_solve_time_ms = static_cast<double>(
    std::chrono::duration_cast<std::chrono::milliseconds>(t_end - t_start).count());

  if (Uex.array().isNaN().any()) {
    return tl::make_unexpected("model Uex including NaN");
  }
  return Uex;
}

void MPC::addSteerWeightR(const double prediction_dt, MatrixXd & R) const
{
  const int N = m_param.prediction_horizon;
  const double DT = prediction_dt;

  // add steering rate : weight for (u(i) - u(i-1) / dt )^2
  {
    const double steer_rate_r = m_param.nominal_weight.steer_rate / (DT * DT);
    const Eigen::Matrix2d D = steer_rate_r * (Eigen::Matrix2d() << 1.0, -1.0, -1.0, 1.0).finished();
    for (int i = 0; i < N - 1; ++i) {
      R.block(i, i, 2, 2) += D;
    }
    if (N > 1) {
      // steer rate i = 0
      R(0, 0) += m_param.nominal_weight.steer_rate / (m_ctrl_period * m_ctrl_period);
    }
  }

  // add steering acceleration : weight for { (u(i+1) - 2*u(i) + u(i-1)) / dt^2 }^2
  {
    const double w = m_param.nominal_weight.steer_acc;
    const double steer_acc_r = w / std::pow(DT, 4);
    const double steer_acc_r_cp1 = w / (std::pow(DT, 3) * m_ctrl_period);
    const double steer_acc_r_cp2 = w / (std::pow(DT, 2) * std::pow(m_ctrl_period, 2));
    const double steer_acc_r_cp4 = w / std::pow(m_ctrl_period, 4);
    const Eigen::Matrix3d D =
      steer_acc_r *
      (Eigen::Matrix3d() << 1.0, -2.0, 1.0, -2.0, 4.0, -2.0, 1.0, -2.0, 1.0).finished();
    for (int i = 1; i < N - 1; ++i) {
      R.block(i - 1, i - 1, 3, 3) += D;
    }
    if (N > 1) {
      // steer acc i = 1
      R(0, 0) += steer_acc_r * 1.0 + steer_acc_r_cp2 * 1.0 + steer_acc_r_cp1 * 2.0;
      R(1, 0) += steer_acc_r * -1.0 + steer_acc_r_cp1 * -1.0;
      R(0, 1) += steer_acc_r * -1.0 + steer_acc_r_cp1 * -1.0;
      R(1, 1) += steer_acc_r * 1.0;
      // steer acc i = 0
      R(0, 0) += steer_acc_r_cp4 * 1.0;
    }
  }
}

void MPC::addSteerWeightF(const double prediction_dt, MatrixXd & f) const
{
  // f is a row vector (1 x DIM_U_N)
  if (f.cols() < 2) {
    return;
  }

  const double DT = prediction_dt;

  // steer rate for i = 0: {(u(0) - u_prev) / ctrl_period}^2
  f(0, 0) += -2.0 * m_raw_steer_cmd_prev * m_param.nominal_weight.steer_rate /
             (m_ctrl_period * m_ctrl_period) * 0.5;

  // const double steer_acc_r = m_param.weight_steer_acc / std::pow(DT, 4);
  const double steer_acc_r_cp1 =
    m_param.nominal_weight.steer_acc / (std::pow(DT, 3) * m_ctrl_period);
  const double steer_acc_r_cp2 =
    m_param.nominal_weight.steer_acc / (std::pow(DT, 2) * std::pow(m_ctrl_period, 2));
  const double steer_acc_r_cp4 = m_param.nominal_weight.steer_acc / std::pow(m_ctrl_period, 4);

  // steer acc  i = 0
  f(0, 0) += (2.0 * (-2.0 * m_raw_steer_cmd_prev + m_raw_steer_cmd_pprev) * steer_acc_r_cp4) * 0.5;

  // steer acc for i = 1
  f(0, 0) += (-2.0 * m_raw_steer_cmd_prev * (steer_acc_r_cp1 + steer_acc_r_cp2)) * 0.5;
  f(0, 1) += (2.0 * m_raw_steer_cmd_prev * steer_acc_r_cp1) * 0.5;
}

double MPC::getPredictionDeltaTime(
  const double start_time, const MPCTrajectory & input, const Odometry & current_kinematics) const
{
  if (m_use_temporal_trajectory) {
    // Temporal mode: use fixed prediction_dt from parameters
    const double horizon_end_time =
      start_time + m_param.prediction_dt * static_cast<double>(m_param.prediction_horizon - 1);

    // Check if the trajectory is long enough to cover the prediction horizon
    const double t_ext = 100.0;  // extra time to prevent mpc calculation failure due to short time
    const double available_end_time = input.relative_time.back() - t_ext;

    if (horizon_end_time > available_end_time) {
      // If trajectory is too short, reduce dt to fit within available trajectory
      const double available_time = available_end_time - start_time;
      const double reduced_dt =
        available_time / static_cast<double>(m_param.prediction_horizon - 1);
      // Use reduced dt, but ensure it's not too small (at least 10% of nominal dt)
      return std::max(reduced_dt, m_param.prediction_dt * 0.1);
    }

    // Trajectory is long enough, use nominal prediction_dt
    return m_param.prediction_dt;
  } else {
    // Spatial mode (original implementation): calculate dt from distance
    // Calculate the time min_prediction_length ahead from current_pose
    const auto autoware_traj = MPCUtils::convertToAutowareTrajectory(input);
    const size_t nearest_idx = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
      autoware_traj.points, current_kinematics.pose.pose, ego_nearest_dist_threshold,
      ego_nearest_yaw_threshold);
    double sum_dist = 0;
    const double target_time = [&]() {
      const double t_ext =
        100.0;  // extra time to prevent mpc calculation failure due to short time
      for (size_t i = nearest_idx + 1; i < input.relative_time.size(); i++) {
        const double segment_dist = MPCUtils::calcDistance2d(input, i, i - 1);
        sum_dist += segment_dist;
        if (m_param.min_prediction_length < sum_dist) {
          const double prev_sum_dist = sum_dist - segment_dist;
          const double ratio = (m_param.min_prediction_length - prev_sum_dist) / segment_dist;
          const double relative_time_at_i = i == input.relative_time.size() - 1
                                              ? input.relative_time.at(i) - t_ext
                                              : input.relative_time.at(i);
          return input.relative_time.at(i - 1) +
                 (relative_time_at_i - input.relative_time.at(i - 1)) * ratio;
        }
      }
      return input.relative_time.back() - t_ext;
    }();

    // Calculate delta time for min_prediction_length
    const double dt =
      (target_time - start_time) / static_cast<double>(m_param.prediction_horizon - 1);

    return std::max(dt, m_param.prediction_dt);
  }
}

double MPC::calcDesiredSteeringRate(
  const MPCMatrix & mpc_matrix, const MatrixXd & x0, const MatrixXd & Uex, const double u_filtered,
  const float current_steer, const double predict_dt) const
{
  if (m_vehicle_model_ptr->modelName() != "kinematics") {
    // not supported yet. Use old implementation.
    return (u_filtered - current_steer) / predict_dt;
  }

  // calculate predicted states to get the steering motion
  const auto & m = mpc_matrix;
  const MatrixXd Xex = m.Aex * x0 + m.Bex * Uex + m.Wex;

  const size_t STEER_IDX = 2;  // for kinematics model

  const auto steer_0 = x0(STEER_IDX, 0);
  const auto steer_1 = Xex(STEER_IDX, 0);

  const auto steer_rate = (steer_1 - steer_0) / predict_dt;

  return steer_rate;
}

VectorXd MPC::calcSteerRateLimitOnTrajectory(
  const MPCTrajectory & trajectory, const double current_velocity) const
{
  const auto interp = [&](const auto & steer_rate_limit_map, const auto & current) {
    std::vector<double> reference, limits;
    for (const auto & p : steer_rate_limit_map) {
      reference.push_back(p.first);
      limits.push_back(p.second);
    }

    // If the speed is out of range of the reference, apply zero-order hold.
    if (current <= reference.front()) {
      return limits.front();
    }
    if (current >= reference.back()) {
      return limits.back();
    }

    // Apply linear interpolation
    for (size_t i = 0; i < reference.size() - 1; ++i) {
      if (reference.at(i) <= current && current <= reference.at(i + 1)) {
        auto ratio =
          (current - reference.at(i)) / std::max(reference.at(i + 1) - reference.at(i), 1.0e-5);
        ratio = std::clamp(ratio, 0.0, 1.0);
        const auto interp = limits.at(i) + ratio * (limits.at(i + 1) - limits.at(i));
        return interp;
      }
    }

    std::cerr << "MPC::calcSteerRateLimitOnTrajectory() interpolation logic is broken. Command "
                 "filter is not working. Please check the code."
              << std::endl;
    return reference.back();
  };

  // When the vehicle is stopped, a large steer rate limit is used for the dry steering.
  constexpr double steer_rate_lim = 100.0;
  const bool is_vehicle_stopped = std::fabs(current_velocity) < 0.01;
  if (is_vehicle_stopped) {
    return steer_rate_lim * VectorXd::Ones(m_param.prediction_horizon);
  }

  // calculate steering rate limit
  VectorXd steer_rate_limits = VectorXd::Zero(m_param.prediction_horizon);
  for (int i = 0; i < m_param.prediction_horizon; ++i) {
    // The limit depends on how sharp the curve is, not on the turn direction.
    const auto limit_by_curvature =
      interp(m_steer_rate_lim_map_by_curvature, std::fabs(trajectory.k.at(i)));
    const auto limit_by_velocity = interp(m_steer_rate_lim_map_by_velocity, trajectory.vx.at(i));
    steer_rate_limits(i) = std::min(limit_by_curvature, limit_by_velocity);
  }

  return steer_rate_limits;
}

Trajectory MPC::calculatePredictedTrajectory(
  const MPCMatrix & mpc_matrix, const Eigen::MatrixXd & x0, const Eigen::MatrixXd & Uex,
  const MPCTrajectory & reference_trajectory, const double dt, const std::string & coordinate) const
{
  MPCTrajectory predicted_mpc_trajectory;

  if (coordinate == "world") {
    predicted_mpc_trajectory = m_vehicle_model_ptr->calculatePredictedTrajectoryInWorldCoordinate(
      mpc_matrix.Aex, mpc_matrix.Bex, mpc_matrix.Cex, mpc_matrix.Wex, x0, Uex, reference_trajectory,
      dt);
  } else if (coordinate == "frenet") {
    predicted_mpc_trajectory = m_vehicle_model_ptr->calculatePredictedTrajectoryInFrenetCoordinate(
      mpc_matrix.Aex, mpc_matrix.Bex, mpc_matrix.Cex, mpc_matrix.Wex, x0, Uex, reference_trajectory,
      dt);
  } else {
    throw std::invalid_argument("Invalid coordinate system specified. Use 'world' or 'frenet'.");
  }

  // do not over the reference trajectory
  const auto predicted_length = MPCUtils::calcMPCTrajectoryArcLength(reference_trajectory);
  const auto clipped_trajectory =
    MPCUtils::clipTrajectoryByLength(predicted_mpc_trajectory, predicted_length);

  const auto predicted_trajectory =
    MPCUtils::convertToAutowareTrajectory(clipped_trajectory, m_vehicle_model_ptr->getWheelbase());

  return predicted_trajectory;
}

bool MPC::isValid(const MPCMatrix & m) const
{
  if (
    m.Aex.array().isNaN().any() || m.Bex.array().isNaN().any() || m.Cex.array().isNaN().any() ||
    m.Wex.array().isNaN().any() || m.Qex.array().isNaN().any() || m.R1ex.array().isNaN().any() ||
    m.R2ex.array().isNaN().any() || m.Uref_ex.array().isNaN().any()) {
    return false;
  }

  if (
    m.Aex.array().isInf().any() || m.Bex.array().isInf().any() || m.Cex.array().isInf().any() ||
    m.Wex.array().isInf().any() || m.Qex.array().isInf().any() || m.R1ex.array().isInf().any() ||
    m.R2ex.array().isInf().any() || m.Uref_ex.array().isInf().any()) {
    return false;
  }

  return true;
}
}  // namespace autoware::motion::control::mpc_lateral_controller
