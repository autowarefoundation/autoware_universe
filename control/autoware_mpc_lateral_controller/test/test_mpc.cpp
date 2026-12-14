// Copyright 2021 The Autoware Foundation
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
#include "autoware/mpc_lateral_controller/qp_solver/qp_solver_osqp.hpp"
#include "autoware/mpc_lateral_controller/qp_solver/qp_solver_unconstraint_fast.hpp"
#include "autoware/mpc_lateral_controller/vehicle_model/vehicle_model_bicycle_dynamics.hpp"
#include "autoware/mpc_lateral_controller/vehicle_model/vehicle_model_bicycle_kinematics.hpp"
#include "autoware/mpc_lateral_controller/vehicle_model/vehicle_model_bicycle_kinematics_no_delay.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"

#include <autoware/trajectory_follower_base/control_horizon.hpp>

#include "autoware_control_msgs/msg/lateral.hpp"
#include "autoware_planning_msgs/msg/trajectory.hpp"
#include "autoware_planning_msgs/msg/trajectory_point.hpp"
#include "autoware_vehicle_msgs/msg/steering_report.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::motion::control::mpc_lateral_controller
{

using autoware::motion::control::trajectory_follower::LateralHorizon;
using autoware_control_msgs::msg::Lateral;
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;
using autoware_vehicle_msgs::msg::SteeringReport;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::PoseStamped;

TrajectoryPoint makePoint(const double x, const double y, const float vx)
{
  TrajectoryPoint p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.longitudinal_velocity_mps = vx;
  return p;
}

nav_msgs::msg::Odometry makeOdometry(const geometry_msgs::msg::Pose & pose, const double velocity)
{
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose = pose;
  odometry.twist.twist.linear.x = velocity;
  return odometry;
}
class MPCTest : public ::testing::Test
{
protected:
  MPCParam param;
  // Test inputs
  Trajectory dummy_straight_trajectory;
  Trajectory dummy_right_turn_trajectory;
  SteeringReport neutral_steer;
  Pose pose_zero;
  double default_velocity = 1.0;
  rclcpp::Logger logger = rclcpp::get_logger("mpc_test_logger");

  // Vehicle model parameters
  double wheelbase = 2.7;
  double steer_limit = 1.0;
  double steer_tau = 0.1;
  double mass_fl = 600.0;
  double mass_fr = 600.0;
  double mass_rl = 600.0;
  double mass_rr = 600.0;
  double cf = 155494.663;
  double cr = 155494.663;

  // Filters parameter
  double steering_lpf_cutoff_hz = 3.0;
  double error_deriv_lpf_cutoff_hz = 5.0;

  // Test Parameters
  double steer_lim = 0.610865;      // 35 degrees
  double steer_rate_lim = 2.61799;  // 150 degrees
  double ctrl_period = 0.03;

  bool use_steer_prediction = true;

  TrajectoryFilteringParam trajectory_param;

  void initParam()
  {
    param.prediction_horizon = 50;
    param.prediction_dt = 0.1;
    param.zero_ff_steer_deg = 0.5;
    param.input_delay = 0.0;
    param.acceleration_limit = 2.0;
    param.velocity_time_constant = 0.3;
    param.min_prediction_length = 5.0;
    param.steer_tau = 0.1;
    param.nominal_weight.lat_error = 1.0;
    param.nominal_weight.heading_error = 1.0;
    param.nominal_weight.heading_error_squared_vel = 1.0;
    param.nominal_weight.terminal_lat_error = 1.0;
    param.nominal_weight.terminal_heading_error = 0.1;
    param.low_curvature_weight.lat_error = 0.1;
    param.low_curvature_weight.heading_error = 0.0;
    param.low_curvature_weight.heading_error_squared_vel = 0.3;
    param.nominal_weight.steering_input = 1.0;
    param.nominal_weight.steering_input_squared_vel = 0.25;
    param.nominal_weight.lat_jerk = 0.0;
    param.nominal_weight.steer_rate = 0.0;
    param.nominal_weight.steer_acc = 0.000001;
    param.low_curvature_weight.steering_input = 1.0;
    param.low_curvature_weight.steering_input_squared_vel = 0.25;
    param.low_curvature_weight.lat_jerk = 0.0;
    param.low_curvature_weight.steer_rate = 0.0;
    param.low_curvature_weight.steer_acc = 0.000001;
    param.low_curvature_thresh_curvature = 0.0;

    trajectory_param.traj_resample_dist = 0.1;
    trajectory_param.path_filter_moving_ave_num = 35;
    trajectory_param.curvature_smoothing_num_traj = 1;
    trajectory_param.curvature_smoothing_num_ref_steer = 35;
    trajectory_param.enable_path_smoothing = true;
    trajectory_param.extend_trajectory_for_end_yaw_control = true;

    dummy_straight_trajectory.points.push_back(makePoint(0.0, 0.0, 1.0f));
    dummy_straight_trajectory.points.push_back(makePoint(1.0, 0.0, 1.0f));
    dummy_straight_trajectory.points.push_back(makePoint(2.0, 0.0, 1.0f));
    dummy_straight_trajectory.points.push_back(makePoint(3.0, 0.0, 1.0f));
    dummy_straight_trajectory.points.push_back(makePoint(4.0, 0.0, 1.0f));

    dummy_right_turn_trajectory.points.push_back(makePoint(-1.0, -1.0, 1.0f));
    dummy_right_turn_trajectory.points.push_back(makePoint(0.0, 0.0, 1.0f));
    dummy_right_turn_trajectory.points.push_back(makePoint(1.0, -1.0, 1.0f));
    dummy_right_turn_trajectory.points.push_back(makePoint(2.0, -2.0, 1.0f));

    neutral_steer.steering_tire_angle = 0.0;
    pose_zero.position.x = 0.0;
    pose_zero.position.y = 0.0;
  }

  void initializeMPC(mpc_lateral_controller::MPC & mpc)
  {
    mpc.m_param = param;
    mpc.m_steer_lim = steer_lim;
    mpc.m_steer_rate_lim_map_by_curvature.emplace_back(0.0, steer_rate_lim);
    mpc.m_steer_rate_lim_map_by_velocity.emplace_back(0.0, steer_rate_lim);
    mpc.m_ctrl_period = ctrl_period;
    mpc.m_use_steer_prediction = use_steer_prediction;

    mpc.initializeLowPassFilters(steering_lpf_cutoff_hz, error_deriv_lpf_cutoff_hz);
    mpc.initializeSteeringPredictor();

    // Init trajectory
    const auto current_kinematics =
      makeOdometry(dummy_straight_trajectory.points.front().pose, 0.0);
    mpc.setReferenceTrajectory(dummy_straight_trajectory, trajectory_param, current_kinematics);
  }

  void initializeRightTurnMPC(MPC & mpc)
  {
    mpc.setVehicleModel(
      std::make_shared<KinematicsBicycleModel>(wheelbase, steer_limit, steer_tau));
    mpc.setQPSolver(std::make_shared<QPSolverEigenLeastSquareLLT>());
    initializeMPC(mpc);
    const auto odom = makeOdometry(dummy_right_turn_trajectory.points.front().pose, 0.0);
    mpc.setReferenceTrajectory(dummy_right_turn_trajectory, trajectory_param, odom);
  }

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    initParam();
  }

  void TearDown() override { rclcpp::shutdown(); }
};  // class MPCTest

TEST_F(MPCTest, InputDelayHistoryFollowsTheRoundedSampleCount)
{
  MPC mpc;
  mpc.m_ctrl_period = ctrl_period;
  param.input_delay = 0.17;
  mpc.setParameters(param);
  ASSERT_EQ(mpc.m_input_buffer.size(), 6u);
  EXPECT_DOUBLE_EQ(mpc.m_param.input_delay, 6 * ctrl_period);

  const std::deque<double> history{0.01, 0.02, 0.03, 0.04, 0.05, 0.06};
  mpc.m_input_buffer = history;
  param.input_delay = 0.175;
  mpc.setParameters(param);
  EXPECT_EQ(mpc.m_input_buffer, history);

  param.input_delay = 3 * ctrl_period;
  mpc.setParameters(param);
  EXPECT_EQ(mpc.m_input_buffer, std::deque<double>({0.04, 0.05, 0.06}));

  param.input_delay = 5 * ctrl_period;
  mpc.setParameters(param);
  EXPECT_EQ(mpc.m_input_buffer, std::deque<double>({0.04, 0.04, 0.04, 0.05, 0.06}));

  param.input_delay = 0.0;
  mpc.setParameters(param);
  EXPECT_TRUE(mpc.m_input_buffer.empty());
}

TEST_F(MPCTest, RejectsInvalidDelayAndPeriodBeforeUpdatingHistory)
{
  MPC mpc;
  mpc.m_ctrl_period = ctrl_period;
  param.input_delay = 3 * ctrl_period;
  mpc.setParameters(param);

  for (const double delay :
       {-ctrl_period, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::max()}) {
    param.input_delay = delay;
    EXPECT_THROW(mpc.setParameters(param), std::invalid_argument);
  }
  param.input_delay = 0.0;
  mpc.m_ctrl_period = std::numeric_limits<double>::infinity();
  EXPECT_THROW(mpc.setParameters(param), std::invalid_argument);
  EXPECT_DOUBLE_EQ(mpc.m_param.input_delay, 3 * ctrl_period);
  EXPECT_EQ(mpc.m_input_buffer.size(), 3u);
}

/* cppcheck-suppress syntaxError */
TEST_F(MPCTest, InitializeAndCalculate)
{
  auto mpc = std::make_unique<MPC>();
  EXPECT_FALSE(mpc->hasVehicleModel());
  EXPECT_FALSE(mpc->hasQPSolver());

  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
    std::make_shared<KinematicsBicycleModel>(wheelbase, steer_limit, steer_tau);
  mpc->setVehicleModel(vehicle_model_ptr);
  ASSERT_TRUE(mpc->hasVehicleModel());

  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverEigenLeastSquareLLT>();
  mpc->setQPSolver(qpsolver_ptr);
  ASSERT_TRUE(mpc->hasQPSolver());

  // Init parameters and reference trajectory
  initializeMPC(*mpc);

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(mpc_result.result);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, InitializeAndCalculateRightTurn)
{
  auto mpc = std::make_unique<MPC>();
  EXPECT_FALSE(mpc->hasVehicleModel());
  EXPECT_FALSE(mpc->hasQPSolver());

  initializeRightTurnMPC(*mpc);
  ASSERT_TRUE(mpc->hasVehicleModel());
  ASSERT_TRUE(mpc->hasQPSolver());

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(mpc_result.result);
  EXPECT_LT(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_LT(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_LT(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_LT(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, EnablingDelayUsesTheLatestCommandFromZeroDelayOperation)
{
  MPC mpc{};
  initializeRightTurnMPC(mpc);
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto result = mpc.calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(result.result);
  ASSERT_LT(result.ctrl_cmd.steering_tire_angle, 0.0f);
  ASSERT_TRUE(mpc.m_input_buffer.empty());

  param.input_delay = 2 * ctrl_period;
  mpc.setParameters(param);
  EXPECT_EQ(mpc.m_input_buffer, std::deque<double>(2, result.ctrl_cmd.steering_tire_angle));
}

TEST_F(MPCTest, OsqpCalculate)
{
  auto mpc = std::make_unique<MPC>();
  initializeMPC(*mpc);
  const auto current_kinematics = makeOdometry(dummy_straight_trajectory.points.front().pose, 0.0);
  mpc->setReferenceTrajectory(dummy_straight_trajectory, trajectory_param, current_kinematics);

  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
    std::make_shared<KinematicsBicycleModel>(wheelbase, steer_limit, steer_tau);
  mpc->setVehicleModel(vehicle_model_ptr);
  ASSERT_TRUE(mpc->hasVehicleModel());

  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverOSQP>();
  mpc->setQPSolver(qpsolver_ptr);
  ASSERT_TRUE(mpc->hasQPSolver());

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  EXPECT_TRUE(mpc_result.result);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, OsqpCalculateRightTurn)
{
  auto mpc = std::make_unique<MPC>();
  initializeMPC(*mpc);
  const auto current_kinematics =
    makeOdometry(dummy_right_turn_trajectory.points.front().pose, 0.0);
  mpc->setReferenceTrajectory(dummy_right_turn_trajectory, trajectory_param, current_kinematics);

  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
    std::make_shared<KinematicsBicycleModel>(wheelbase, steer_limit, steer_tau);
  mpc->setVehicleModel(vehicle_model_ptr);
  ASSERT_TRUE(mpc->hasVehicleModel());

  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverOSQP>();
  mpc->setQPSolver(qpsolver_ptr);
  ASSERT_TRUE(mpc->hasQPSolver());

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(mpc_result.result);
  EXPECT_LT(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_LT(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_LT(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_LT(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, OsqpSteerRateLimitByCurvatureIsSymmetricInTurnDirection)
{
  // Mirror the right turn trajectory about the x-axis to get a left turn with the same shape.
  Trajectory dummy_left_turn_trajectory = dummy_right_turn_trajectory;
  for (auto & p : dummy_left_turn_trajectory.points) {
    p.pose.position.y = -p.pose.position.y;
  }

  // The curvature-based steer rate limit must depend on the curvature magnitude only. Use a map
  // that is very restrictive on straight sections and relaxed on curves, so that a sign error in
  // the curvature lookup would throttle one turn direction but not the other.
  const double straight_steer_rate_lim = 0.01;  // [rad/s]
  const auto create_mpc = [&](const Trajectory & trajectory) {
    auto mpc = std::make_unique<MPC>();
    initializeMPC(*mpc);
    mpc->m_steer_rate_lim_map_by_curvature = {
      {0.0, straight_steer_rate_lim}, {0.1, steer_rate_lim}};
    const auto current_kinematics = makeOdometry(trajectory.points.front().pose, 0.0);
    mpc->setReferenceTrajectory(trajectory, trajectory_param, current_kinematics);

    std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
      std::make_shared<KinematicsBicycleModel>(wheelbase, steer_limit, steer_tau);
    mpc->setVehicleModel(vehicle_model_ptr);

    std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverOSQP>();
    mpc->setQPSolver(qpsolver_ptr);
    return mpc;
  };

  const auto right_turn_mpc = create_mpc(dummy_right_turn_trajectory);
  ASSERT_TRUE(right_turn_mpc->hasVehicleModel());
  ASSERT_TRUE(right_turn_mpc->hasQPSolver());
  const auto left_turn_mpc = create_mpc(dummy_left_turn_trajectory);
  ASSERT_TRUE(left_turn_mpc->hasVehicleModel());
  ASSERT_TRUE(left_turn_mpc->hasQPSolver());

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto right_turn_result =
    right_turn_mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(right_turn_result.result);
  const auto left_turn_result = left_turn_mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(left_turn_result.result);

  const float right_turn_steer = right_turn_result.ctrl_cmd.steering_tire_angle;
  const float left_turn_steer = left_turn_result.ctrl_cmd.steering_tire_angle;

  // Both turns are on a curve, so neither of them may be throttled by the straight-section limit.
  EXPECT_LT(right_turn_steer, -static_cast<float>(straight_steer_rate_lim * ctrl_period));
  EXPECT_GT(left_turn_steer, static_cast<float>(straight_steer_rate_lim * ctrl_period));
  EXPECT_NEAR(left_turn_steer, -right_turn_steer, 1.0e-3f);
}

TEST_F(MPCTest, KinematicsNoDelayCalculate)
{
  auto mpc = std::make_unique<MPC>();
  initializeMPC(*mpc);

  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
    std::make_shared<KinematicsBicycleModelNoDelay>(wheelbase, steer_limit);
  mpc->setVehicleModel(vehicle_model_ptr);
  ASSERT_TRUE(mpc->hasVehicleModel());

  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverEigenLeastSquareLLT>();
  mpc->setQPSolver(qpsolver_ptr);
  ASSERT_TRUE(mpc->hasQPSolver());

  // Init filters
  mpc->initializeLowPassFilters(steering_lpf_cutoff_hz, error_deriv_lpf_cutoff_hz);
  // Init trajectory
  const auto current_kinematics = makeOdometry(dummy_straight_trajectory.points.front().pose, 0.0);
  mpc->setReferenceTrajectory(dummy_straight_trajectory, trajectory_param, current_kinematics);
  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(mpc_result.result);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, KinematicsNoDelayCalculateRightTurn)
{
  auto mpc = std::make_unique<MPC>();
  initializeMPC(*mpc);
  const auto current_kinematics =
    makeOdometry(dummy_right_turn_trajectory.points.front().pose, 0.0);
  mpc->setReferenceTrajectory(dummy_right_turn_trajectory, trajectory_param, current_kinematics);

  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
    std::make_shared<KinematicsBicycleModelNoDelay>(wheelbase, steer_limit);
  mpc->setVehicleModel(vehicle_model_ptr);
  ASSERT_TRUE(mpc->hasVehicleModel());

  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverEigenLeastSquareLLT>();
  mpc->setQPSolver(qpsolver_ptr);
  ASSERT_TRUE(mpc->hasQPSolver());

  // Init filters
  mpc->initializeLowPassFilters(steering_lpf_cutoff_hz, error_deriv_lpf_cutoff_hz);

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(mpc_result.result);
  EXPECT_LT(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_LT(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_LT(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_LT(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, DynamicCalculate)
{
  auto mpc = std::make_unique<MPC>();
  initializeMPC(*mpc);

  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr = std::make_shared<DynamicsBicycleModel>(
    wheelbase, mass_fl, mass_fr, mass_rl, mass_rr, cf, cr, no_log);
  mpc->setVehicleModel(vehicle_model_ptr);
  ASSERT_TRUE(mpc->hasVehicleModel());

  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverEigenLeastSquareLLT>();
  mpc->setQPSolver(qpsolver_ptr);
  ASSERT_TRUE(mpc->hasQPSolver());

  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);
  const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
  ASSERT_TRUE(mpc_result.result);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
  EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
}

TEST_F(MPCTest, MultiSolveWithBuffer)
{
  auto mpc = std::make_unique<MPC>();
  std::shared_ptr<VehicleModelInterface> vehicle_model_ptr =
    std::make_shared<KinematicsBicycleModel>(wheelbase, steer_limit, steer_tau);
  mpc->setVehicleModel(vehicle_model_ptr);
  std::shared_ptr<QPSolverInterface> qpsolver_ptr = std::make_shared<QPSolverEigenLeastSquareLLT>();
  mpc->setQPSolver(qpsolver_ptr);

  // Init parameters and reference trajectory
  initializeMPC(*mpc);

  mpc->m_input_buffer = {0.0, 0.0, 0.0};
  // Calculate MPC
  const auto odom = makeOdometry(pose_zero, default_velocity);

  {
    const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
    ASSERT_TRUE(mpc_result.result);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
    EXPECT_EQ(mpc->m_input_buffer.size(), size_t(3));
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
  }
  {
    const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
    ASSERT_TRUE(mpc_result.result);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
    EXPECT_EQ(mpc->m_input_buffer.size(), size_t(3));
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
  }
  {
    const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
    ASSERT_TRUE(mpc_result.result);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
    EXPECT_EQ(mpc->m_input_buffer.size(), size_t(3));
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
  }
  {
    const auto mpc_result = mpc->calculateMPC(neutral_steer, odom, odom.header.stamp);
    ASSERT_TRUE(mpc_result.result);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd.steering_tire_rotation_rate, 0.0f);
    EXPECT_EQ(mpc->m_input_buffer.size(), size_t(3));
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.size(), param.prediction_horizon);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_angle, 0.0f);
    EXPECT_EQ(mpc_result.ctrl_cmd_horizon.controls.front().steering_tire_rotation_rate, 0.0f);
  }
}
}  // namespace autoware::motion::control::mpc_lateral_controller
