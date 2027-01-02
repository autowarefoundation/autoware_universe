// Copyright 2025 Tier IV, Inc.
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

#include "planning_evaluator_fixture.hpp"

#include <vector>

TEST_F(EvalTest, TestCurvature)
{
  setTargetMetric(planning_diagnostics::Metric::curvature);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 1.0}, {2.0, 0.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), -1.0);
  t = makeTrajectory({{0.0, 0.0}, {2.0, -2.0}, {4.0, 0.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.5);
}

TEST_F(EvalTest, TestPointInterval)
{
  setTargetMetric(planning_diagnostics::Metric::point_interval);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}, {0.0, 2.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 1.0);
  // double the average interval
  TrajectoryPoint p;
  p.pose.position.x = 0.0;
  p.pose.position.y = 6.0;
  t.points.push_back(p);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 2.0);
}

TEST_F(EvalTest, TestRelativeAngle)
{
  setTargetMetric(planning_diagnostics::Metric::relative_angle);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}, {1.0, 1.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), -M_PI_4);
  // add an angle of PI/4 to bring the average to 0
  TrajectoryPoint p;
  p.pose.position.x = 1.0;
  p.pose.position.y = 2.0;
  t.points.push_back(p);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
}

TEST_F(EvalTest, TestResampledRelativeAngle)
{
  setTargetMetric(planning_diagnostics::Metric::resampled_relative_angle);
  Trajectory t = makeTrajectory({{0.0, 0.0, 0.0}, {vehicle_info_.vehicle_length_m, 0.0, 0.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
  t = makeTrajectory(
    {{0.0, 0.0, 0.0}, {vehicle_info_.vehicle_length_m, vehicle_info_.vehicle_length_m, M_PI_4}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), M_PI_4);
}

TEST_F(EvalTest, TestLength)
{
  setTargetMetric(planning_diagnostics::Metric::length);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}, {0.0, 2.0}, {0.0, 3.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 3.0);
  TrajectoryPoint p;
  p.pose.position.x = 3.0;
  p.pose.position.y = 3.0;
  t.points.push_back(p);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 6.0);
}

TEST_F(EvalTest, TestVelocity)
{
  setTargetMetric(planning_diagnostics::Metric::velocity);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}, {0.0, 2.0}, {0.0, 3.0}});
  for (TrajectoryPoint & p : t.points) {
    p.longitudinal_velocity_mps = 1.0;
  }
}

TEST_F(EvalTest, TestDuration)
{
  setTargetMetric(planning_diagnostics::Metric::duration);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}, {0.0, 2.0}, {0.0, 3.0}});
  for (TrajectoryPoint & p : t.points) {
    p.longitudinal_velocity_mps = 1.0;
  }
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 3.0);
  for (TrajectoryPoint & p : t.points) {
    p.longitudinal_velocity_mps = 3.0;
  }
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 1.0);
}

TEST_F(EvalTest, TestAcceleration)
{
  setTargetMetric(planning_diagnostics::Metric::acceleration);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}});
  t.points[0].acceleration_mps2 = 1.0;
  t.points[1].acceleration_mps2 = 1.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 1.0);
  t.points[0].acceleration_mps2 = -1.0;
  t.points[1].acceleration_mps2 = -1.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), -1.0);
  t.points[0].acceleration_mps2 = 0.0;
  t.points[1].acceleration_mps2 = 1.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.5);
}

TEST_F(EvalTest, TestJerk)
{
  setTargetMetric(planning_diagnostics::Metric::jerk);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {0.0, 1.0}});
  t.points[0].longitudinal_velocity_mps = 1.0;
  t.points[0].acceleration_mps2 = 1.0;
  t.points[1].longitudinal_velocity_mps = 2.0;
  t.points[1].acceleration_mps2 = 1.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
  t.points[0].longitudinal_velocity_mps = 1.0;
  t.points[0].acceleration_mps2 = 1.0;
  t.points[1].longitudinal_velocity_mps = 1.0;
  t.points[1].acceleration_mps2 = 0.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), -1.0);
}

TEST_F(EvalTest, TestLateralDeviation)
{
  setTargetMetric(planning_diagnostics::Metric::lateral_deviation);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  publishReferenceTrajectory(t);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
  Trajectory t2 = makeTrajectory({{0.0, 1.0}, {1.0, 1.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), 1.0);
}

TEST_F(EvalTest, TestYawDeviation)
{
  auto setYaw = [](geometry_msgs::msg::Quaternion & msg, const double yaw_rad) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_rad);
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
  };
  setTargetMetric(planning_diagnostics::Metric::yaw_deviation);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  for (auto & p : t.points) {
    setYaw(p.pose.orientation, M_PI);
  }
  publishReferenceTrajectory(t);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
  Trajectory t2 = t;
  for (auto & p : t2.points) {
    setYaw(p.pose.orientation, 0.0);
  }
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), -M_PI);
  for (auto & p : t2.points) {
    setYaw(p.pose.orientation, -M_PI);
  }
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), 0.0);
}

TEST_F(EvalTest, TestVelocityDeviation)
{
  setTargetMetric(planning_diagnostics::Metric::velocity_deviation);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}});
  for (auto & p : t.points) {
    p.longitudinal_velocity_mps = 0.0;
  }
  publishReferenceTrajectory(t);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
  for (auto & p : t.points) {
    p.longitudinal_velocity_mps = 1.0;
  }
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 1.0);
}

TEST_F(EvalTest, TestStability)
{
  setTargetMetric(planning_diagnostics::Metric::stability);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}, {3.0, 3.0}});
  publishTrajectory(t);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);
  t.points.back().pose.position.x = 0.0;
  t.points.back().pose.position.y = 0.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);

  Trajectory t2 = makeTrajectory({{0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}, {3.0, 3.0}});
  publishTrajectory(t2);
  t2.points.back().pose.position.x = 4.0;
  t2.points.back().pose.position.y = 3.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), 1.0 / 4);
}

TEST_F(EvalTest, TestFrechet)
{
  setTargetMetric(planning_diagnostics::Metric::stability_frechet);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}, {3.0, 3.0}});
  publishTrajectory(t);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), 0.0);

  // variation in the last point: simple distance from previous last point
  t.points.back().pose.position.x = 0.0;
  t.points.back().pose.position.y = 0.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t), std::sqrt(18.0));
  Trajectory t2 = makeTrajectory({{0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}, {3.0, 3.0}});
  publishTrajectory(t2);
  t2.points.back().pose.position.x = 4.0;
  t2.points.back().pose.position.y = 3.0;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), 1.0);

  // variations in the middle points: cannot go back to previous points that minimize the distance
  t2.points[2].pose.position.x = 0.5;
  t2.points[2].pose.position.y = 0.5;
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), std::sqrt(2 * (1.5 * 1.5)));
}

TEST_F(EvalTest, TestLateralDistanceToSinglePointTrajectory)
{
  const Trajectory single_point = makeTrajectory({{0.0, 0.0}});
  const Trajectory target = makeTrajectory({{3.0, 4.0}});

  // no segment exists, so the distance is the distance to the single point
  const auto stat = planning_diagnostics::metrics::calcLateralDistance(single_point, target);
  EXPECT_EQ(stat.count(), 1U);
  EXPECT_DOUBLE_EQ(stat.mean(), 5.0);
}

TEST_F(EvalTest, TestLateralDistanceToOverlappingPoints)
{
  const Trajectory overlapping = makeTrajectory({{0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}});
  const Trajectory target = makeTrajectory({{3.0, 4.0}});

  // all segments have zero length, so the distance is the distance to the point
  const auto stat = planning_diagnostics::metrics::calcLateralDistance(overlapping, target);
  EXPECT_EQ(stat.count(), 1U);
  EXPECT_DOUBLE_EQ(stat.mean(), 5.0);
}

TEST_F(EvalTest, TestLocalLateralDisplacementSkipsSinglePointTrajectory)
{
  const Trajectory single_point = makeTrajectory({{0.0, 0.0}});
  const Trajectory valid = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  const Pose ego_pose;

  // a single point has no direction, so no lateral offset exists and no value is added
  EXPECT_EQ(
    planning_diagnostics::metrics::calcLocalLateralTrajectoryDisplacement(
      single_point, valid, ego_pose)
      .count(),
    0U);
  EXPECT_EQ(
    planning_diagnostics::metrics::calcLocalLateralTrajectoryDisplacement(
      valid, single_point, ego_pose)
      .count(),
    0U);
}

TEST_F(EvalTest, TestLookaheadLateralDisplacementSkipsSinglePointTrajectory)
{
  const Trajectory valid = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  const Trajectory single_point = makeTrajectory({{0.0, 0.0}});
  const Odometry stopped_ego;
  constexpr double evaluation_time_s = 5.0;

  // ego is stopped, so the evaluation length is 0 and the function does not return early;
  // the current trajectory is a single point, so no lateral offset exists and no value is added
  EXPECT_EQ(
    planning_diagnostics::metrics::calcLookaheadLateralTrajectoryDisplacement(
      valid, single_point, stopped_ego, evaluation_time_s)
      .count(),
    0U);
}

TEST_F(EvalTest, TestStabilityAfterSinglePointTrajectory)
{
  setTargetMetric(planning_diagnostics::Metric::stability);
  const Trajectory valid = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  const Trajectory single_point = makeTrajectory({{0.0, 0.0}});
  publishTrajectory(valid);
  publishTrajectory(single_point);
  publishTrajectory(single_point);

  // previous = the 1-point trajectory: distances from (0,0), (1,0), (2,0) to (0,0)
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(valid), (0.0 + 1.0 + 2.0) / 3.0);
}

TEST_F(EvalTest, TestModifiedGoalLongitudinalDeviation)
{
  setTargetMetric(planning_diagnostics::Metric::modified_goal_longitudinal_deviation);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(1.0, 0.0, 0.0), 1.0, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(1.0, 0.0, M_PI_2), 0.0, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(0.0, 1.0, 0.0), 0.0, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(0.0, 1.0, M_PI_2), 1.0, epsilon);
}

TEST_F(EvalTest, TestModifiedGoalLateralDeviation)
{
  setTargetMetric(planning_diagnostics::Metric::modified_goal_lateral_deviation);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(1.0, 0.0, 0.0), 0.0, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(1.0, 0.0, M_PI_2), 1.0, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(0.0, 1.0, 0.0), 1.0, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(0.0, 1.0, M_PI_2), 0.0, epsilon);
}

TEST_F(EvalTest, TestModifiedGoalYawDeviation)
{
  setTargetMetric(planning_diagnostics::Metric::modified_goal_yaw_deviation);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(0.0, 0.0, M_PI_2), M_PI_2, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(1.0, 1.0, -M_PI_2), M_PI_2, epsilon);
  EXPECT_NEAR(publishModifiedGoalAndGetMetric(1.0, 1.0, -M_PI_4), M_PI_4, epsilon);
}

TEST_F(EvalTest, TestStopDecisionDistance)
{
  setTargetMetric(
    planning_diagnostics::Metric::stop_decision,
    "/" + stop_decision_module_name + "/distance_to_stop");
  metric_updated_ = false;
  publishEgoPose(0.0, 0.0, 0.0, 2.0, 0.0);
  publishStopPlanningFactor(10.0, 10.0, 0.0);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 10.0);
}

TEST_F(EvalTest, TestStopDecisionDuration)
{
  setTargetMetric(
    planning_diagnostics::Metric::stop_decision,
    "/" + stop_decision_module_name + "/keep_duration");
  metric_updated_ = false;
  publishEgoPose(0.0, 0.0, 0.0, 2.0, 0.0);
  publishStopPlanningFactor(10.0, 10.0, 0.0, 500);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_NEAR(metric_value_, 0.1, 0.1);

  metric_updated_ = false;
  publishStopPlanningFactor(100.0, 100.0, 0.0, 500);
  publishStopPlanningFactor(100.0, 100.0, 0.0);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_NEAR(metric_value_, 0.5, 0.1);
}

TEST_F(EvalTest, TestStopDecisionChange)
{
  setTargetMetric(
    planning_diagnostics::Metric::stop_decision,
    "/" + stop_decision_module_name + "/keep_duration");
  metric_updated_ = false;
  publishEgoPose(0.0, 0.0, 0.0, 2.0, 0.0);
  publishStopPlanningFactor(5.0, 5.0, 0.0, 200);
  publishStopPlanningFactor(100.0, 100.0, 0.0, 200);
  publishStopPlanningFactor(5.0, 5.0, 0.0, 1000);
  publishStopPlanningFactor(5.0, 5.0, 0.0);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_NEAR(metric_value_, 1.0, 0.1);
}

TEST_F(EvalTest, TestAbnormalStopDecisionDistance)
{
  setTargetMetric(
    planning_diagnostics::Metric::stop_decision,
    "/" + stop_decision_module_name + "/distance_to_stop");
  metric_updated_ = false;
  publishEgoPose(0.0, 0.0, 0.0, 10.0, 0.0);
  publishStopPlanningFactor(5.0, 5.0, 0.0);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 5.0);
}

TEST_F(EvalTest, TestAbnormalStopDecisionDuration)
{
  setTargetMetric(
    planning_diagnostics::Metric::stop_decision,
    "/" + stop_decision_module_name + "/keep_duration");
  metric_updated_ = false;
  publishEgoPose(0.0, 0.0, 0.0, 10.0, 0.0);
  publishStopPlanningFactor(15.0, 15.0, 0.0, 500);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_NEAR(metric_value_, 0.1, 0.1);

  metric_updated_ = false;
  publishStopPlanningFactor(5.0, 5.0, 0.0, 1000);
  publishStopPlanningFactor(5.0, 5.0, 0.0);
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_NEAR(metric_value_, 1.0, 0.1);
}

TEST_F(EvalTest, TestBlinkerChangeCount)
{
  setTargetMetric(planning_diagnostics::Metric::blinker_change_count, "/count_in_duration");
  metric_updated_ = false;
  publishTurnIndicatorsReport(false, false);  // no blinker
  publishTurnIndicatorsReport(true, true);    // left blinker
  publishTurnIndicatorsReport(true, true);    // keep left blinker
  publishTurnIndicatorsReport(true, true);    // keep left blinker
  publishTurnIndicatorsReport(false, false);  // no blinker
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 1.0);

  metric_updated_ = false;
  publishTurnIndicatorsReport(false, false);  // no blinker
  publishTurnIndicatorsReport(true, true);    // left blinker
  publishTurnIndicatorsReport(true, true);    // left blinker
  publishTurnIndicatorsReport(true, false);   // right blinker
  publishTurnIndicatorsReport(true, true);    // left blinker
  publishTurnIndicatorsReport(true, false);   // right blinker
  publishTurnIndicatorsReport(true, false);   // right blinker
  publishTurnIndicatorsReport(false, false);  // no blinker
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 5.0);
}

TEST_F(EvalTest, TestBlinkerChangeCountTimeOut)
{
  setTargetMetric(planning_diagnostics::Metric::blinker_change_count, "/count_in_duration");
  metric_updated_ = false;
  publishTurnIndicatorsReport(false, false);  // no blinker
  publishTurnIndicatorsReport(true, true);    // left blinker
  publishTurnIndicatorsReport(false, false);  // no blinker
  publishTurnIndicatorsReport(true, false);   // right blinker

  rclcpp::sleep_for(std::chrono::milliseconds(10000));  // wait for 10 seconds to time out
  publishTurnIndicatorsReport(false, false);            // no blinker
  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 0.0);
}

TEST_F(EvalTest, TestSteeringChangeCount)
{
  setTargetMetric(planning_diagnostics::Metric::steer_change_count, "/count_in_duration");
  metric_updated_ = false;
  publishSteeringAngle(0.0, 100);   // init
  publishSteeringAngle(0.0, 100);   // steer_rate around 0
  publishSteeringAngle(0.05, 100);  // steer_rate positive
  publishSteeringAngle(0.10, 100);  // steer_rate positive
  publishSteeringAngle(0.10, 100);  // steer_rate around 0
  publishSteeringAngle(0.05, 100);  // steer_rate negative
  publishSteeringAngle(0.0, 100);   // steer_rate negative
  publishSteeringAngle(0.0, 100);   // steer_rate around 0

  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 2.0);
}

TEST_F(EvalTest, TestSteeringChangeCountTimeOut)
{
  setTargetMetric(planning_diagnostics::Metric::steer_change_count, "/count_in_duration");
  metric_updated_ = false;
  publishSteeringAngle(0.0, 100);   // init
  publishSteeringAngle(0.0, 100);   // steer_rate around 0
  publishSteeringAngle(0.05, 100);  // steer_rate positive
  publishSteeringAngle(0.0, 100);   // steer_rate negative

  rclcpp::sleep_for(std::chrono::milliseconds(10000));  // wait for 10 seconds to time out
  publishSteeringAngle(0.0, 100);                       // steer_rate around 0
  publishSteeringAngle(0.05, 100);                      // steer_rate positive
  publishSteeringAngle(0.05, 100);                      // steer_rate around 0

  while (!metric_updated_) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  EXPECT_DOUBLE_EQ(metric_value_, 1.0);
}

TEST_F(EvalTest, TestTrajectoryValidationNoReaggregationWithoutNewMessage)
{
  using autoware_trajectory_validator::msg::MetricReport;
  using autoware_trajectory_validator::msg::RiskLevel;
  using autoware_trajectory_validator::msg::ValidationReport;
  using autoware_trajectory_validator::msg::ValidationReportArray;

  auto validation_pub = rclcpp::create_publisher<ValidationReportArray>(
    dummy_node, "/planning_evaluator/input/validation_reports", 1);

  std::vector<MetricArrayMsg> received_msgs;
  auto sub = rclcpp::create_subscription<MetricArrayMsg>(
    dummy_node, "/planning_evaluator/metrics", 10,
    [&received_msgs](const MetricArrayMsg::ConstSharedPtr msg) { received_msgs.push_back(*msg); });

  ValidationReportArray msg;
  ValidationReport report;
  report.generator_name = "test_generator";
  report.trajectory_stamp = rclcpp::Time(1, 0);
  report.risk.level = RiskLevel::SAFE;

  MetricReport metric_row;
  metric_row.validator_name = "test_validator";
  metric_row.metric_name = "test_metric";
  metric_row.risk.level = RiskLevel::SAFE;
  metric_row.metric_value = 1.5;
  report.metrics.push_back(metric_row);
  msg.reports.push_back(report);

  validation_pub->publish(msg);

  // Spin across multiple timer cycles (timer period is 100ms) without publishing new reports
  for (int i = 0; i < 5; ++i) {
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(110));
  }

  size_t value_msg_count = 0;
  for (const auto & metric_array : received_msgs) {
    for (const auto & m : metric_array.metric_array) {
      if (m.name == "trajectory_validation/test_generator/test_validator/test_metric/value") {
        ++value_msg_count;
        EXPECT_DOUBLE_EQ(std::stod(m.value), 1.5);
      }
    }
  }
  EXPECT_EQ(value_msg_count, 1u);
}

TEST_F(EvalTest, TestTrajectoryValidationSafeToErrorToSafe)
{
  using autoware_trajectory_validator::msg::MetricReport;
  using autoware_trajectory_validator::msg::RiskLevel;
  using autoware_trajectory_validator::msg::ValidationReport;
  using autoware_trajectory_validator::msg::ValidationReportArray;

  auto validation_pub = rclcpp::create_publisher<ValidationReportArray>(
    dummy_node, "/planning_evaluator/input/validation_reports", 1);

  std::vector<std::pair<double, uint64_t>> observed_states;
  auto sub = rclcpp::create_subscription<MetricArrayMsg>(
    dummy_node, "/planning_evaluator/metrics", 10,
    [&observed_states](const MetricArrayMsg::ConstSharedPtr msg) {
      double duration = -1.0;
      uint64_t count = 0;
      bool has_duration = false;
      bool has_count = false;
      for (const auto & m : msg->metric_array) {
        if (m.name == "trajectory_validation/test_generator/error_duration") {
          duration = std::stod(m.value);
          has_duration = true;
        } else if (m.name == "trajectory_validation/test_generator/error_count") {
          count = std::stoull(m.value);
          has_count = true;
        }
      }
      if (has_duration && has_count) {
        observed_states.emplace_back(duration, count);
      }
    });

  auto publish_report = [&](int32_t sec, uint32_t nanosec, uint8_t level) {
    ValidationReportArray msg;
    ValidationReport report;
    report.generator_name = "test_generator";
    report.trajectory_stamp = rclcpp::Time(sec, nanosec);
    report.risk.level = level;
    msg.reports.push_back(report);
    validation_pub->publish(msg);

    const size_t prev_size = observed_states.size();
    for (int i = 0; i < 10 && observed_states.size() == prev_size; ++i) {
      spinSome();
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
  };

  // 1. SAFE at t = 1.0s -> error_duration = 0.0, error_count = 0
  publish_report(1, 0, RiskLevel::SAFE);
  ASSERT_EQ(observed_states.size(), 1u);
  EXPECT_DOUBLE_EQ(observed_states.back().first, 0.0);
  EXPECT_EQ(observed_states.back().second, 0u);

  // 2. HIGH_CAUTION at t = 1.2s -> initial_span_duration_s (0.1s), error_count = 1
  publish_report(1, 200000000, RiskLevel::HIGH_CAUTION);
  ASSERT_EQ(observed_states.size(), 2u);
  EXPECT_NEAR(observed_states.back().first, 0.1, epsilon);
  EXPECT_EQ(observed_states.back().second, 1u);

  // 3. HIGH_CAUTION at t = 1.4s -> 0.1 + 0.2 = 0.3s, error_count = 1
  publish_report(1, 400000000, RiskLevel::HIGH_CAUTION);
  ASSERT_EQ(observed_states.size(), 3u);
  EXPECT_NEAR(observed_states.back().first, 0.3, epsilon);
  EXPECT_EQ(observed_states.back().second, 1u);

  // 4. SAFE at t = 1.6s -> current_error_duration_s resets to 0.0, error_count remains 1
  publish_report(1, 600000000, RiskLevel::SAFE);
  ASSERT_EQ(observed_states.size(), 4u);
  EXPECT_DOUBLE_EQ(observed_states.back().first, 0.0);
  EXPECT_EQ(observed_states.back().second, 1u);
}
