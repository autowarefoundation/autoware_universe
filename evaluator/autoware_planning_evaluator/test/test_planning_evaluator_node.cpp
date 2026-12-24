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

#include "gtest/gtest.h"
#include "obstacle_test_utils.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include <autoware/planning_evaluator/metrics/deviation_metrics.hpp>
#include <autoware/planning_evaluator/metrics/stability_metrics.hpp>
#include <autoware/planning_evaluator/metrics_accumulator.hpp>
#include <autoware/planning_evaluator/planning_evaluator_node.hpp>
#include <autoware/planning_factor_interface/planning_factor_interface.hpp>
#include <autoware_trajectory_validator/msg/metric_report.hpp>
#include <autoware_trajectory_validator/msg/risk_level.hpp>
#include <autoware_trajectory_validator/msg/validation_report.hpp>
#include <autoware_trajectory_validator/msg/validation_report_array.hpp>
#include <autoware_utils_system/get_package_share_path.hpp>

#include "autoware_perception_msgs/msg/predicted_objects.hpp"
#include "autoware_planning_msgs/msg/trajectory.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <tier4_metric_msgs/msg/metric_array.hpp>

#include "boost/lexical_cast.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using EvalNode = planning_diagnostics::PlanningEvaluatorNode;
using Trajectory = autoware_planning_msgs::msg::Trajectory;
using TrajectoryPoint = autoware_planning_msgs::msg::TrajectoryPoint;
using Objects = autoware_perception_msgs::msg::PredictedObjects;
using autoware_planning_msgs::msg::PoseWithUuidStamped;
using MetricArrayMsg = tier4_metric_msgs::msg::MetricArray;
using autoware_internal_planning_msgs::msg::PlanningFactor;
using autoware_internal_planning_msgs::msg::PlanningFactorArray;
using autoware_internal_planning_msgs::msg::SafetyFactorArray;
using autoware_vehicle_msgs::msg::SteeringReport;
using autoware_vehicle_msgs::msg::TurnIndicatorsReport;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::Odometry;

constexpr double epsilon = 1e-6;

class EvalTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();

    const auto share_dir =
      autoware_utils_system::get_package_share_path("autoware_planning_evaluator").string();
    const auto autoware_test_utils_dir =
      autoware_utils_system::get_package_share_path("autoware_test_utils").string();
    options_.arguments(
      {"--ros-args", "-p", "output_metrics:=true", "--params-file",
       share_dir + "/config/planning_evaluator.param.yaml", "--params-file",
       autoware_test_utils_dir + "/config/test_common.param.yaml", "--params-file",
       autoware_test_utils_dir + "/config/test_vehicle_info.param.yaml"});

    dummy_node = std::make_shared<rclcpp::Node>("planning_evaluator_test_node");
    eval_node = std::make_shared<EvalNode>(options_);
    // Enable all logging in the node
    auto ret = rcutils_logging_set_logger_level(
      dummy_node->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
    if (ret != RCUTILS_RET_OK) {
      std::cerr << "Failed to set logging severity to DEBUG\n";
    }
    ret = rcutils_logging_set_logger_level(
      eval_node->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
    if (ret != RCUTILS_RET_OK) {
      std::cerr << "Failed to set logging severity to DEBUG\n";
    }

    traj_pub_ =
      rclcpp::create_publisher<Trajectory>(dummy_node, "/planning_evaluator/input/trajectory", 1);
    ref_traj_pub_ = rclcpp::create_publisher<Trajectory>(
      dummy_node, "/planning_evaluator/input/reference_trajectory", 1);
    objects_pub_ =
      rclcpp::create_publisher<Objects>(dummy_node, "/planning_evaluator/input/objects", 1);
    odom_pub_ =
      rclcpp::create_publisher<Odometry>(dummy_node, "/planning_evaluator/input/odometry", 1);
    modified_goal_pub_ = rclcpp::create_publisher<PoseWithUuidStamped>(
      dummy_node, "/planning_evaluator/input/modified_goal", 1);
    blinker_pub_ = rclcpp::create_publisher<TurnIndicatorsReport>(
      dummy_node, "/planning_evaluator/input/turn_indicators_status", 1);
    steering_pub_ = rclcpp::create_publisher<SteeringReport>(
      dummy_node, "/planning_evaluator/input/steering_status", 1);
    planning_factor_interface_ =
      std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(
        dummy_node.get(), stop_decision_module_name);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(dummy_node);
    vehicle_info_ = autoware::vehicle_info_utils::VehicleInfoUtils(*eval_node).getVehicleInfo();
    publishEgoPose(0.0, 0.0, 0.0, 0.0, 0.0);
  }

  ~EvalTest() override
  {
    executor_.reset();
    rclcpp::shutdown();
  }

  void setTargetMetric(planning_diagnostics::Metric metric, const std::string & postfix = "/mean")
  {
    const auto metric_str = planning_diagnostics::metric_to_str.at(metric);
    const auto is_target_metric = [metric_str, postfix](const auto & metric) {
      return metric.name == metric_str + postfix;
    };
    metric_sub_ = rclcpp::create_subscription<MetricArrayMsg>(
      dummy_node, "/planning_evaluator/metrics", 1,
      [this, is_target_metric](const MetricArrayMsg::ConstSharedPtr msg) {
        const auto it =
          std::find_if(msg->metric_array.begin(), msg->metric_array.end(), is_target_metric);
        if (it != msg->metric_array.end()) {
          latest_metrics_ = msg;
          metric_value_ = boost::lexical_cast<double>(it->value);
          metric_updated_ = true;
        }
      });
  }
  Trajectory makeTrajectory(const std::vector<std::pair<double, double>> & traj)
  {
    Trajectory t;
    t.header.frame_id = "map";
    TrajectoryPoint p;
    for (const std::pair<double, double> & point : traj) {
      p.pose.position.x = point.first;
      p.pose.position.y = point.second;
      t.points.push_back(p);
    }
    return t;
  }

  Trajectory makeTrajectory(const std::vector<std::tuple<double, double, double>> & traj)
  {
    Trajectory t;
    t.header.frame_id = "map";
    TrajectoryPoint p;
    for (const std::tuple<double, double, double> & point : traj) {
      p.pose.position.x = std::get<0>(point);
      p.pose.position.y = std::get<1>(point);
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, std::get<2>(point));
      p.pose.orientation.x = q.x();
      p.pose.orientation.y = q.y();
      p.pose.orientation.z = q.z();
      p.pose.orientation.w = q.w();
      t.points.push_back(p);
    }
    return t;
  }

  Trajectory makeStraightTrajectory(const double speed)
  {
    Trajectory traj;
    traj.header.frame_id = "map";
    for (int i = 0; i <= 120; ++i) {
      TrajectoryPoint p;
      p.pose.position.x = speed * 0.05 * i;
      p.pose.orientation.w = 1.0;
      p.longitudinal_velocity_mps = speed;
      traj.points.push_back(p);
    }
    return traj;
  }

  void spinSome()
  {
    executor_->spin_node_some(eval_node->get_node_base_interface());
    executor_->spin_node_some(dummy_node);
  }

  void publishTrajectory(const Trajectory & traj)
  {
    traj_pub_->publish(traj);
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  void publishReferenceTrajectory(const Trajectory & traj)
  {
    ref_traj_pub_->publish(traj);
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  void publishObjects(const Objects & obj)
  {
    objects_pub_->publish(obj);
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  double publishTrajectoryAndGetMetric(const Trajectory & traj)
  {
    metric_updated_ = false;
    traj_pub_->publish(traj);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!metric_updated_) {
      if (std::chrono::steady_clock::now() >= deadline) {
        ADD_FAILURE() << "Timed out waiting for the requested trajectory metric";
        return std::numeric_limits<double>::quiet_NaN();
      }
      spinSome();
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    return metric_value_;
  }

  double publishModifiedGoalAndGetMetric(const double x, const double y, const double yaw)
  {
    metric_updated_ = false;

    PoseWithUuidStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = dummy_node->now();
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    goal.pose.orientation.x = q.x();
    goal.pose.orientation.y = q.y();
    goal.pose.orientation.z = q.z();
    goal.pose.orientation.w = q.w();
    modified_goal_pub_->publish(goal);

    while (!metric_updated_) {
      spinSome();
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    return metric_value_;
  }

  void publishEgoPose(
    const double x, const double y, const double yaw, const double x_vel, const double y_vel)
  {
    Odometry odom;
    odom.header.frame_id = "map";
    odom.header.stamp = dummy_node->now();
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();

    odom.twist.twist.linear.x = x_vel;
    odom.twist.twist.linear.y = y_vel;

    odom_pub_->publish(odom);
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  void publishStopPlanningFactor(
    const double distance, const double stop_point_x, const double stop_point_y,
    const size_t sleep_time = 100)
  {
    Pose stop_point = Pose();
    stop_point.position.x = stop_point_x;
    stop_point.position.y = stop_point_y;

    planning_factor_interface_->add(
      distance, stop_point, PlanningFactor::STOP, SafetyFactorArray({}));
    planning_factor_interface_->publish();

    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(sleep_time));
  }

  void publishTurnIndicatorsReport(bool enable, bool is_left, const size_t sleep_time = 100)
  {
    TurnIndicatorsReport msg;
    msg.stamp = dummy_node->now();
    msg.report =
      enable ? (is_left ? TurnIndicatorsReport::ENABLE_LEFT : TurnIndicatorsReport::ENABLE_RIGHT)
             : TurnIndicatorsReport::DISABLE;
    blinker_pub_->publish(msg);

    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(sleep_time));
  }

  void publishSteeringAngle(const float angle, const size_t sleep_time = 100)
  {
    SteeringReport msg;
    msg.stamp = dummy_node->now();
    msg.steering_tire_angle = angle;
    steering_pub_->publish(msg);
    spinSome();
    rclcpp::sleep_for(std::chrono::milliseconds(sleep_time));
  }

  // Latest metric value
  MetricArrayMsg::ConstSharedPtr latest_metrics_;
  bool metric_updated_ = false;
  double metric_value_;
  // Node
  rclcpp::NodeOptions options_;
  rclcpp::Node::SharedPtr dummy_node;
  EvalNode::SharedPtr eval_node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  // Trajectory publishers
  rclcpp::Publisher<Trajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr ref_traj_pub_;
  rclcpp::Publisher<Objects>::SharedPtr objects_pub_;
  rclcpp::Publisher<PoseWithUuidStamped>::SharedPtr modified_goal_pub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<MetricArrayMsg>::SharedPtr metric_sub_;
  rclcpp::Publisher<SteeringReport>::SharedPtr steering_pub_;
  rclcpp::Publisher<TurnIndicatorsReport>::SharedPtr blinker_pub_;
  std::unique_ptr<autoware::planning_factor_interface::PlanningFactorInterface>
    planning_factor_interface_;
  std::string stop_decision_module_name = "out_of_lane";

  // TF broadcaster
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

public:
  autoware::vehicle_info_utils::VehicleInfo vehicle_info_;
};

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

TEST_F(EvalTest, TestObstacleDistance)
{
  setTargetMetric(planning_diagnostics::Metric::obstacle_distance, "/worst");
  Objects objs;
  autoware_perception_msgs::msg::PredictedObject obj;
  obj.kinematics.initial_pose_with_covariance.pose.position.x = 4.0;
  obj.kinematics.initial_pose_with_covariance.pose.position.y = 0.0;
  objs.objects.push_back(obj);
  publishObjects(objs);

  publishEgoPose(0.0, 0.0, 0.0, 1.0, 0.0);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  EXPECT_LE(publishTrajectoryAndGetMetric(t), 3.0);  // considering the vehicle and object shape, <
                                                     // the distance is smaller than 4-1=3

  Trajectory t2 = makeTrajectory({{0.0, 0.0}, {2.0, 0.0}, {4.0, 0.0}, {6.0, 0.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), 0.0);
}

TEST_F(EvalTest, TestObstacleTTC)
{
  setTargetMetric(planning_diagnostics::Metric::obstacle_ttc, "/worst");
  publishEgoPose(0.01, 0.0, 0.0, 1.0, 0.0);  // Start near the second trajectory point.

  // Ego already overlaps one car. A faster car catches up from behind at the x = 1 m sample.
  // Only the two parked cars ahead should compete for the earliest future TTC.
  Objects objs;
  objs.header.frame_id = "map";
  const auto overlapping = planning_diagnostics::test::makeObstacle(1, 0.0, 0.0, 0.0, 0.0);
  const auto rear = planning_diagnostics::test::makeObstacle(2, -6.0, 0.0, 0.0, 6.0);
  const auto near_car = planning_diagnostics::test::makeObstacle(3, 9.0, 0.0, 0.0, 0.0);
  const auto far_car = planning_diagnostics::test::makeObstacle(4, 14.0, 0.0, 0.0, 0.0);
  objs.objects = {overlapping, rear, near_car, far_car};
  publishObjects(objs);

  Trajectory t = makeTrajectory(
    {{-5.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {10.0, 0.0, 0.0}});
  for (auto & p : t.points) {
    p.longitudinal_velocity_mps = 1.0;
  }
  // Moving a waypoint must not shift the time at which the bumpers meet.
  const double gap = 9.0 - 2.0 - vehicle_info_.max_longitudinal_offset_m - 0.01;
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), gap, epsilon);
  t.points[3].pose.position.x = 4.0;
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), gap, epsilon);
}

TEST_F(EvalTest, WorstTtcAndDracIncludeContactBetweenTrajectoryPoints)
{
  constexpr double speed = 10.0;
  auto trajectory = makeStraightTrajectory(speed);
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    trajectory.points[i].pose.position.x = i;
  }
  // Contact only from 0.44 to 0.46 s, between the 4 m and 5 m waypoints.
  const double x = vehicle_info_.max_longitudinal_offset_m + 1.0 + 4.4;
  const double y = vehicle_info_.vehicle_width_m / 2.0 + 2.0 - 4.6;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {planning_diagnostics::test::makeObstacle(1, x, y, M_PI_2, speed)};
  publishEgoPose(0, 0, 0, speed, 0);
  publishObjects(objs);
  setTargetMetric(planning_diagnostics::Metric::obstacle_ttc, "/worst");
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), 0.44, 1e-5);
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishObjects(objs);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), 2 * 0.2 / (0.46 * 0.46), 0.002);
}

TEST_F(EvalTest, WorstTtcRetainsCollisionWhileEgoChangesLanes)
{
  constexpr double speed = 10.0;
  auto trajectory = makeStraightTrajectory(speed);
  for (auto & p : trajectory.points) {
    p.pose.position.y = std::min(3.0, p.pose.position.x * 0.1);
  }
  Objects objs;
  objs.header.frame_id = "map";
  // The car in the original lane catches up first. Ego also cuts in front
  // of a car in the destination lane, before reaching a parked car there.
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, -8.0, 0.0, 0.0, 20.0),
    planning_diagnostics::test::makeObstacle(2, -23.0, 3.0, 0.0, 20.0),
    planning_diagnostics::test::makeObstacle(3, 35.0, 3.0, 0.0, 0.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_ttc, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  const double gap = 23.0 - 2.0 - vehicle_info_.rear_overhang_m;
  const double closing_speed = 20.0 - speed / std::hypot(1.0, 0.1);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), gap / closing_speed, 1e-5);
}

TEST_F(EvalTest, TestObstacleOverlapCount)
{
  // Two cars overlap opposite ends of ego at t = 0. The parked car ahead only overlaps later.
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, -2.3, 0.0, 0.0, 0.0),
    planning_diagnostics::test::makeObstacle(2, 4.5, 0.0, 0.0, 0.0),
    planning_diagnostics::test::makeObstacle(3, 15.0, 0.0, 0.0, 0.0)};

  setTargetMetric(planning_diagnostics::Metric::obstacle_overlap_count, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, 5.0, 0.0);
  publishObjects(objs);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(makeStraightTrajectory(5.0)), 2.0);
}

TEST_F(EvalTest, TestObstaclePET)
{
  // The first car clears the crossing before ego arrives. The second collides with ego
  // around 1.3 s and must not contribute a smaller PET from its earlier samples.
  constexpr double ego_speed = 5.0;
  constexpr double crossing_speed = 10.0;
  const auto crossing =
    planning_diagnostics::test::makeObstacle(1, 20.0, -10.0, M_PI_2, crossing_speed);
  const auto colliding =
    planning_diagnostics::test::makeObstacle(2, 12.0, -13.0, M_PI_2, crossing_speed);
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {crossing, colliding};

  const double t_ego_arrive =
    (20.0 - vehicle_info_.max_longitudinal_offset_m - crossing.shape.dimensions.y / 2.0) /
    ego_speed;
  const double t_obstacle_leave =
    (10.0 + vehicle_info_.vehicle_width_m / 2.0 + crossing.shape.dimensions.x / 2.0) /
    crossing_speed;
  const double expected_pet = t_ego_arrive - t_obstacle_leave;

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, ego_speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(ego_speed)), expected_pet, 0.05);
}

TEST_F(EvalTest, WorstPetIncludesTheLeadCarButNotTheCloserRearFollower)
{
  constexpr double speed = 5.0;
  constexpr double half_length = 2.0;
  const double forward = vehicle_info_.max_longitudinal_offset_m + half_length;
  const double behind = vehicle_info_.rear_overhang_m + half_length;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, -behind - 1.0, 0, 0, speed),
    planning_diagnostics::test::makeObstacle(2, forward + 3.0, 0, 0, speed),
    planning_diagnostics::test::makeObstacle(3, forward + 9.0, 0, 0, speed)};

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // Of the two vehicles ahead, the nearer one leaves a 3 m gap.
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), 3.0 / speed, 0.001);
}

TEST_F(EvalTest, WorstPetIncludesAPredictionPointBetweenEgoSamples)
{
  constexpr double speed = 1.0;
  const double offset = vehicle_info_.max_longitudinal_offset_m + 2.0;
  auto lead = planning_diagnostics::test::makeObstacle(1, offset + 0.5, 0, 0, speed);
  lead.kinematics.predicted_paths.front().path[1].position.x = offset + 0.8;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {lead, planning_diagnostics::test::makeObstacle(2, offset + 0.4, 0, 0, speed)};
  auto traj = makeStraightTrajectory(speed);
  for (size_t i = 0; i < traj.points.size(); ++i) {
    traj.points[i].pose.position.x = static_cast<double>(i);
  }

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // At 0.5 s the first vehicle leaves a 0.3 m gap, below the other's 0.4 m.
  EXPECT_NEAR(publishTrajectoryAndGetMetric(traj), 0.3, 0.001);
}

TEST_F(EvalTest, WorstPetIncludesCrossTrafficArrivingAfterEgo)
{
  constexpr double ego_speed = 5.0;
  constexpr double crossing_speed = 10.0;
  const auto ego_first =
    planning_diagnostics::test::makeObstacle(1, 10.0, -32.0, M_PI_2, crossing_speed);
  const auto object_first =
    planning_diagnostics::test::makeObstacle(2, 20.0, -10.0, M_PI_2, crossing_speed);
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {ego_first, object_first};

  // Ego clears the first crossing about 0.49 s before the car arrives.
  // At the second crossing the car clears about 1.75 s before ego arrives.
  const double ego_exit =
    (10.0 + ego_first.shape.dimensions.y / 2.0 + vehicle_info_.rear_overhang_m) / ego_speed;
  const double object_entry =
    (32.0 - ego_first.shape.dimensions.x / 2.0 - vehicle_info_.vehicle_width_m / 2.0) /
    crossing_speed;

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, ego_speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(ego_speed)), object_entry - ego_exit,
    0.05);
}

TEST_F(EvalTest, WorstPetIgnoresTailgatingAfterAnOffCenterMerge)
{
  constexpr double speed = 10.0;
  const double behind = vehicle_info_.rear_overhang_m + 2.0;
  const double ahead = vehicle_info_.max_longitudinal_offset_m + 2.0;
  auto merging = planning_diagnostics::test::makeObstacle(1, -behind - 6.0, -3, 0, speed);
  merging.shape.dimensions.y = vehicle_info_.vehicle_width_m;
  auto & path = merging.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = 0.5 * i;
    path[i].position.y = std::min(-0.01, t - 3.0);
    path[i].position.x += 2.5 * std::clamp(t - 3.5, 0.0, 2.0);
  }
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {merging, planning_diagnostics::test::makeObstacle(2, ahead + 4, 0, 0, speed)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // The leader's 0.4 s beats the merge's 0.6 s. Later tailgating would give 0.1 s.
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), 0.4, 0.001);
}

TEST_F(EvalTest, WorstPetIncludesShallowCutInWithSharedDownstreamPath)
{
  constexpr double speed = 5.0;
  const double lead = vehicle_info_.max_longitudinal_offset_m + 2.0 + 1.5;
  auto merging = planning_diagnostics::test::makeObstacle(1, lead, -3.0, 0.0, speed);
  // Shift laterally over 2.5 s (13.5 degrees), then follow ego's path for over 5 m.
  auto & path = merging.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].position.y = i < 5 ? -3.0 + 0.6 * i : 0.0;
  }
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {merging, planning_diagnostics::test::makeObstacle(2, 10.0, -32.0, M_PI_2, 10.0)};

  // After the cut-in a 1.5 m bumper gap at 5 m/s gives 0.30 s at each shared
  // position. The other crossing has a larger gap of about 0.49 s.
  const double contact_offset =
    vehicle_info_.max_longitudinal_offset_m + merging.shape.dimensions.x / 2.0;
  const double expected_pet = (lead - contact_offset) / speed;

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), expected_pet, 0.05);
}

TEST_F(EvalTest, TestObstacleDRAC)
{
  constexpr double ego_speed = 10.0;
  constexpr double lead_speed = 5.0;
  constexpr double lead_x = 20.0;
  const auto lead = planning_diagnostics::test::makeObstacle(1, lead_x, 0.0, 0.0, lead_speed);
  const auto rear = planning_diagnostics::test::makeObstacle(2, -8.0, 0.0, 0.0, 20.0);
  const auto farther_lead = planning_diagnostics::test::makeObstacle(3, 30.0, 0.0, 0.0, lead_speed);
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {rear, lead, farther_lead};

  // The rear car catches ego first, but only the lead cars require ego to brake.
  // DRAC uses the initial distance between the two bumpers.
  const double initial_gap =
    lead_x - lead.shape.dimensions.x / 2.0 - vehicle_info_.max_longitudinal_offset_m;
  const double expected_drac = std::pow(ego_speed - lead_speed, 2) / (2.0 * initial_gap);

  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, ego_speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(ego_speed)), expected_drac, 0.01);
}

TEST_F(EvalTest, WorstDracIsInfiniteForAnUnavoidableHeadOnConflict)
{
  constexpr double speed = 10.0;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {planning_diagnostics::test::makeObstacle(1, 24.0, 0.0, M_PI, speed)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  EXPECT_EQ(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)),
    std::numeric_limits<double>::infinity());
}

class PerObjectEvalTest : public EvalTest
{
protected:
  void SetUp() override
  {
    options_.append_parameter_override("obstacle.worst_only", false);
    EvalTest::SetUp();
  }
};

TEST_F(PerObjectEvalTest, DracPublishesInfForTheObjectAndWorstInTheSameFrame)
{
  constexpr double speed = 10.0;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, 24.0, 0.0, M_PI, speed),
    planning_diagnostics::test::makeObstacle(2, 16.0, 0.0, 0.0, 0.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  ASSERT_EQ(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)),
    std::numeric_limits<double>::infinity());

  const auto & metrics = latest_metrics_->metric_array;
  for (const auto * name :
       {"obstacle_drac/01000000000000000000000000000000", "obstacle_drac/worst"}) {
    const auto it = std::find_if(
      metrics.begin(), metrics.end(), [name](const auto & metric) { return metric.name == name; });
    ASSERT_NE(it, metrics.end()) << name;
    EXPECT_EQ(it->value, "inf") << name;
  }
}

TEST_F(EvalTest, WorstDracDistinguishesLargeFiniteBrakingFromNoSolution)
{
  constexpr double speed = 10.0;
  const auto trajectory = makeStraightTrajectory(speed);
  const double x = vehicle_info_.max_longitudinal_offset_m + 2.0 + 1.25;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {planning_diagnostics::test::makeObstacle(1, x, 0.0, 0.0, 0.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // Stopping within the 1.25 m gap takes 40 m/s².
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), 40.0, 0.01);

  objs.objects.push_back(planning_diagnostics::test::makeObstacle(2, 24.0, 0.0, M_PI, speed));
  publishObjects(objs);
  EXPECT_EQ(publishTrajectoryAndGetMetric(trajectory), std::numeric_limits<double>::infinity());
}

TEST(DracOutput, InfiniteFramesSurviveJsonSerializationAndPreserveTheFiniteMinimum)
{
  using planning_diagnostics::OutputMetric;
  constexpr auto metric = OutputMetric::obstacle_drac;
  planning_diagnostics::MetricsAccumulator summary;
  const auto record = [&](double value) {
    autoware_utils::Accumulator<double> worst;
    worst.add(value);
    summary.accumulate(metric, worst);
  };
  const auto read = [&]() { return nlohmann::json::parse(summary.getOutputJson(metric).dump()); };
  record(std::numeric_limits<double>::infinity());
  record(std::numeric_limits<double>::infinity());
  const auto only_infinite = read();
  EXPECT_EQ(only_infinite.at("min"), "inf");
  EXPECT_EQ(only_infinite.at("max"), "inf");
  EXPECT_EQ(only_infinite.at("mean"), "inf");
  EXPECT_EQ(only_infinite.at("count"), 2);

  summary.accumulate(metric, 40.0);
  summary.accumulate(metric, std::numeric_limits<double>::infinity());
  summary.accumulate(metric, 1.5);
  const auto mixed = read();
  EXPECT_EQ(mixed.at("min"), 1.5);
  EXPECT_EQ(mixed.at("max"), "inf");
  EXPECT_EQ(mixed.at("mean"), "inf");
  EXPECT_EQ(mixed.at("count"), 5);
}

TEST(DracOutput, FiniteFramesKeepNumericStatistics)
{
  constexpr auto metric = planning_diagnostics::OutputMetric::obstacle_drac;
  planning_diagnostics::MetricsAccumulator summary;
  summary.accumulate(metric, 1.5);
  summary.accumulate(metric, 40.0);
  const auto result = nlohmann::json::parse(summary.getOutputJson(metric).dump());
  EXPECT_EQ(result.at("min"), 1.5);
  EXPECT_EQ(result.at("max"), 40.0);
  EXPECT_EQ(result.at("mean"), 20.75);
  EXPECT_EQ(result.at("count"), 2);
}

TEST_F(EvalTest, WorstDracIncludesTheLastPartialPredictionStep)
{
  constexpr double speed = 10.0;
  constexpr double entry = 20.0;
  const double x = entry + vehicle_info_.max_longitudinal_offset_m + 1.0;
  auto crossing = planning_diagnostics::test::makeObstacle(1, x, -22.0, M_PI_2, speed);
  auto & path = crossing.kinematics.predicted_paths.front();
  path.time_step.nanosec = 487000000;
  path.path.resize(6);
  for (size_t i = 0; i < path.path.size(); ++i) {
    path.path[i].position.y = -22.0 + 4.87 * i;
  }
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(2, 20.0, 0.0, 0.0, 5.0), crossing,
    planning_diagnostics::test::makeObstacle(3, -8.0, 0.0, 0.0, 20.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  constexpr double end = 2.435;
  const double expected = 2.0 * (speed * end - entry) / (end * end);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), expected, 0.001);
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
