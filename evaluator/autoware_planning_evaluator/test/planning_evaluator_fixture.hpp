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

#ifndef PLANNING_EVALUATOR_FIXTURE_HPP_
#define PLANNING_EVALUATOR_FIXTURE_HPP_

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

#endif  // PLANNING_EVALUATOR_FIXTURE_HPP_
