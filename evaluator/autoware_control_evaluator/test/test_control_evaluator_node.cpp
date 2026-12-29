// Copyright 2025 TIER IV, Inc.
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
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include <autoware/control_evaluator/control_evaluator_node.hpp>
#include <autoware/planning_factor_interface/planning_factor_interface.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils_system/get_package_share_path.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

#include "autoware_planning_msgs/msg/trajectory.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <tier4_metric_msgs/msg/metric_array.hpp>

#include "boost/lexical_cast.hpp"

#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using EvalNode = control_diagnostics::ControlEvaluatorNode;
using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;
using LaneletRoute = autoware_planning_msgs::msg::LaneletRoute;
using Trajectory = autoware_planning_msgs::msg::Trajectory;
using TrajectoryPoint = autoware_planning_msgs::msg::TrajectoryPoint;
using MetricArrayMsg = tier4_metric_msgs::msg::MetricArray;
using autoware_internal_planning_msgs::msg::PlanningFactor;
using autoware_internal_planning_msgs::msg::SafetyFactorArray;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::Shape;
using geometry_msgs::msg::AccelWithCovarianceStamped;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::Odometry;

constexpr double epsilon = 1e-6;

class EvalTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * const enable_agnocast = std::getenv("ENABLE_AGNOCAST");
    if (enable_agnocast != nullptr && std::string(enable_agnocast) == "1") {
      GTEST_SKIP() << "This test launches a node and is skipped under ENABLE_AGNOCAST=1";
    }

    rclcpp::init(0, nullptr);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();

    rclcpp::NodeOptions options;
    const auto share_dir =
      autoware_utils_system::get_package_share_path("autoware_control_evaluator").string();
    const auto autoware_test_utils_dir =
      autoware_utils_system::get_package_share_path("autoware_test_utils").string();
    options.arguments(
      {"--ros-args", "-p", "output_metrics:=true", "--params-file",
       share_dir + "/config/control_evaluator.param.yaml", "--params-file",
       autoware_test_utils_dir + "/config/test_vehicle_info.param.yaml"});

    dummy_node = std::make_shared<rclcpp::Node>("control_evaluator_test_node", options);
    eval_node = std::make_shared<EvalNode>(options);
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
      rclcpp::create_publisher<Trajectory>(dummy_node, "/control_evaluator/input/trajectory", 1);
    odom_pub_ =
      rclcpp::create_publisher<Odometry>(dummy_node, "/control_evaluator/input/odometry", 1);
    acc_pub_ = rclcpp::create_publisher<AccelWithCovarianceStamped>(
      dummy_node, "/control_evaluator/input/acceleration", 1);
    objects_pub_ =
      rclcpp::create_publisher<PredictedObjects>(dummy_node, "/control_evaluator/input/objects", 1);
    map_pub_ = rclcpp::create_publisher<LaneletMapBin>(
      dummy_node, "/control_evaluator/input/vector_map", rclcpp::QoS(1).transient_local());
    route_pub_ = rclcpp::create_publisher<LaneletRoute>(
      dummy_node, "/control_evaluator/input/route", rclcpp::QoS(1).transient_local());
    planning_factor_interface_ =
      std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(
        dummy_node.get(), "stop_line");
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(dummy_node);
    publishEgoPose(0.0, 0.0, 0.0);
  }

  ~EvalTest() override
  {
    executor_.reset();
    rclcpp::shutdown();
  }

  void setTargetMetric(const std::string & metric_str)
  {
    const auto is_target_metric = [metric_str](const auto & metric) {
      return metric.name == metric_str;
    };
    metric_sub_ = rclcpp::create_subscription<MetricArrayMsg>(
      dummy_node, "/control_evaluator/metrics", 1,
      [this, is_target_metric](const MetricArrayMsg::ConstSharedPtr msg) {
        const auto it =
          std::find_if(msg->metric_array.begin(), msg->metric_array.end(), is_target_metric);
        if (it != msg->metric_array.end()) {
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

  void publishTrajectory(const Trajectory & traj)
  {
    traj_pub_->publish(traj);
    spin_some();
  }

  double publishTrajectoryAndGetMetric(const Trajectory & traj)
  {
    metric_updated_ = false;
    traj_pub_->publish(traj);
    while (!metric_updated_) {
      spin_some();
    }
    return metric_value_;
  }

  void publishEgoPose(const double x, const double y, const double yaw)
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
    odom_pub_->publish(odom);
    spin_some();
  }

  void publishEgoAcc(const double acc1)
  {
    AccelWithCovarianceStamped acc_msg;
    acc_msg.header.frame_id = "baselink";
    acc_msg.header.stamp = dummy_node->now();
    acc_msg.accel.accel.linear.x = acc1;
    acc_pub_->publish(acc_msg);
    spin_some();
  }

  double publishEgoAccAndGetMetric(const double acc)
  {
    metric_updated_ = false;
    AccelWithCovarianceStamped acc_msg;
    acc_msg.header.frame_id = "baselink";

    acc_msg.header.stamp = dummy_node->now();
    acc_msg.accel.accel.linear.x = acc;
    acc_pub_->publish(acc_msg);
    while (!metric_updated_) {
      spin_some();
    }
    return metric_value_;
  }

  double publishPlanningFactorAndGetStopDeviationMetric(
    const double distance, const double stop_point_x, const double stop_point_y)
  {
    Pose stop_point = Pose();
    stop_point.position.x = stop_point_x;
    stop_point.position.y = stop_point_y;

    planning_factor_interface_->add(
      distance, stop_point, PlanningFactor::STOP, SafetyFactorArray({}));
    planning_factor_interface_->publish();
    while (!metric_updated_) {
      spin_some();
    }
    return metric_value_;
  }

  PredictedObject makePredictedObject(
    const double x, const double y, const uint8_t label, const double size = 1.0)
  {
    PredictedObject object;
    ObjectClassification classification;
    classification.label = label;
    classification.probability = 1.0;
    object.classification = {classification};

    object.kinematics.initial_pose_with_covariance.pose.position.x = x;
    object.kinematics.initial_pose_with_covariance.pose.position.y = y;
    object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;

    object.shape.type = Shape::BOUNDING_BOX;
    object.shape.dimensions.x = size;
    object.shape.dimensions.y = size;
    object.shape.dimensions.z = size;

    return object;
  }

  double publishObjectsAndGetMetric(const PredictedObjects & objects)
  {
    metric_updated_ = false;
    objects_pub_->publish(objects);
    while (!metric_updated_) {
      spin_some();
    }
    return metric_value_;
  }

  void spin_some()
  {
    executor_->spin_node_some(eval_node->get_node_base_interface());
    executor_->spin_node_some(dummy_node);
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  // Latest metric value
  bool metric_updated_ = false;
  double metric_value_;
  // Node
  rclcpp::Node::SharedPtr dummy_node;
  EvalNode::SharedPtr eval_node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  // publishers
  rclcpp::Publisher<Trajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<AccelWithCovarianceStamped>::SharedPtr acc_pub_;
  rclcpp::Publisher<PredictedObjects>::SharedPtr objects_pub_;
  rclcpp::Publisher<LaneletMapBin>::SharedPtr map_pub_;
  rclcpp::Publisher<LaneletRoute>::SharedPtr route_pub_;
  std::unique_ptr<autoware::planning_factor_interface::PlanningFactorInterface>
    planning_factor_interface_;

  rclcpp::Subscription<MetricArrayMsg>::SharedPtr metric_sub_;
  // TF broadcaster
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

TEST_F(EvalTest, TestYawDeviationABS)
{
  auto setYaw = [](geometry_msgs::msg::Quaternion & msg, const double yaw_rad) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_rad);
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
  };
  setTargetMetric("yaw_deviation_abs");
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  for (auto & p : t.points) {
    setYaw(p.pose.orientation, M_PI);
  }

  publishEgoPose(0.0, 0.0, M_PI);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), 0.0, epsilon);

  publishEgoPose(0.0, 0.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), M_PI, epsilon);

  publishEgoPose(0.0, 0.0, 2 * M_PI);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), M_PI, epsilon);

  publishEgoPose(0.0, 0.0, -M_PI);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), 0.0, epsilon);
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
  setTargetMetric("yaw_deviation");
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  for (auto & p : t.points) {
    setYaw(p.pose.orientation, M_PI);
  }

  publishEgoPose(0.0, 0.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), -M_PI, epsilon);

  publishEgoPose(0.0, 0.0, 2 * M_PI);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), M_PI, epsilon);
}

TEST_F(EvalTest, TestLateralDeviationABS)
{
  setTargetMetric("lateral_deviation_abs");
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});

  publishEgoPose(0.0, 0.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), 0.0, epsilon);

  publishEgoPose(1.0, 1.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), 1.0, epsilon);

  publishEgoPose(1.0, -1.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), 1.0, epsilon);
}

TEST_F(EvalTest, TestLateralDeviation)
{
  setTargetMetric("lateral_deviation");
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});

  publishEgoPose(1.0, 1.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), 1.0, epsilon);

  publishEgoPose(1.0, -1.0, 0.0);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), -1.0, epsilon);
}

TEST_F(EvalTest, TestKinematicStateAcc)
{
  setTargetMetric("acceleration");
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  publishTrajectory(t);
  publishEgoPose(0.0, 0.0, 0.0);
  EXPECT_NEAR(publishEgoAccAndGetMetric(2.0), 2.0, epsilon);
}

TEST_F(EvalTest, TestKinematicStateJerk)
{
  setTargetMetric("jerk");
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  publishTrajectory(t);
  publishEgoPose(0.0, 0.0, 0.0);
  // there is about 0.1 sec delay in spin_some
  publishEgoAcc(0.0);
  EXPECT_NEAR(publishEgoAccAndGetMetric(1), 10.0, 0.5);
}

TEST_F(EvalTest, TestStopDeviation)
{
  setTargetMetric("stop_deviation/stop_line");
  EXPECT_NEAR(publishPlanningFactorAndGetStopDeviationMetric(-5.0, 4.0, 3.0), -5.0, epsilon);
}

TEST_F(EvalTest, TestStopDeviationABS)
{
  setTargetMetric("stop_deviation_abs/stop_line");
  EXPECT_NEAR(publishPlanningFactorAndGetStopDeviationMetric(-5.0, 4.0, 3.0), 5.0, epsilon);

  EXPECT_NEAR(publishPlanningFactorAndGetStopDeviationMetric(5.0, 4.0, 3.0), 5.0, epsilon);
}

TEST_F(EvalTest, TestClosestObjectDistanceExcludedLabels)
{
  setTargetMetric("closest_object_distance");
  publishEgoPose(0.0, 0.0, 0.0);

  PredictedObjects objects;
  objects.objects.push_back(makePredictedObject(2.0, 0.0, ObjectClassification::UNKNOWN));
  objects.objects.push_back(makePredictedObject(10.0, 0.0, ObjectClassification::CAR));

  const double closest_distance = publishObjectsAndGetMetric(objects);
  EXPECT_GT(closest_distance, 5.0);
}

TEST_F(EvalTest, TestRouteWithoutLanelet)
{
  // The goal deviation is calculated after the lanelet metrics.
  setTargetMetric("goal_longitudinal_deviation");
  bool is_lanelet_metric_published = false;
  const auto lanelet_metric_sub = rclcpp::create_subscription<MetricArrayMsg>(
    dummy_node, "/control_evaluator/metrics", 1, [&](const MetricArrayMsg::ConstSharedPtr msg) {
      for (const auto & metric : msg->metric_array) {
        is_lanelet_metric_published |= metric.name.rfind("ego_lane_info/", 0) == 0 ||
                                       metric.name.rfind("lateral_deviation_centerline", 0) == 0;
      }
    });

  // A route that has a segment without any lanelet
  LaneletRoute route;
  route.header.frame_id = "map";
  route.goal_pose.position.x = 10.0;
  route.goal_pose.orientation.w = 1.0;
  route.segments.resize(1);

  map_pub_->publish(autoware::test_utils::makeMapBinMsg());
  route_pub_->publish(route);
  for (int i = 0; i < 100 && !metric_updated_; ++i) {
    publishEgoPose(0.0, 0.0, 0.0);
  }

  ASSERT_TRUE(metric_updated_);
  EXPECT_NEAR(metric_value_, -10.0, epsilon);
  EXPECT_FALSE(is_lanelet_metric_published);
}
