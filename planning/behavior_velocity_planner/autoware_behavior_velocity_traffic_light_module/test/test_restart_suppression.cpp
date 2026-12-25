// Copyright 2026 The Autoware Contributors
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

#include "../src/experimental/scene.hpp"
#include "../src/scene.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <vector>

namespace autoware::behavior_velocity_planner
{
using autoware_internal_planning_msgs::msg::PathPointWithLaneId;
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using autoware_perception_msgs::msg::TrafficLightElement;

constexpr lanelet::Id traffic_light_id = 12345;
constexpr double ego_x = 5.0;
constexpr double distance_to_stop_point = 0.7;  // inside the default suppression range (0.5, 1.0)

bool has_zero_velocity(const std::vector<PathPointWithLaneId> & points)
{
  return std::any_of(points.begin(), points.end(), [](const auto & p) {
    return p.point.longitudinal_velocity_mps == 0.0f;
  });
}

bool plans_stop(
  TrafficLightModule & module, const PathWithLaneId & path,
  const std::shared_ptr<PlannerData> & planner_data)
{
  auto output = path;
  module.setPlannerData(planner_data);
  module.modifyPathVelocity(&output);
  return has_zero_velocity(output.points);
}

bool plans_stop(
  experimental::TrafficLightModule & module, const PathWithLaneId & path,
  const std::shared_ptr<PlannerData> & planner_data)
{
  auto output = experimental::Trajectory::Builder{}.build(path.points).value();
  module.modifyPathVelocity(output, path.left_bound, path.right_bound, *planner_data);
  return has_zero_velocity(output.restore());
}

rclcpp::Node::SharedPtr make_node()
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {{"wheel_radius", 0.3},
     {"wheel_width", 0.2},
     {"wheel_base", 2.7},
     {"wheel_tread", 1.5},
     {"front_overhang", 1.0},
     {"rear_overhang", 1.0},
     {"left_overhang", 0.5},
     {"right_overhang", 0.5},
     {"vehicle_height", 1.5},
     {"max_steer_angle", 0.5},
     {"max_accel", -2.8},
     {"max_jerk", -5.0},
     {"system_delay", 0.0},
     {"delay_response_time", 0.0}});
  return std::make_shared<rclcpp::Node>("test_node", options);
}

// The ego is stopped at a red light, slightly before the stop point.
template <typename ModuleT>
class RestartSuppressionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = make_node();

    for (int i = 0; i <= 20; ++i) {
      PathPointWithLaneId point;
      point.point.pose.position.x = i;
      point.point.pose.orientation.w = 1.0;
      point.point.longitudinal_velocity_mps = 5.0;
      point.lane_ids = {lane_.id()};
      path_.points.push_back(point);

      auto bound = point.point.pose.position;
      bound.y = 2.0;
      path_.left_bound.push_back(bound);
      bound.y = -2.0;
      path_.right_bound.push_back(bound);
    }

    planner_data_ = std::make_shared<PlannerData>(*node_);
    auto odometry = std::make_shared<geometry_msgs::msg::PoseStamped>();
    odometry->pose.position.x = ego_x;
    odometry->pose.orientation.w = 1.0;
    planner_data_->current_odometry = odometry;
    geometry_msgs::msg::TwistStamped stopped;
    stopped.header.stamp = node_->now();
    planner_data_->current_velocity = std::make_shared<geometry_msgs::msg::TwistStamped>(stopped);
    planner_data_->velocity_buffer.push_front(stopped);
    planner_data_->current_acceleration =
      std::make_shared<geometry_msgs::msg::AccelWithCovarianceStamped>();

    TrafficLightElement red;
    red.color = TrafficLightElement::RED;
    red.shape = TrafficLightElement::CIRCLE;
    red.status = TrafficLightElement::SOLID_ON;
    red.confidence = 1.0;
    TrafficSignalStamped signal;
    signal.stamp = node_->now();
    signal.signal.elements.push_back(red);
    planner_data_->traffic_light_id_map_raw_[traffic_light_id] = signal;

    const double stop_line_x =
      ego_x + distance_to_stop_point + planner_data_->vehicle_info_.max_longitudinal_offset_m;
    const lanelet::Point3d stop_line_right(lanelet::utils::getId(), stop_line_x, -1.0, 0.0);
    const lanelet::Point3d stop_line_left(lanelet::utils::getId(), stop_line_x, 1.0, 0.0);
    const lanelet::LineString3d stop_line(
      lanelet::utils::getId(), {stop_line_right, stop_line_left});
    traffic_light_ = lanelet::TrafficLight::make(traffic_light_id, {}, {stop_line});

    typename ModuleT::PlannerParam param{};
    param.tl_state_timeout = 1000.0;
    param.stop_time_hysteresis = 1000.0;  // keep every test inside the hysteresis time
    param.min_behind_dist_to_stop_for_restart_suppression = 0.5;
    param.max_behind_dist_to_stop_for_restart_suppression = 1.0;
    module_ = std::make_shared<ModuleT>(
      lane_.id(), *traffic_light_, lane_, stop_line, false /* is_turn_lane */,
      false /* has_static_arrow */, param, node_->get_logger(), node_->get_clock(), nullptr,
      std::make_shared<planning_factor_interface::PlanningFactorInterface>(
        node_.get(), "traffic_light"));
  }

  void TearDown() override { rclcpp::shutdown(); }

  bool plans_stop()
  {
    return autoware::behavior_velocity_planner::plans_stop(*module_, path_, planner_data_);
  }

  rclcpp::Node::SharedPtr node_;
  lanelet::Lanelet lane_{100};
  lanelet::TrafficLight::Ptr traffic_light_;
  PathWithLaneId path_;
  std::shared_ptr<PlannerData> planner_data_;
  std::shared_ptr<ModuleT> module_;
};

using ModuleTypes = ::testing::Types<TrafficLightModule, experimental::TrafficLightModule>;
TYPED_TEST_SUITE(RestartSuppressionTest, ModuleTypes);

TYPED_TEST(RestartSuppressionTest, StopsWithoutRTCApproval)
{
  this->module_->setRTCEnabled(true);
  this->module_->setActivation(false);

  EXPECT_TRUE(this->plans_stop());
}

TYPED_TEST(RestartSuppressionTest, PassesWithRTCApproval)
{
  this->module_->setRTCEnabled(true);
  this->module_->setActivation(true);

  EXPECT_FALSE(this->plans_stop());
}

// Without RTC, isActivated() follows setSafe(), so the module must report unsafe while the restart
// is suppressed, even before stop_time_hysteresis has passed.
TYPED_TEST(RestartSuppressionTest, StopsWithinHysteresisWithoutRTC)
{
  this->module_->setRTCEnabled(false);

  EXPECT_TRUE(this->plans_stop());
  EXPECT_FALSE(this->module_->isSafe());
}
}  // namespace autoware::behavior_velocity_planner
