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

#include "command/filter.hpp"

#include <rclcpp/executors/single_threaded_executor.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace autoware::control_command_gate
{

constexpr double nan = std::numeric_limits<double>::quiet_NaN();

class ControlCapture : public CommandOutput
{
public:
  explicit ControlCapture(std::vector<Control> & controls) : controls_(controls) {}
  void on_control(const Control & msg) override { controls_.push_back(msg); }
  void on_gear(const GearCommand &) override {}
  void on_turn_indicators(const TurnIndicatorsCommand &) override {}
  void on_hazard_lights(const HazardLightsCommand &) override {}

private:
  std::vector<Control> & controls_;
};

VehicleCmdFilterParam create_filter_params()
{
  VehicleCmdFilterParam p;
  p.wheel_base = 2.79;
  p.vel_lim = 25.0;
  p.reference_speed_points = {0.1, 0.3, 20.0, 30.0};
  p.steer_cmd_lim = {1.0, 1.0, 1.0, 0.8};
  p.steer_rate_lim_for_steer_cmd = {1.0, 1.0, 1.0, 0.8};
  p.lon_acc_lim_for_lon_vel = {5.0, 5.0, 5.0, 4.0};
  p.lon_jerk_lim_for_lon_acc = {80.0, 5.0, 5.0, 4.0};
  p.lat_acc_lim_for_steer_cmd = {5.0, 5.0, 5.0, 4.0};
  p.lat_jerk_lim_for_steer_cmd = {7.0, 7.0, 7.0, 6.0};
  p.lat_jerk_lim_for_steer_rate = 10.0;
  p.steer_cmd_diff_lim_from_current_steer = {1.0, 1.0, 1.0, 0.8};
  return p;
}

struct TestCase
{
  std::string name;
  uint8_t control_mode;
  double velocity;
  double acceleration;
  double steering;
};

std::ostream & operator<<(std::ostream & os, const TestCase & c)
{
  return os << c.name;
}

class VehicleStatusNanTest : public ::testing::TestWithParam<TestCase>
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.parameter_overrides({
      {"stop_check_duration", 1.0},
      {"enable_command_limit_filter", true},
    });
    node_ = std::make_shared<rclcpp::Node>("test_control_command_gate", options);

    auto output = std::make_unique<ControlCapture>(controls_);
    filter_ = std::make_unique<CommandFilter>(std::move(output), *node_);
    filter_->set_nominal_filter_params(create_filter_params());
    filter_->set_transition_filter_params(create_filter_params());

    pub_kinematics_ = node_->create_publisher<Odometry>("/localization/kinematic_state", 1);
    pub_acceleration_ =
      node_->create_publisher<AccelWithCovarianceStamped>("/localization/acceleration", 1);
    pub_steering_ = node_->create_publisher<SteeringReport>("/vehicle/status/steering_status", 1);
    pub_control_mode_ =
      node_->create_publisher<ControlModeReport>("/vehicle/status/control_mode", 1);
  }

  void publish_status(const TestCase & c)
  {
    const auto stamp = node_->now();

    Odometry kinematics;
    kinematics.header.stamp = stamp;
    kinematics.twist.twist.linear.x = c.velocity;
    pub_kinematics_->publish(kinematics);

    AccelWithCovarianceStamped acceleration;
    acceleration.header.stamp = stamp;
    acceleration.accel.accel.linear.x = c.acceleration;
    pub_acceleration_->publish(acceleration);

    SteeringReport steering;
    steering.stamp = stamp;
    steering.steering_tire_angle = c.steering;
    pub_steering_->publish(steering);

    ControlModeReport control_mode;
    control_mode.stamp = stamp;
    control_mode.mode = c.control_mode;
    pub_control_mode_->publish(control_mode);
  }

  static Control create_command()
  {
    Control control;
    control.longitudinal.velocity = 1.0;
    control.longitudinal.acceleration = 0.5;
    control.longitudinal.jerk = 0.0;
    control.lateral.steering_tire_angle = 0.1;
    control.lateral.steering_tire_rotation_rate = 0.0;
    return control;
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<CommandFilter> filter_;
  std::vector<Control> controls_;
  rclcpp::Publisher<Odometry>::SharedPtr pub_kinematics_;
  rclcpp::Publisher<AccelWithCovarianceStamped>::SharedPtr pub_acceleration_;
  rclcpp::Publisher<SteeringReport>::SharedPtr pub_steering_;
  rclcpp::Publisher<ControlModeReport>::SharedPtr pub_control_mode_;
};

TEST_P(VehicleStatusNanTest, OutputIsFinite)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto & c = GetParam();
  for (int i = 0; i < 10; ++i) {
    publish_status(c);
    executor.spin_node_some(node_);
    filter_->on_control(create_command());
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  ASSERT_EQ(controls_.size(), 10u);
  for (size_t i = 0; i < controls_.size(); ++i) {
    const auto & out = controls_.at(i);
    SCOPED_TRACE("output index " + std::to_string(i));
    EXPECT_TRUE(std::isfinite(out.longitudinal.velocity));
    EXPECT_TRUE(std::isfinite(out.longitudinal.acceleration));
    EXPECT_TRUE(std::isfinite(out.longitudinal.jerk));
    EXPECT_TRUE(std::isfinite(out.lateral.steering_tire_angle));
    EXPECT_TRUE(std::isfinite(out.lateral.steering_tire_rotation_rate));
  }
}

constexpr auto autonomous = ControlModeReport::AUTONOMOUS;
constexpr auto manual = ControlModeReport::MANUAL;

INSTANTIATE_TEST_SUITE_P(
  VehicleStatusNanTest, VehicleStatusNanTest,
  ::testing::Values(
    TestCase{"autonomous_normal", autonomous, 1.0, 0.0, 0.0},
    TestCase{"autonomous_velocity_nan", autonomous, nan, 0.0, 0.0},
    TestCase{"autonomous_acceleration_nan", autonomous, 1.0, nan, 0.0},
    TestCase{"autonomous_steering_nan", autonomous, 1.0, 0.0, nan},
    TestCase{"manual_normal", manual, 1.0, 0.0, 0.0},
    TestCase{"manual_velocity_nan", manual, nan, 0.0, 0.0},
    TestCase{"manual_acceleration_nan", manual, 1.0, nan, 0.0},
    TestCase{"manual_steering_nan", manual, 1.0, 0.0, nan}),
  [](const ::testing::TestParamInfo<TestCase> & info) { return info.param.name; });

}  // namespace autoware::control_command_gate

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
