// Copyright 2023 Tier IV, Inc.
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

#include "autoware/path_smoother/elastic_band_smoother.hpp"

#include <autoware/planning_test_manager/autoware_planning_test_manager.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils_system/get_package_share_path.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

class PlanningModuleInterfaceTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }

  void TearDown() override { (void)rclcpp::shutdown(); }
};

TEST_F(PlanningModuleInterfaceTest, NodeTestWithExceptionTrajectory)
{
  auto test_manager =
    std::make_shared<autoware::planning_test_manager::PlanningInterfaceTestManager>();

  auto node_options = rclcpp::NodeOptions{};

  const auto autoware_test_utils_dir =
    autoware_utils_system::get_package_share_path("autoware_test_utils").string();
  const auto path_smoothing_dir =
    autoware_utils_system::get_package_share_path("autoware_path_smoother").string();

  node_options.arguments(
    {"--ros-args", "--params-file", autoware_test_utils_dir + "/config/test_common.param.yaml",
     "--params-file", autoware_test_utils_dir + "/config/test_nearest_search.param.yaml",
     "--params-file", path_smoothing_dir + "/config/elastic_band_smoother.param.yaml"});

  auto test_target_node =
    std::make_shared<autoware::path_smoother::ElasticBandSmoother>(node_options);

  // publish necessary topics from test_manager
  test_manager->publishInput(
    test_target_node, "autoware_path_smoother/input/odometry",
    autoware::test_utils::makeOdometry());

  // set subscriber with topic name
  test_manager->subscribeOutput<autoware_planning_msgs::msg::Trajectory>(
    "autoware_path_smoother/output/traj");
  test_manager->subscribeOutput<autoware_planning_msgs::msg::Path>(
    "autoware_path_smoother/output/path");

  const std::string input_path_topic = "autoware_path_smoother/input/path";

  // test with normal trajectory
  ASSERT_NO_THROW_WITH_ERROR_MSG(
    test_manager->testWithNormalPath(test_target_node, input_path_topic));

  EXPECT_GE(test_manager->getReceivedTopicNum(), 1);

  // test with trajectory with empty/one point/overlapping point
  ASSERT_NO_THROW_WITH_ERROR_MSG(
    test_manager->testWithAbnormalPath(test_target_node, input_path_topic));
}
