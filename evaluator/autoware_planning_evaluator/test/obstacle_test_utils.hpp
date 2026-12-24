// Copyright 2026 Tier IV, Inc.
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

#ifndef OBSTACLE_TEST_UTILS_HPP_
#define OBSTACLE_TEST_UTILS_HPP_

#include <autoware_perception_msgs/msg/predicted_object.hpp>

#include <cmath>
#include <cstdint>

namespace planning_diagnostics::test
{
inline autoware_perception_msgs::msg::PredictedObject makeObstacle(
  uint8_t id, double x, double y, double yaw, double speed, bool predict = true)
{
  autoware_perception_msgs::msg::PredictedObject object;
  object.object_id.uuid.front() = id;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 4.0;
  object.shape.dimensions.y = 2.0;
  object.shape.dimensions.z = 1.5;
  auto & kinematics = object.kinematics;
  auto & pose = kinematics.initial_pose_with_covariance.pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.z = std::sin(yaw / 2.0);
  pose.orientation.w = std::cos(yaw / 2.0);
  kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  if (predict) {
    auto & path = kinematics.predicted_paths.emplace_back();
    path.confidence = 1.0;
    path.time_step.nanosec = 500000000;
    for (int i = 0; i <= 24; ++i) {
      auto & p = path.path.emplace_back(pose);
      p.position.x += 0.5 * i * speed * std::cos(yaw);
      p.position.y += 0.5 * i * speed * std::sin(yaw);
    }
  }
  return object;
}

}  // namespace planning_diagnostics::test
#endif  // OBSTACLE_TEST_UTILS_HPP_
