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

#ifndef OBSTACLE_METRICS_FIXTURE_HPP_
#define OBSTACLE_METRICS_FIXTURE_HPP_

#include "autoware/planning_evaluator/obstacle_metrics_calculator.hpp"
#include "obstacle_test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace planning_diagnostics
{
class ObstacleMetrics : public ::testing::Test
{
protected:
  ObstacleMetricsCalculator calculator;
  Trajectory trajectory;
  nav_msgs::msg::Odometry odometry;
  PredictedObjects objects;

  ObstacleMetrics()
  {
    // Both vehicles are 4 x 2 m with their reference points at the center.
    calculator.setVehicleInfo(
      autoware::vehicle_info_utils::createVehicleInfo(
        0.3, 0.2, 1.5, 1.6, 0.5, 2.0, 0.2, 0.2, 1.5, 0.5));
    calculator.parameters.worst_only = false;
    for (const auto metric : ObstacleMetricsCalculator::obstacle_metric_types) {
      calculator.setMetricNeed(metric, true);
    }
    odometry.pose.pose.orientation.w = 1.0;
    odometry.twist.twist.linear.x = 10.0;
    for (int i = 0; i <= 120; ++i) {
      auto & point = trajectory.points.emplace_back();
      point.pose.position.x = i;
      point.pose.orientation.w = 1.0;
      point.longitudinal_velocity_mps = 10.0;
    }
  }

  void evaluate()
  {
    calculator.setEgoPose(odometry);
    calculator.setPredictedObjects(objects);
    calculator.setTrajectory(trajectory);
    calculator.calculateMetrics();
  }

  void expectSinglePet(const std::string & id, double expected)
  {
    const auto pet = calculator.getMetric(Metric::obstacle_pet);
    ASSERT_EQ(pet.size(), 2U);
    EXPECT_EQ(pet.front().first, id);
    EXPECT_NEAR(pet.front().second.min(), expected, 0.001);
    EXPECT_EQ(pet.back().first, "worst");
    EXPECT_EQ(pet.back().second.min(), pet.front().second.min());
  }

  void expectPetPair(double first, double second)
  {
    const auto pet = calculator.getMetric(Metric::obstacle_pet);
    ASSERT_EQ(pet.size(), 3U);
    EXPECT_NEAR(pet[0].second.min(), first, 0.001);
    EXPECT_NEAR(pet[1].second.min(), second, 0.001);
    EXPECT_NEAR(pet.back().second.min(), std::min(first, second), 0.001);
  }

  void expectTtc(double expected, double tolerance)
  {
    const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
    ASSERT_EQ(ttc.size(), 2U);
    EXPECT_NEAR(ttc.front().second.min(), expected, tolerance);
    EXPECT_EQ(ttc.back().second.min(), ttc.front().second.min());
  }

  void expectOverlap(double count)
  {
    const auto overlaps = calculator.getMetric(Metric::obstacle_overlap_count);
    ASSERT_EQ(overlaps.size(), 1U);
    EXPECT_EQ(overlaps.front().second.min(), count);
  }
};
}  // namespace planning_diagnostics

#endif  // OBSTACLE_METRICS_FIXTURE_HPP_
