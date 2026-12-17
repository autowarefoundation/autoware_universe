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

#include "autoware/planning_evaluator/obstacle_metrics_calculator.hpp"
#include "obstacle_test_utils.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace planning_diagnostics
{
namespace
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
    calculator.setVehicleInfo(autoware::vehicle_info_utils::createVehicleInfo(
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
};

TEST_F(ObstacleMetrics, CollisionExcludesOnlyThatObjectFromPet)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 23, -20, M_PI_2, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, 33, -10, M_PI_2, 10));
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_EQ(ttc.front().first, "01000000000000000000000000000000");
  EXPECT_NEAR(ttc.front().second.min(), 2.0, 0.01);
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_EQ(pet.front().first, "02000000000000000000000000000000");
  // Second object leaves at 1.3 s, ego enters at 3.0 s.
  EXPECT_NEAR(pet.front().second.min(), 1.7, 0.001);
  EXPECT_EQ(pet.back().first, "worst");
  EXPECT_EQ(pet.back().second.min(), pet.front().second.min());
}

TEST_F(ObstacleMetrics, IgnoreCurrentOverlapAndRearImpactsButKeepLeadingCollision)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 0, 0, 0, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, -14, 0, 0, 20));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(3, 24, 0, 0, 0));
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_EQ(ttc.front().first, "03000000000000000000000000000000");
  EXPECT_NEAR(ttc.back().second.min(), 2.0, 0.01);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_EQ(drac.front().first, ttc.front().first);
}

TEST_F(ObstacleMetrics, AtRestOnlyPublishCurrentOverlapsAndDistances)
{
  odometry.twist.twist.linear.x = 0.11;
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 2, 0, 0, 0));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, -2, 0, 0, 0));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(3, 20, 0, 0, 0));
  evaluate();
  const auto overlaps = calculator.getMetric(Metric::obstacle_overlap_count);
  ASSERT_EQ(overlaps.size(), 1U);
  EXPECT_EQ(overlaps.front().second.min(), 2);
  EXPECT_EQ(calculator.getMetric(Metric::obstacle_distance).size(), 4U);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, PetRequiresMovingCrossTrafficEvenWithTtcOff)
{
  calculator.setMetricNeed(Metric::obstacle_ttc, false);
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 12));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, 23, -20, M_PI_2, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(3, 44, 0, M_PI_2, 0));
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, NoPredictionUsesObjectMotionInsteadOfFreezingIt)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 12, false));
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, PredictedPathTimingTakesPrecedenceOverInitialSpeed)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 23, -20, M_PI_2, 10);
  target.kinematics.initial_twist_with_covariance.twist.linear.x = 0.0;
  objects.objects.push_back(target);
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 2.0, 0.01);
}

TEST_F(ObstacleMetrics, PetWhenEgoClearsTheCrossingFirst)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 20, -40, M_PI_2, 10));
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // Ego clears at 2.3 s. The object enters at 3.7 s.
  EXPECT_NEAR(pet.front().second.min(), 1.4, 0.001);
}

TEST_F(ObstacleMetrics, PetIncludesShallowCrossingsButRequiresDisjointOccupancy)
{
  for (const auto id : {1, 2}) {
    auto target = planning_diagnostics::test::makeObstacle(id, id == 1 ? 55 : 45, -3, 0, 5);
    auto & path = target.kinematics.predicted_paths.front().path;
    for (size_t i = 0; i < path.size(); ++i) {
      path[i].position.y += 0.5 * i;
    }
    objects.objects.push_back(target);
  }
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_EQ(pet.front().first, "01000000000000000000000000000000");
  // At 11.3 degrees both leave at 5 s. Ego enters at 5.6 s and 4.6 s respectively.
  EXPECT_NEAR(pet.front().second.min(), 0.6, 0.001);
}

TEST_F(ObstacleMetrics, PetUsesLocalMergeAreaForBothArrivalOrders)
{
  for (const auto id : {1, 2}) {
    const double offset = id == 1 ? 10.0 : -10.0;
    auto target = planning_diagnostics::test::makeObstacle(id, offset, offset / 10 - 4, 0, 10);
    auto & path = target.kinematics.predicted_paths.front().path;
    for (size_t i = 0; i < path.size(); ++i) {
      path[i].position.y = std::min(0.0, path[i].position.y + 0.5 * i);
    }
    objects.objects.push_back(target);
  }
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 3U);
  // The 5.7 degree merge starts at x=20 m. Ego occupies the local area from 1.6 to 2.4 s.
  // The first car clears at 1.4 s, the second enters from behind at 3 s.
  EXPECT_NEAR(pet[0].second.min(), 0.2, 0.001);
  EXPECT_NEAR(pet[1].second.min(), 0.6, 0.001);
  EXPECT_NEAR(pet.back().second.min(), 0.2, 0.001);
}

TEST_F(ObstacleMetrics, EgoLaneChangeRetainsRearCollisionAndNonCollidingMerge)
{
  for (auto & point : trajectory.points) {
    point.pose.position.y = std::min(3.0, point.pose.position.x / 10.0);
  }
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, -24, 3, 0, 20));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, -10, 3, 0, 10));
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 2.01, 0.01);
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_EQ(pet.front().first, "02000000000000000000000000000000");
  // Ego clears the merge at x=14 m, the other vehicle enters when it reaches x=6 m.
  EXPECT_NEAR(pet.front().second.min(), 1.6 - 1.4 * std::hypot(1.0, 0.1), 0.001);
}

TEST_F(ObstacleMetrics, ShallowCrossingTruncatedAtCenterlineIsNotAMerge)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 55, -3, 0, 5);
  auto & path = target.kinematics.predicted_paths.front().path;
  path.resize(7);
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].position.y += 0.5 * i;
  }
  objects.objects.push_back(target);
  evaluate();
  // The last meter of lateral travel spans 5 m along ego's path, but the
  // crossing is still in progress at the last prediction sample.
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, ParallelTrafficAndLongitudinalPathEndsHaveNoPet)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, -18, 0, 0, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, 40, 0, 0, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(3, -8, 3, 0, 20));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(4, -14, 0, M_PI, 8));
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, NoPetWhenPredictionEndsInsideCrossing)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 53, -10, M_PI_2, 10);
  target.kinematics.predicted_paths.front().path.resize(3);
  objects.objects.push_back(target);
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, PlannedStopSuppressesTheCollisionBeyondIt)
{
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = std::sqrt(std::max(0.0, 100.0 - 5.0 * point.pose.position.x));
  }
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 28, 0, 0, 0));
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
  calculator.clearData();
  calculator.parameters.use_ego_traj_vel = false;
  evaluate();
  EXPECT_FALSE(calculator.getMetric(Metric::obstacle_ttc).empty());
}

TEST_F(ObstacleMetrics, EmptyPerceptionFramePublishesZeroOverlaps)
{
  evaluate();
  const auto count = calculator.getMetric(Metric::obstacle_overlap_count);
  ASSERT_EQ(count.size(), 1U);
  EXPECT_EQ(count.front().second.min(), 0.0);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
}

TEST_F(ObstacleMetrics, PetUsesThePredictedExitEvenWhenInitialTwistIsZero)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 33, 2.5, M_PI_2, 10);
  target.kinematics.initial_twist_with_covariance.twist.linear.x = 0.0;
  objects.objects.push_back(target);
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_NEAR(pet.front().second.min(), 2.95, 0.001);
}

TEST_F(ObstacleMetrics, PetUsesTheEntireObliqueConflictArea)
{
  objects.objects.push_back(
    planning_diagnostics::test::makeObstacle(1, 30, -10, M_PI_4, std::sqrt(50.0)));
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // First ego contact at x=35.586 m. The crossing vehicle clears at t=2.624 s.
  EXPECT_NEAR(pet.front().second.min(), 0.934, 0.06);
}
}  // namespace
}  // namespace planning_diagnostics
