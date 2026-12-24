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
#include <limits>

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

TEST_F(ObstacleMetrics, RearApproachDuringLaunchAlsoExcludedAboveTheStopThreshold)
{
  objects.objects = {
    planning_diagnostics::test::makeObstacle(1, -66, 0, 0, 10),
    planning_diagnostics::test::makeObstacle(2, -111, 0, 0, 15)};
  for (const double speed : {0.1, 0.3, 0.5, 1.0}) {
    SCOPED_TRACE(speed);
    calculator.clearData();
    odometry.twist.twist.linear.x = speed;
    for (size_t i = 0; i < trajectory.points.size(); ++i) {
      trajectory.points[i].pose.position.x = 0.125 * i;
      trajectory.points[i].longitudinal_velocity_mps = speed;
    }
    evaluate();
    EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
    EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
  }
}

TEST_F(ObstacleMetrics, StoppedBusCountsBicycleAtFrontRightCorner)
{
  calculator.setVehicleInfo(
    autoware::vehicle_info_utils::createVehicleInfo(
      0.3, 0.2, 5.0, 2.0, 1.0, 1.0, 0.2, 0.2, 3.0, 0.5));
  odometry.twist.twist.linear.x = 0.0;
  auto bike = planning_diagnostics::test::makeObstacle(1, 6.5, -1.6, 132 * M_PI / 180, 0);
  bike.shape.dimensions.x = 1.8;
  bike.shape.dimensions.y = 0.6;
  objects.objects = {bike};
  evaluate();
  const auto overlaps = calculator.getMetric(Metric::obstacle_overlap_count);
  ASSERT_EQ(overlaps.size(), 1U);
  EXPECT_EQ(overlaps.front().second.max(), 1.0);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, AngledStationaryTruckCornerEntersTheEgoCorridor)
{
  constexpr double yaw = 138 * M_PI / 180;
  const double reach = 2.0 * std::sin(yaw) - 0.9 * std::cos(yaw);
  for (const double intrusion : {0.2, 0.5}) {
    SCOPED_TRACE(intrusion);
    calculator.clearData();
    auto truck = planning_diagnostics::test::makeObstacle(1, 10, 1 + reach - intrusion, yaw, 0);
    truck.shape.dimensions.y = 1.8;
    objects.objects = {truck};
    evaluate();
    const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
    ASSERT_EQ(ttc.size(), 2U);
    EXPECT_GT(ttc.front().second.min(), 0.0);
    EXPECT_LT(ttc.front().second.min(), 1.0);
    EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  }
}

TEST_F(ObstacleMetrics, StopThresholdAppliesToEachFrameIncludingOdometryNoise)
{
  objects.objects = {planning_diagnostics::test::makeObstacle(1, 4.9, 0, 0, 0)};
  for (const double speed : {0.25, 0.30, 0.25, 0.30, -0.01}) {
    SCOPED_TRACE(speed);
    calculator.clearData();
    odometry.twist.twist.linear.x = speed;
    for (auto & p : trajectory.points) {
      p.longitudinal_velocity_mps = speed;
    }
    evaluate();
    const size_t count = speed == 0.30 ? 2U : 0U;
    EXPECT_EQ(calculator.getMetric(Metric::obstacle_ttc).size(), count);
    EXPECT_EQ(calculator.getMetric(Metric::obstacle_drac).size(), count);
  }
}

TEST_F(ObstacleMetrics, PetExcludesStationaryAndCollidingObjectsEvenWithTtcOff)
{
  calculator.setMetricNeed(Metric::obstacle_ttc, false);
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

TEST_F(ObstacleMetrics, PetUsesTheSameLocationEvenWhenCrossingAreaOccupancyOverlaps)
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
  ASSERT_EQ(pet.size(), 3U);
  // At t=5 s the 11.3 degree crossing ends. The two cars' rear corners
  // leave x=78 and 68 m. Ego's front reaches those points at 7.6 and 6.6 s.
  EXPECT_NEAR(pet[0].second.min(), 2.6, 0.001);
  EXPECT_NEAR(pet[1].second.min(), 1.6, 0.001);
  EXPECT_NEAR(pet.back().second.min(), 1.6, 0.001);
}

TEST_F(ObstacleMetrics, PetForShallowMergesInBothArrivalOrders)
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
  // Both cars travel at 10 m/s with a 6 m bumper gap on the shared path.
  EXPECT_NEAR(pet[0].second.min(), 0.6, 0.001);
  EXPECT_NEAR(pet[1].second.min(), 0.6, 0.001);
  EXPECT_NEAR(pet.back().second.min(), 0.6, 0.001);
}

TEST_F(ObstacleMetrics, PetDoesNotExtendARearMergeIntoSubsequentTailgating)
{
  for (const auto id : {1, 2, 3, 4}) {
    auto target = planning_diagnostics::test::makeObstacle(id, -10, -3, 0, 10);
    auto & path = target.kinematics.predicted_paths.front().path;
    for (size_t i = 0; i < path.size(); ++i) {
      const double t = 0.5 * i;
      // Centered, 1 cm off center, or centered with later drift of 15 or 30 cm.
      path[i].position.y = std::min(id == 2 ? -0.01 : 0.0, t - 3.0);
      if (id >= 3) {
        path[i].position.y -= (id == 3 ? 0.15 : 0.30) * std::clamp(t - 6.0, 0.0, 1.0);
      }
      path[i].position.x += std::clamp(t - 4.0, 0.0, 5.0);
    }
    objects.objects.push_back(target);
  }
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 5U);
  // A 6 m gap at the merge. Only after following for a second does the
  // other car start closing the gap to 1 m from behind.
  for (const auto & [id, value] : pet) {
    EXPECT_NEAR(value.min(), 0.6, 0.001) << id;
  }
}

TEST_F(ObstacleMetrics, PetForLaterDepartureDoesNotIncludeEarlierRearFollowing)
{
  auto target = planning_diagnostics::test::makeObstacle(1, -5, 0, 0, 10);
  auto & path = target.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = 0.5 * i;
    path[i].position.x -= 2.0 * std::clamp(t - 1.0, 0.0, 5.0);
    path[i].position.y = -std::clamp(t - 6.0, 0.0, 3.0);
  }
  objects.objects.push_back(target);
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // The initial 1 m following gap has widened to 11 m before lateral motion starts.
  EXPECT_NEAR(pet.front().second.min(), 1.1, 0.001);
}

TEST_F(ObstacleMetrics, PetKeepsAShallowEntryBeforeLongitudinalOverlap)
{
  odometry.twist.twist.linear.x = 1.0;
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = 1.0;
  }
  auto target = planning_diagnostics::test::makeObstacle(1, -5.6, -2.25, 0, 1);
  auto & path = target.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].position.y = std::min(0.0, -2.25 + 0.1 * i);
  }
  objects.objects.push_back(target);
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // Lateral overlap starts at 1.25 s. The 1.5 s prediction point lies
  // inside the corridor before the car reaches ego's starting rear at 1.6 s.
  EXPECT_NEAR(pet.front().second.min(), 1.6, 0.001);
}

TEST_F(ObstacleMetrics, RearCutInStartsBeforeReachingTheFirstEgoFootprint)
{
  // The car enters the lateral corridor at 0.074 s, before reaching the
  // starting footprint at 0.2 s. It is still moving sideways at contact.
  objects.objects = {
    test::makeObstacle(1, -6.6, -2.5, std::atan(1.0 / 6.0), std::hypot(15.0, 2.5))};
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  // The last separating axis is the car's longitudinal axis (6, 1).
  EXPECT_NEAR(ttc.front().second.min(), (29.1 - 2.0 * std::sqrt(37.0)) / 32.5, 1e-5);
  EXPECT_EQ(ttc.back().second.min(), ttc.front().second.min());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, ShallowRearCutInStillMovingAcrossTheLaneAtContact)
{
  // At 0.2 m/s lateral speed the car enters the corridor before reaching
  // the first ego footprint. Only a quarter of its width overlaps at contact.
  objects.objects = {
    test::makeObstacle(1, -19.0, -2.135, std::atan(1.0 / 75.0), std::hypot(15.0, 0.2))};
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 3.00139, 1e-5);
  EXPECT_EQ(ttc.back().second.min(), ttc.front().second.min());
}

TEST_F(ObstacleMetrics, RearCarFinishesMergingBeforeCatchingEgo)
{
  auto car = test::makeObstacle(1, -12, -2.5, 0, 15);
  auto & path = car.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].position.y = std::min(0.0, -2.5 + 1.25 * i);
  }
  // One car starts merging behind the start of the path and finishes at
  // 1 s. The other enters beside the first ego footprint and finishes at 2 s.
  // They only catch up at 1.6 s and 2.5 s, respectively.
  auto later = test::makeObstacle(2, -16.5, -4.0, 0, 15);
  auto & later_path = later.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < later_path.size(); ++i) {
    later_path[i].position.y = std::min(0.0, -4.0 + i);
  }
  objects.objects = {car, later};
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, ARearCarThatHasPassedTheCenterlineIsNoLongerCuttingIn)
{
  // The car crosses behind ego, then drifts away from the centerline at
  // 0.2 m/s. Its earlier approach does not explain contact at 4 s.
  auto car = test::makeObstacle(1, -12, 2.5, 0, 12);
  auto & path = car.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = 0.5 * i;
    path[i].position.y = std::max(2.5 - 1.5 * t, -0.5 - 0.2 * (t - 2.0));
  }
  objects.objects = {car};
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
}

TEST_F(ObstacleMetrics, RearFollowerIsAlignedAfterTheBend)
{
  // Both cars follow y = -0.12 (x - 10) after ego turns. In the initial
  // frame the follower still appears to move sideways at 1.44 m/s.
  const double yaw = -std::atan(0.12);
  for (auto & p : trajectory.points) {
    if (p.pose.position.x > 10.0) {
      p.pose.position.y = -0.12 * (p.pose.position.x - 10.0);
      p.pose.orientation.z = std::sin(yaw / 2);
      p.pose.orientation.w = std::cos(yaw / 2);
    }
  }
  objects.objects = {test::makeObstacle(1, -14.0, 2.88, yaw, std::hypot(12.0, 1.44))};
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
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
  // The rear gap closes at the difference in longitudinal speeds.
  EXPECT_NEAR(ttc.front().second.min(), 20.0 / (20.0 - 10.0 / std::hypot(1.0, 0.1)), 1e-5);
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_EQ(pet.front().first, "02000000000000000000000000000000");
  // The lane change adds travel time over the first 30 m, reducing the gap.
  EXPECT_NEAR(pet.front().second.min(), 0.6 - 3.0 * (std::hypot(1.0, 0.1) - 1.0), 0.001);
}

TEST_F(ObstacleMetrics, PetCannotUseEgoArrivalBeyondThePredictionHorizon)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 55, -3, 0, 5);
  auto & path = target.kinematics.predicted_paths.front().path;
  path.resize(7);
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].position.y += 0.5 * i;
  }
  objects.objects.push_back(target);
  evaluate();
  // Ego cannot reach the crossing before the 3 s prediction ends.
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, DensePolygonBeyondTheFrontCornerDoesNotOverlap)
{
  auto car = planning_diagnostics::test::makeObstacle(1, 2.95, 1.95, 0, 0);
  car.shape.type = Shape::POLYGON;
  for (size_t i = 0; i < 128; ++i) {
    auto & p = car.shape.footprint.points.emplace_back();
    p.x = static_cast<float>(std::cos(-2.0 * M_PI * i / 128));
    p.y = static_cast<float>(std::sin(-2.0 * M_PI * i / 128));
  }
  objects.objects = {car};
  evaluate();
  const auto overlaps = calculator.getMetric(Metric::obstacle_overlap_count);
  ASSERT_EQ(overlaps.size(), 1U);
  EXPECT_EQ(overlaps.front().second.max(), 0.0);
  // As ego moves forward, its corner reaches the polygon before its center
  // lines up with the nearest side. This is a future contact only.
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), (0.95 - std::sqrt(1.0 - 0.95 * 0.95)) / 10.0, 0.0002);
}

TEST_F(ObstacleMetrics, DensePolygonClearsTheFrontCornerBetweenSamples)
{
  // The closest corner is 1.51 / sqrt(2) m from the center, outside this
  // unit circle. Its polygon edges are each just under 5 cm long.
  auto car = test::makeObstacle(1, 7.22, -2.71, M_PI_2, 10);
  car.shape.type = Shape::POLYGON;
  for (size_t i = 0; i < 128; ++i) {
    auto & p = car.shape.footprint.points.emplace_back();
    p.x = static_cast<float>(std::cos(-2.0 * M_PI * i / 128));
    p.y = static_cast<float>(std::sin(-2.0 * M_PI * i / 128));
  }
  objects.objects = {car};
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, PetAtTheEdgeOfADensePolygon)
{
  // The closest point inside ego's corridor is the ellipse vertex at
  // (-sqrt(2), -1/sqrt(2)), not the rearmost vertex at (-2, 0).
  auto lead = planning_diagnostics::test::makeObstacle(1, 10, 1 + 1 / std::sqrt(2.0), 0, 10);
  lead.shape.type = Shape::POLYGON;
  auto & vertices = lead.shape.footprint.points;
  constexpr size_t count = 64;
  for (size_t i = 0; i < count; ++i) {
    const double angle = -2.0 * M_PI * i / count;
    auto & p = vertices.emplace_back();
    p.x = static_cast<float>(2.0 * std::cos(angle));
    p.y = static_cast<float>(std::sin(angle));
  }
  // A repeated vertex changes neither the outline nor the clearance time.
  objects.objects.push_back(lead);
  lead.object_id.uuid.front() = 2;
  vertices.insert(vertices.begin() + 4, vertices[4]);
  objects.objects.push_back(lead);
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 3U);
  for (const auto & [id, value] : pet) {
    EXPECT_NEAR(value.min(), (10.0 - 2.0 - std::sqrt(2.0)) / 10.0, 1e-5) << id;
  }
}

TEST_F(ObstacleMetrics, PetIncludesTheLeadVehicleButNotACloserRearFollower)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, -5, 0, 0, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(2, 10, 0, 0, 10));
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_EQ(pet.front().first, "02000000000000000000000000000000");
  // The front of ego arrives 6 m / (10 m/s) after the lead vehicle's rear.
  EXPECT_NEAR(pet.front().second.min(), 0.6, 1e-4);
  EXPECT_NEAR(pet.back().second.min(), 0.6, 1e-4);
}

TEST_F(ObstacleMetrics, NoPetForParallelTrafficRearFollowersOrRecedingOncomingCars)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, -18, 0, 0, 10));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(3, -8, 3, 0, 20));
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(4, -14, 0, M_PI, 8));
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, OffsetRearFollowersOnStraightAndCurvedRoads)
{
  trajectory.points.resize(81);
  for (const double curvature : {0.0, 0.025}) {
    SCOPED_TRACE(curvature);
    const auto pose_at = [curvature](double s, double offset) {
      Pose pose;
      const double yaw = s * curvature;
      pose.position.x = curvature == 0 ? s : (1 / curvature - offset) * std::sin(yaw);
      pose.position.y =
        curvature == 0 ? offset : (1 - std::cos(yaw)) / curvature + offset * std::cos(yaw);
      pose.orientation.z = std::sin(yaw / 2);
      pose.orientation.w = std::cos(yaw / 2);
      return pose;
    };
    for (size_t i = 0; i < trajectory.points.size(); ++i) {
      trajectory.points[i].pose = pose_at(i, 0);
    }
    // The rear car follows for the entire horizon at 11 m/s and catches up at 12 m/s.
    for (double speed : {11.0, 12.0}) {
      SCOPED_TRACE(speed);
      for (const double offset : {0.0, 0.1, 0.3}) {
        SCOPED_TRACE(offset);
        calculator.clearData();
        auto car = planning_diagnostics::test::makeObstacle(1, -14, offset, 0, speed);
        auto & path = car.kinematics.predicted_paths.front().path;
        path.resize(17);
        for (size_t i = 0; i < path.size(); ++i) {
          path[i] = pose_at(-14 + speed * 0.5 * i, offset);
        }
        car.kinematics.initial_pose_with_covariance.pose = path.front();
        objects.objects = {car};
        evaluate();
        EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
        EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
      }
    }
  }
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

TEST_F(ObstacleMetrics, PetIgnoresASinglePoseJumpOnAParkedCar)
{
  // The car remains just outside the ego corridor. One 20 cm lateral
  // tracking jump briefly moves it into the corridor at 0.4 m/s.
  auto target = planning_diagnostics::test::makeObstacle(1, 32, 2.1, 0, 0);
  target.kinematics.predicted_paths.front().path[2].position.y = 1.9;
  objects.objects.push_back(target);
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
}

TEST_F(ObstacleMetrics, PetUsesTheClosestApproachBetweenEgoSamples)
{
  odometry.twist.twist.linear.x = 1.0;
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = 1.0;
  }
  auto lead = planning_diagnostics::test::makeObstacle(1, 4.5, 0, 0, 1);
  // The lead's rear clears x=2.8 m at t=0.5 s. Ego's front reaches it
  // at t=0.8 s. At both surrounding ego samples the bumper gap is 0.5 m.
  lead.kinematics.predicted_paths.front().path[1].position.x = 4.8;
  objects.objects.push_back(lead);
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_NEAR(pet.front().second.min(), 0.3, 1e-4);
  EXPECT_NEAR(pet.back().second.min(), 0.3, 1e-4);
}

TEST_F(ObstacleMetrics, ContactAtAPredictionKnotBetweenEgoSamples)
{
  // At 0.4 and 0.5 s the gap is 10 cm. At the intermediate prediction
  // knot the vehicles briefly touch, so the apparent 0.01 s PET is invalid.
  auto target = planning_diagnostics::test::makeObstacle(1, 4.1, 0, 0, 10);
  auto & prediction = target.kinematics.predicted_paths.front();
  prediction.time_step.nanosec = 50000000;
  for (size_t i = 0; i < prediction.path.size(); ++i) {
    prediction.path[i].position.x = 4.1 + 0.5 * i;
  }
  prediction.path[9].position.x = 8.49;
  objects.objects.push_back(target);
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());

  calculator.clearData();
  calculator.setMetricNeed(Metric::obstacle_ttc, false);
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 0.45, 0.005);
  EXPECT_EQ(ttc.back().second.min(), ttc.front().second.min());
  // The 1 cm intrusion at 0.45 s is the binding constraint.
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.max(), 2.0 * 0.01 / (0.45 * 0.45), 0.001);
  EXPECT_EQ(drac.back().second.max(), drac.front().second.max());
  ASSERT_EQ(calculator.getMetric(Metric::obstacle_drac).size(), 2U);
}

TEST_F(ObstacleMetrics, BriefCrossingWithoutAnIntermediatePredictionKnot)
{
  const auto check = [&](double speed, double entry, double exit) {
    SCOPED_TRACE(speed);
    calculator.clearData();
    // The combined half-extents of the perpendicular vehicles are 3 m on each axis.
    objects.objects = {planning_diagnostics::test::makeObstacle(
      1, 3.0 + 10.0 * entry, 3.0 - speed * exit, M_PI_2, speed)};
    evaluate();
    const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
    ASSERT_EQ(ttc.size(), 2U);
    EXPECT_NEAR(ttc.front().second.min(), entry, 1e-5);
    const auto drac = calculator.getMetric(Metric::obstacle_drac);
    ASSERT_EQ(drac.size(), 2U);
    EXPECT_NEAR(drac.front().second.max(), 20.0 * (exit - entry) / (exit * exit), 0.002);
    EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  };
  check(10.0, 0.44, 0.46);
  // A uniform 10 ms check also misses this faster crossing.
  check(30.0, 0.443, 0.447);
}

TEST_F(ObstacleMetrics, SmallRelativeMotionCanReverseBetweenSamples)
{
  // The first segment takes 0.25 s. Under -2 m/s² the gap is
  // 0.01 - 0.25t + t², positive at both ends but negative from 0.05 to 0.20 s.
  odometry.twist.twist.linear.x = 4.25;
  for (auto & p : trajectory.points) {
    p.longitudinal_velocity_mps = 3.75;
  }
  objects.objects = {planning_diagnostics::test::makeObstacle(1, 4.01, 0, 0, 4)};
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 0.05, 1e-5);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.max(), 3.125, 0.05);
}

TEST_F(ObstacleMetrics, RollChangesTheProjectedWidthWithoutChangingYaw)
{
  trajectory.points.resize(3);
  trajectory.points[2].pose.position.x = 11.0;
  odometry.pose.pose.orientation.x = std::sin(M_PI / 36);
  odometry.pose.pose.orientation.w = std::cos(M_PI / 36);
  trajectory.points[0].pose.orientation = odometry.pose.pose.orientation;
  trajectory.points[1].pose.orientation = odometry.pose.pose.orientation;
  objects.objects = {test::makeObstacle(1, 0, 1.99, 0, 10, false)};
  evaluate();
  // After 0.1 s ego levels out over 1 s. Its projected half-width reaches
  // 0.99 m when the roll has fallen from 10 degrees to acos(0.99).
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 1.1 - std::acos(0.99) / (M_PI / 18), 1e-5);
  EXPECT_EQ(ttc.back().second.min(), ttc.front().second.min());
}

TEST_F(ObstacleMetrics, FirstPredictionSegmentStartsAtThePredictedPose)
{
  auto car = test::makeObstacle(1, 3.1, 4.6, M_PI_2, 20);
  auto & prediction = car.kinematics.predicted_paths.front();
  prediction.path.resize(2);
  prediction.time_step.nanosec = 100000000;
  prediction.path[0].position.y = 2.6;
  prediction.path[1].position.y = 4.6;
  objects.objects = {car};
  evaluate();
  // The measured position is clear. The predicted box crosses ego's
  // front corner from 0.01 to 0.02 s before returning to the measured y.
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 0.01, 1e-5);
  EXPECT_EQ(ttc.back().second.min(), ttc.front().second.min());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  const auto distance = calculator.getMetric(Metric::obstacle_distance);
  ASSERT_EQ(distance.size(), 2U);
  EXPECT_NEAR(distance.front().second.min(), std::hypot(0.1, 4.6), 1e-6);
}

TEST_F(ObstacleMetrics, RotationAloneCanSweepACornerIntoEgo)
{
  // Centers move together, 3.2 m apart. Both endpoint poses are clear,
  // but the turning box reaches 2 sin(yaw) + cos(yaw) into the gap.
  auto car = planning_diagnostics::test::makeObstacle(1, 0, 3.2, 0, 10);
  auto & path = car.kinematics.predicted_paths.front();
  path.time_step.nanosec = 100000000;
  path.path.resize(6);
  for (size_t i = 0; i < path.path.size(); ++i) {
    path.path[i].position.x = i;
  }
  path.path.back().orientation.z = std::sin(M_PI_4);
  path.path.back().orientation.w = std::cos(M_PI_4);
  objects.objects = {car};
  evaluate();
  const double yaw = std::asin(2.2 / std::sqrt(5.0)) - std::atan(0.5);
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 0.4 + 0.1 * yaw / M_PI_2, 1e-5);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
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

TEST_F(ObstacleMetrics, PetMeasuresTheGapAtTheSamePositionAlongAnObliqueCrossing)
{
  // The two centers keep the same x separation. The rear corner of the
  // crossing car reaches the ego corridor while both x velocities are 10 m/s.
  for (const double offset : {10.0, 6.0, -10.0}) {
    calculator.clearData();
    objects.objects = {
      planning_diagnostics::test::makeObstacle(1, offset, -30, M_PI_4, 10.0 * std::sqrt(2.0))};
    evaluate();
    const auto pet = calculator.getMetric(Metric::obstacle_pet);
    ASSERT_EQ(pet.size(), 2U);
    const double gap = std::abs(offset) - 2.0 - 3.0 / std::sqrt(2.0);
    EXPECT_NEAR(pet.front().second.min(), gap / 10.0, 1e-4);
  }
}

TEST_F(ObstacleMetrics, PetKeepsTheClosestPointInTheMiddleOfAnObliqueCrossing)
{
  objects.objects.push_back(
    planning_diagnostics::test::makeObstacle(1, -19.3, -31, M_PI_4, 15.0 * std::sqrt(2.0)));
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // The front-right corner crosses y=1 between the 2.0 and 2.1 s samples.
  // Its lateral projection covers ego, but the car is crossing, not following.
  const double t = (32.0 - 1.0 / std::sqrt(2.0)) / 15.0;
  const double x = -19.3 + 15.0 * t + 3.0 / std::sqrt(2.0);
  EXPECT_NEAR(pet.front().second.min(), t - (x + 2.0) / 10.0, 1e-4);
}

TEST_F(ObstacleMetrics, PetAtAnObliqueCrossingWithDifferentLongitudinalSpeeds)
{
  objects.objects.push_back(
    planning_diagnostics::test::makeObstacle(1, 30, -10, M_PI_4, std::sqrt(50.0)));
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // The minimum occurs along the upper edge of the ego corridor (y=1).
  // The crossing car's trailing edge satisfies x + y = 20 + 10t - 2 sqrt(2).
  EXPECT_NEAR(pet.front().second.min(), 1.7 - 0.2 * std::sqrt(2.0), 0.001);
}

TEST_F(ObstacleMetrics, DracChecksTheExactEndOfThePrediction)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 23, -22, M_PI_2, 10);
  auto & path = target.kinematics.predicted_paths.front();
  path.time_step.nanosec = 490000000;
  path.path.resize(6);
  for (size_t i = 0; i < path.path.size(); ++i) {
    path.path[i].position.y = -22.0 + 4.9 * i;
  }
  objects.objects.push_back(target);
  evaluate();
  // The crossing remains occupied at 2.45 s, between ego samples at 2.4 and 2.5 s.
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 2.0 * (24.5 - 20.0) / (2.45 * 2.45), 0.001);
}

TEST_F(ObstacleMetrics, ContactInsideFinalPartialPredictionStepEntersTtcAndDrac)
{
  auto target = planning_diagnostics::test::makeObstacle(1, 13.5, -13.5, M_PI_2, 10);
  auto & path = target.kinematics.predicted_paths.front();
  path.time_step.sec = 1;
  path.time_step.nanosec = 75000000;
  path.path.resize(2);
  path.path.back().position.y = -2.75;
  objects.objects.push_back(target);
  evaluate();
  // Both enter the crossing at 1.05 s. The prediction ends at 1.075 s.
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 1.05, 1e-6);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 0.5 / (1.075 * 1.075), 0.001);
}

TEST_F(ObstacleMetrics, PredictionEndsInTheMiddleOfASparseEgoSegment)
{
  trajectory.points[1].pose.position.x = 10.0;
  trajectory.points.resize(2);
  auto rear = planning_diagnostics::test::makeObstacle(1, -5, 0, 0, 20);
  auto lead = planning_diagnostics::test::makeObstacle(2, 8, 0, 0, 0);
  rear.kinematics.predicted_paths.front().path.resize(2);
  lead.kinematics.predicted_paths.front().path.resize(2);
  objects.objects = {lead, rear};
  evaluate();
  // Rear contact at 0.1 s is ignored. Ego reaches the parked car at 0.4 s.
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_EQ(ttc.front().first, "02000000000000000000000000000000");
  EXPECT_NEAR(ttc.front().second.min(), 0.4, 1e-6);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 8.0, 0.001);
}

TEST_F(ObstacleMetrics, DracKeepsTheOccupiedPathAfterFirstContactOnASparsePlan)
{
  trajectory.points.resize(2);
  trajectory.points.back().pose.position.x = 20.0;
  const auto lead = test::makeObstacle(1, 6.0, 0.0, 0.0, 6.0);
  // The critical time is 1 s for a 2 m gap and a 4 m/s closing speed.
  // It can coincide with the horizon or fall strictly inside the segment.
  for (const size_t count : {3U, 5U}) {
    calculator.clearData();
    auto car = lead;
    car.kinematics.predicted_paths.front().path.resize(count);
    objects.objects = {car};
    evaluate();
    const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
    ASSERT_EQ(ttc.size(), 2U);
    EXPECT_NEAR(ttc.front().second.min(), 0.5, 1e-6);
    const auto drac = calculator.getMetric(Metric::obstacle_drac);
    ASSERT_EQ(drac.size(), 2U);
    EXPECT_NEAR(drac.front().second.max(), 4.0, 0.001);
    EXPECT_EQ(drac.back().second.max(), drac.front().second.max());
  }
}

TEST_F(ObstacleMetrics, SparsePlanKeepsTheBrakingThresholdForACloseLeader)
{
  trajectory.points.resize(2);
  trajectory.points.back().pose.position.x = 20.0;
  auto car = test::makeObstacle(1, 4.53, 0.0, 0.0, 5.0);
  car.kinematics.predicted_paths.front().path.resize(2);
  objects.objects = {car};
  evaluate();
  // Closing at 5 m/s with 0.53 m to spare. Peak demand occurs at 0.212 s.
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.max(), 25.0 / 1.06, 0.05);
  EXPECT_EQ(drac.back().second.max(), drac.front().second.max());
}

TEST_F(ObstacleMetrics, DracUsesCurrentBumperGapDespitePlannedAcceleration)
{
  // Free-running TTC 5 s and a 10 m gap. The plan arrives earlier, but the
  // immediate, constant braking requirement still starts at 10 m/s.
  for (auto & p : trajectory.points) p.longitudinal_velocity_mps = 12.0;
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 8));
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_LT(ttc.front().second.min(), 3.0);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 0.2, 0.001);
}

TEST_F(ObstacleMetrics, DracDoesNotClampShortTtcOrRoundGapToWaypoint)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 5.25, 0, 0, 0));
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 40.0, 0.01);
}

TEST_F(ObstacleMetrics, DracForCrossingDelaysEntryUntilTheVehicleClears)
{
  // Ego enters at 20 m. The other car occupies the crossing from 1.9 to 2.5 s.
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 23, -22, M_PI_2, 10));
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 1.6, 0.01);
}

TEST_F(ObstacleMetrics, OppositeCrossingDirectionsHaveTheSameBrakingThreshold)
{
  trajectory.points.resize(81);
  for (double direction : {-1.0, 1.0}) {
    auto car =
      planning_diagnostics::test::makeObstacle(1, 39.5, -direction * 23.7, direction * M_PI_2, 6);
    auto & path = car.kinematics.predicted_paths.front();
    path.time_step.nanosec = 200000000;
    path.path.resize(41, path.path.front());
    for (size_t i = 0; i < path.path.size(); ++i) {
      path.path[i].position.x = 39.5;
      path.path[i].position.y = direction * (-23.7 + 6.0 * (i / 5.0));
    }
    objects.objects = {car};
    calculator.clearData();
    evaluate();
    // Both cars clear the near edge at s=36.5 m at t=4.45 s.
    const auto drac = calculator.getMetric(Metric::obstacle_drac);
    ASSERT_EQ(drac.size(), 2U);
    EXPECT_NEAR(drac.front().second.max(), 16.0 / (4.45 * 4.45), 1e-4) << direction;
  }
}

TEST_F(ObstacleMetrics, HeadOnConflictWithoutAFiniteBrakingSolution)
{
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 24, 0, M_PI, 10));
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 1.0, 0.01);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_EQ(drac.front().second.max(), std::numeric_limits<double>::infinity());
  EXPECT_EQ(drac.back().first, "worst");
  EXPECT_EQ(drac.back().second.max(), std::numeric_limits<double>::infinity());
}

TEST_F(ObstacleMetrics, CrossingWithOnlyTwentyCentimetersToStopHasFiniteDrac)
{
  odometry.twist.twist.linear.x = 8.0;
  for (auto & p : trajectory.points) {
    p.longitudinal_velocity_mps = 8.0;
  }
  // The car enters the lane at t=0.125 s. Its near side is 0.2 m ahead
  // of the current front bumper, so stopping requires 8² / (2 × 0.2).
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 3.2, -3.5, M_PI_2, 4));
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.max(), 160.0, 0.02);
  EXPECT_EQ(drac.back().second.max(), drac.front().second.max());
}

TEST_F(ObstacleMetrics, DracRetainsStationaryLimitForLongCrossing)
{
  // A slow cross-traffic vehicle remains in the conflict zone for over 4 s.
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 23, -2, M_PI_2, 1));
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 2.5, 0.01);
}

TEST_F(ObstacleMetrics, DracUsesStoppingPositionOfDeceleratingLeader)
{
  // The lead starts as fast as ego and brakes from 10 m/s to rest over 10 m.
  // The initial 10 m gap grows into 20 m of available stopping distance.
  auto lead = planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 10);
  auto & path = lead.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = std::min(2.0, 0.5 * i);
    path[i].position.x = 14.0 + 10.0 * t - 2.5 * t * t;
  }
  objects.objects.push_back(lead);
  calculator.setMetricNeed(Metric::obstacle_ttc, false);
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 2.5, 0.01);
}

TEST_F(ObstacleMetrics, PlannedAccelerationCanCreateTtcWithoutBrakingDemand)
{
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = 15.0;
  }
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 12));
  evaluate();
  EXPECT_FALSE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, ReverseGearUsesDirectionOfTravel)
{
  odometry.twist.twist.linear.x = -10.0;
  for (auto & point : trajectory.points) {
    point.pose.position.x *= -1.0;
    point.longitudinal_velocity_mps = -10.0;
  }
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, -14, 0, 0, 0));
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 5.0, 0.01);
}

TEST_F(ObstacleMetrics, TimedLeaderSpeedIsIndependentOfNoisyTwist)
{
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = 12.0;
  }
  auto lead = planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 8);
  lead.kinematics.initial_twist_with_covariance.twist.linear.x = 7.999;
  objects.objects.push_back(lead);
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 0.2, 0.001);
}

TEST_F(ObstacleMetrics, DracUsesOnlyTheObservedPartOfAFollowingEncounter)
{
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = 12.0;
  }
  auto lead = planning_diagnostics::test::makeObstacle(1, 14, 0, 0, 8);
  auto & path = lead.kinematics.predicted_paths.front().path;
  path.resize(13);
  objects.objects = {lead};
  evaluate();
  // At t=6 s, coasting covers 60 m and the gap boundary has reached 58 m.
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 2.0 * (60 - 58) / (6 * 6), 0.001);

  calculator.clearData();
  path.resize(9);
  objects.objects = {lead};
  evaluate();
  // The plan hits within 4 s but coasting only catches the leader after 5 s.
  EXPECT_FALSE(calculator.getMetric(Metric::obstacle_ttc).empty());
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, OccupiedPathEndpointDoesNotImplyEgoCanPass)
{
  trajectory.points.resize(21);
  for (auto & point : trajectory.points) {
    point.longitudinal_velocity_mps = std::sqrt(100.0 - 3.2 * point.pose.position.x);
  }
  objects.objects.push_back(planning_diagnostics::test::makeObstacle(1, 23, -24, M_PI_2, 10));
  evaluate();
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  // Constant deceleration from 10 to 6 m/s reaches the occupied endpoint at 2.5 s.
  EXPECT_NEAR(drac.front().second.min(), 1.6, 0.01);
}

void setUpUTurnWithCrossingBus(Trajectory & trajectory, PredictedObjects & objects)
{
  // Two 16 m straights joined by a semicircle of 16 one-meter chords.
  const double radius = 0.5 / std::sin(M_PI / 32.0);
  trajectory.points.resize(49);
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    auto & point = trajectory.points[i];
    const double s = static_cast<double>(i);
    const double yaw = M_PI * std::clamp((s - 16.0) / 16.0, 0.0, 1.0);
    point.pose.position.x = std::min({s, 16.0, 48.0 - s}) + radius * std::sin(yaw);
    point.pose.position.y = radius * (1.0 - std::cos(yaw));
    point.pose.orientation.z = std::sin(yaw / 2);
    point.pose.orientation.w = std::cos(yaw / 2);
    point.longitudinal_velocity_mps = 4.0;
  }
  // At t=8.5 s the bus occupies s=[4.75,11.25] and [36.75,43.25] simultaneously.
  // Its rear clears the return lane at t=11 s, when its center reaches y=2R+7.
  auto bus = planning_diagnostics::test::makeObstacle(1, 8, 2 * radius + 7 - 5 * 11, M_PI_2, 5);
  bus.shape.dimensions.x = 12.0;
  bus.shape.dimensions.y = 2.5;
  objects.objects.push_back(bus);
}

TEST_F(ObstacleMetrics, PetSeparatesBothLegsOfATurnCoveredByOneBus)
{
  setUpUTurnWithCrossingBus(trajectory, objects);
  odometry.twist.twist.linear.x = 3.25;
  for (auto & p : trajectory.points) {
    p.longitudinal_velocity_mps = 3.25;
  }
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_ttc).empty());
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  // Ego clears the outbound leg over 2 s before the bus enters it. On
  // the way back ego reaches s=36.75 m just after the bus clears at t=11 s.
  EXPECT_NEAR(pet.front().second.min(), 36.75 / 3.25 - 11.0, 0.001);
  EXPECT_EQ(pet.back().second.min(), pet.front().second.min());
}

TEST_F(ObstacleMetrics, UTurnBrakingDelaysReturnLaneEntryOnly)
{
  setUpUTurnWithCrossingBus(trajectory, objects);
  odometry.twist.twist.linear.x = 4.0;
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 36.75 / 4.0, 0.001);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  // The first leg is already clear. Delay arrival at s=36.75 m until t=11 s.
  EXPECT_NEAR(drac.front().second.min(), 2.0 * (4 * 11 - 36.75) / (11 * 11), 0.001);
}

TEST_F(ObstacleMetrics, UTurnCoastingBetweenOccupiedLegsNeedsNoBraking)
{
  setUpUTurnWithCrossingBus(trajectory, objects);
  odometry.twist.twist.linear.x = 3.0;
  // The plan accelerates to 4 m/s over 4 m, causing a collision on the return leg.
  for (size_t i = 0; i < 4; ++i) {
    trajectory.points[i].longitudinal_velocity_mps = std::sqrt(9.0 + 1.75 * i);
  }
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 8.0 / 7.0 + 32.75 / 4.0, 0.001);
  // Coasting clears the first leg by t=3.75 s and reaches only s=33 m by t=11 s.
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_drac).empty());
}

TEST_F(ObstacleMetrics, CurvedDeceleratingLeaderStopsInsideBend)
{
  constexpr double radius = 20.0;
  const auto pose_at = [](double s) {
    const double angle = s / radius;
    Pose pose;
    pose.position.x = radius * std::sin(angle);
    pose.position.y = radius * (1.0 - std::cos(angle));
    pose.orientation.z = std::sin(angle / 2);
    pose.orientation.w = std::cos(angle / 2);
    return pose;
  };
  trajectory.points.resize(41);
  const double chord = 2 * radius * std::sin(0.5 / radius);
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    trajectory.points[i].pose = pose_at(i);
    trajectory.points[i].longitudinal_velocity_mps = std::sqrt(100.0 - 2.0 * i * chord);
  }
  auto target = planning_diagnostics::test::makeObstacle(1, 0, 0, 0, 10);
  target.kinematics.initial_pose_with_covariance.pose = pose_at(14);
  auto & path = target.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = std::min(2.0, i * 0.5);
    path[i] = pose_at(14.0 + 10.0 * t - 2.5 * t * t);
  }
  objects.objects.push_back(target);
  evaluate();
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  // The inner corners touch when each box spans half the angle between centers.
  // The lead stops at 24 m. Account for the sampled path's chord lengths.
  const double contact_arc = 24 - 2 * radius * std::atan2(2.0, radius - 1.0);
  EXPECT_NEAR(ttc.front().second.min(), 10 - std::sqrt(100 - 2 * contact_arc * chord), 0.001);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 50.0 / (contact_arc * chord), 0.002);
}

TEST_F(ObstacleMetrics, CurvedPlanUsesTravelDistanceAndChangingSpeedForCrossTraffic)
{
  // A quarter turn with 32 one-meter chords followed by a northbound tangent.
  constexpr double turn_length = 32.0;
  const double radius = 0.5 / std::sin(M_PI_4 / turn_length);
  trajectory.points.resize(51);
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    auto & point = trajectory.points[i];
    const double s = static_cast<double>(i);
    const double yaw = M_PI_2 * std::min(s / turn_length, 1.0);
    point.pose.position.x = radius * std::sin(yaw);
    point.pose.position.y = radius * (1.0 - std::cos(yaw)) + std::max(0.0, s - turn_length);
    point.pose.orientation.z = std::sin(yaw / 2);
    point.pose.orientation.w = std::cos(yaw / 2);
    point.longitudinal_velocity_mps = std::sqrt(100.0 - s);
  }
  objects.objects.push_back(
    planning_diagnostics::test::makeObstacle(1, radius - 45.0, radius + 10.5, 0, 10));
  evaluate();

  // Cross traffic occupies s = [39.5, 45.5] m from 4.2 to 4.8 s. With planned
  // acceleration -0.5 m/s², solve 10t - 0.25t² = 39.5 m for first contact.
  const auto ttc = calculator.getMetric(Metric::obstacle_ttc);
  ASSERT_EQ(ttc.size(), 2U);
  EXPECT_NEAR(ttc.front().second.min(), 2.0 * (10.0 - std::sqrt(60.5)), 0.001);
  // Braking from now must delay arrival at s = 39.5 m until the crossing clears.
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  ASSERT_EQ(drac.size(), 2U);
  EXPECT_NEAR(drac.front().second.min(), 2.0 * (48.0 - 39.5) / (4.8 * 4.8), 0.001);
}
}  // namespace
}  // namespace planning_diagnostics
