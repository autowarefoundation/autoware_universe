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

#include "obstacle_metrics_fixture.hpp"

#include <algorithm>
#include <limits>

namespace planning_diagnostics
{
namespace
{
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
