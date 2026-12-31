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

#include <chrono>

namespace planning_diagnostics
{
namespace
{
// Run explicitly on a release build. Shared CI runners cannot guarantee a wall-clock budget.
TEST_F(ObstacleMetrics, DISABLED_OneHundredObjectsWithinOneCycle)
{
  trajectory.points.resize(81);
  for (uint8_t id = 1; id <= 100; ++id) {
    const double x = 12.0 + 4.0 * (id % 16);
    // 13 simultaneous crossings, 12 later crossings and 75 parallel vehicles.
    const bool crossing = id <= 25;
    const double y = crossing ? -5.0 * (x / 10.0 + (id <= 13 ? 0.0 : 2.0)) : 3.5 * (1 + id % 3);
    auto target = test::makeObstacle(id, x, y, crossing ? M_PI_2 : 0.0, 5.0);
    target.kinematics.predicted_paths.front().path.resize(17);
    objects.objects.push_back(target);
  }
  evaluate();
  ASSERT_EQ(calculator.getMetric(Metric::obstacle_ttc).size(), 14U);
  using Clock = std::chrono::steady_clock;
  for (int i = 0; i < 10; ++i) {
    calculator.clearData();
    const auto start = Clock::now();
    evaluate();
    const auto elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    EXPECT_LT(elapsed, 100.0) << "cycle " << i;
  }
}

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
  expectOverlap(2);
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
  expectOverlap(1.0);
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
  expectTtc(0.45, 0.005);
  const auto drac = calculator.getMetric(Metric::obstacle_drac);
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());

  calculator.clearData();
  calculator.setMetricNeed(Metric::obstacle_ttc, false);
  evaluate();
  EXPECT_TRUE(calculator.getMetric(Metric::obstacle_pet).empty());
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
  expectTtc(0.01, 1e-5);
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
}  // namespace
}  // namespace planning_diagnostics
