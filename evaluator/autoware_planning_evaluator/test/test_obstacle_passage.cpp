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

namespace planning_diagnostics
{
namespace
{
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

TEST_F(ObstacleMetrics, LateDepartureDoesNotTurnOffsetFollowingIntoACrossing)
{
  // A follower closes to 2.3 cm, then drops back to a 6 m gap before
  // leaving the lane. Only the departure should contribute to PET.
  auto car = test::makeObstacle(1, -14.0, 0.3, 0.0, 12.0);
  auto & path = car.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = 0.5 * i;
    const double gap =
      10.0 - 9.977 * std::min(t / 5.0, 1.0) + 5.977 * std::clamp((t - 5.0) / 2.0, 0.0, 1.0);
    path[i].position.x = 10.0 * t - 4.0 - gap;
    path[i].position.y = 0.3 + std::max(0.0, t - 8.0);
  }
  objects.objects = {car};
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_NEAR(pet.front().second.min(), 0.6, 0.001);
  EXPECT_NEAR(pet.back().second.min(), 0.6, 0.001);
}

TEST_F(ObstacleMetrics, DepartureAtThePathEdgeRetainsEarlierClosePass)
{
  // The other center remains outside the ego footprint. It only clips the
  // corridor, so widening the longitudinal gap must not erase the close pass.
  auto car = test::makeObstacle(1, -5.0, 1.3, 0.0, 10.0);
  auto & path = car.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = 0.5 * i;
    path[i].position.x -= std::clamp(t - 2.0, 0.0, 4.0);
    path[i].position.y += std::max(0.0, t - 7.0);
  }
  objects.objects = {car};
  evaluate();
  const auto pet = calculator.getMetric(Metric::obstacle_pet);
  ASSERT_EQ(pet.size(), 2U);
  EXPECT_NEAR(pet.front().second.min(), 0.1, 0.001);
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

void setCircularFootprint(PredictedObject & car)
{
  car.shape.type = Shape::POLYGON;
  for (size_t i = 0; i < 128; ++i) {
    auto & p = car.shape.footprint.points.emplace_back();
    p.x = static_cast<float>(std::cos(-2.0 * M_PI * i / 128));
    p.y = static_cast<float>(std::sin(-2.0 * M_PI * i / 128));
  }
}

TEST_F(ObstacleMetrics, DensePolygonBeyondTheFrontCornerDoesNotOverlap)
{
  auto car = planning_diagnostics::test::makeObstacle(1, 2.95, 1.95, 0, 0);
  setCircularFootprint(car);
  objects.objects = {car};
  evaluate();
  expectOverlap(0.0);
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
  setCircularFootprint(car);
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
}  // namespace
}  // namespace planning_diagnostics
