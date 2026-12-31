// Copyright 2025 Tier IV, Inc.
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

#include "planning_evaluator_fixture.hpp"

#include <algorithm>
#include <limits>

TEST_F(EvalTest, TestObstacleDistance)
{
  setTargetMetric(planning_diagnostics::Metric::obstacle_distance, "/worst");
  Objects objs;
  autoware_perception_msgs::msg::PredictedObject obj;
  obj.kinematics.initial_pose_with_covariance.pose.position.x = 4.0;
  obj.kinematics.initial_pose_with_covariance.pose.position.y = 0.0;
  objs.objects.push_back(obj);
  publishObjects(objs);

  publishEgoPose(0.0, 0.0, 0.0, 1.0, 0.0);
  Trajectory t = makeTrajectory({{0.0, 0.0}, {1.0, 0.0}});
  EXPECT_LE(publishTrajectoryAndGetMetric(t), 3.0);  // considering the vehicle and object shape, <
                                                     // the distance is smaller than 4-1=3

  Trajectory t2 = makeTrajectory({{0.0, 0.0}, {2.0, 0.0}, {4.0, 0.0}, {6.0, 0.0}});
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(t2), 0.0);
}

TEST_F(EvalTest, TestObstacleTTC)
{
  setTargetMetric(planning_diagnostics::Metric::obstacle_ttc, "/worst");
  publishEgoPose(0.01, 0.0, 0.0, 1.0, 0.0);  // Start near the second trajectory point.

  // Ego already overlaps one car. A faster car catches up from behind at the x = 1 m sample.
  // Only the two parked cars ahead should compete for the earliest future TTC.
  Objects objs;
  objs.header.frame_id = "map";
  const auto overlapping = planning_diagnostics::test::makeObstacle(1, 0.0, 0.0, 0.0, 0.0);
  const auto rear = planning_diagnostics::test::makeObstacle(2, -6.0, 0.0, 0.0, 6.0);
  const auto near_car = planning_diagnostics::test::makeObstacle(3, 9.0, 0.0, 0.0, 0.0);
  const auto far_car = planning_diagnostics::test::makeObstacle(4, 14.0, 0.0, 0.0, 0.0);
  objs.objects = {overlapping, rear, near_car, far_car};
  publishObjects(objs);

  Trajectory t = makeTrajectory(
    {{-5.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {5.0, 0.0, 0.0}, {10.0, 0.0, 0.0}});
  for (auto & p : t.points) {
    p.longitudinal_velocity_mps = 1.0;
  }
  // Moving a waypoint must not shift the time at which the bumpers meet.
  const double gap = 9.0 - 2.0 - vehicle_info_.max_longitudinal_offset_m - 0.01;
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), gap, epsilon);
  t.points[3].pose.position.x = 4.0;
  EXPECT_NEAR(publishTrajectoryAndGetMetric(t), gap, epsilon);
}

TEST_F(EvalTest, WorstTtcAndDracIncludeContactBetweenTrajectoryPoints)
{
  constexpr double speed = 10.0;
  auto trajectory = makeStraightTrajectory(speed);
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    trajectory.points[i].pose.position.x = i;
  }
  // Contact only from 0.44 to 0.46 s, between the 4 m and 5 m waypoints.
  const double x = vehicle_info_.max_longitudinal_offset_m + 1.0 + 4.4;
  const double y = vehicle_info_.vehicle_width_m / 2.0 + 2.0 - 4.6;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {planning_diagnostics::test::makeObstacle(1, x, y, M_PI_2, speed)};
  publishEgoPose(0, 0, 0, speed, 0);
  publishObjects(objs);
  setTargetMetric(planning_diagnostics::Metric::obstacle_ttc, "/worst");
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), 0.44, 1e-5);
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishObjects(objs);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), 2 * 0.2 / (0.46 * 0.46), 0.002);
}

TEST_F(EvalTest, WorstTtcRetainsCollisionWhileEgoChangesLanes)
{
  constexpr double speed = 10.0;
  auto trajectory = makeStraightTrajectory(speed);
  for (auto & p : trajectory.points) {
    p.pose.position.y = std::min(3.0, p.pose.position.x * 0.1);
  }
  Objects objs;
  objs.header.frame_id = "map";
  // The car in the original lane catches up first. Ego also cuts in front
  // of a car in the destination lane, before reaching a parked car there.
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, -8.0, 0.0, 0.0, 20.0),
    planning_diagnostics::test::makeObstacle(2, -23.0, 3.0, 0.0, 20.0),
    planning_diagnostics::test::makeObstacle(3, 35.0, 3.0, 0.0, 0.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_ttc, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  const double gap = 23.0 - 2.0 - vehicle_info_.rear_overhang_m;
  const double closing_speed = 20.0 - speed / std::hypot(1.0, 0.1);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), gap / closing_speed, 1e-5);
}

TEST_F(EvalTest, TestObstacleOverlapCount)
{
  // Two cars overlap opposite ends of ego at t = 0. The parked car ahead only overlaps later.
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, -2.3, 0.0, 0.0, 0.0),
    planning_diagnostics::test::makeObstacle(2, 4.5, 0.0, 0.0, 0.0),
    planning_diagnostics::test::makeObstacle(3, 15.0, 0.0, 0.0, 0.0)};

  setTargetMetric(planning_diagnostics::Metric::obstacle_overlap_count, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, 5.0, 0.0);
  publishObjects(objs);
  EXPECT_DOUBLE_EQ(publishTrajectoryAndGetMetric(makeStraightTrajectory(5.0)), 2.0);
}

TEST_F(EvalTest, TestObstaclePET)
{
  // The first car clears the crossing before ego arrives. The second collides with ego
  // around 1.3 s and must not contribute a smaller PET from its earlier samples.
  constexpr double ego_speed = 5.0;
  constexpr double crossing_speed = 10.0;
  const auto crossing =
    planning_diagnostics::test::makeObstacle(1, 20.0, -10.0, M_PI_2, crossing_speed);
  const auto colliding =
    planning_diagnostics::test::makeObstacle(2, 12.0, -13.0, M_PI_2, crossing_speed);
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {crossing, colliding};

  const double t_ego_arrive =
    (20.0 - vehicle_info_.max_longitudinal_offset_m - crossing.shape.dimensions.y / 2.0) /
    ego_speed;
  const double t_obstacle_leave =
    (10.0 + vehicle_info_.vehicle_width_m / 2.0 + crossing.shape.dimensions.x / 2.0) /
    crossing_speed;
  const double expected_pet = t_ego_arrive - t_obstacle_leave;

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, ego_speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(ego_speed)), expected_pet, 0.05);
}

TEST_F(EvalTest, WorstPetIncludesTheLeadCarButNotTheCloserRearFollower)
{
  constexpr double speed = 5.0;
  constexpr double half_length = 2.0;
  const double forward = vehicle_info_.max_longitudinal_offset_m + half_length;
  const double behind = vehicle_info_.rear_overhang_m + half_length;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, -behind - 1.0, 0, 0, speed),
    planning_diagnostics::test::makeObstacle(2, forward + 3.0, 0, 0, speed),
    planning_diagnostics::test::makeObstacle(3, forward + 9.0, 0, 0, speed)};

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // Of the two vehicles ahead, the nearer one leaves a 3 m gap.
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), 3.0 / speed, 0.001);
}

TEST_F(EvalTest, WorstPetIncludesAPredictionPointBetweenEgoSamples)
{
  constexpr double speed = 1.0;
  const double offset = vehicle_info_.max_longitudinal_offset_m + 2.0;
  auto lead = planning_diagnostics::test::makeObstacle(1, offset + 0.5, 0, 0, speed);
  lead.kinematics.predicted_paths.front().path[1].position.x = offset + 0.8;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {lead, planning_diagnostics::test::makeObstacle(2, offset + 0.4, 0, 0, speed)};
  auto traj = makeStraightTrajectory(speed);
  for (size_t i = 0; i < traj.points.size(); ++i) {
    traj.points[i].pose.position.x = static_cast<double>(i);
  }

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // At 0.5 s the first vehicle leaves a 0.3 m gap, below the other's 0.4 m.
  EXPECT_NEAR(publishTrajectoryAndGetMetric(traj), 0.3, 0.001);
}

TEST_F(EvalTest, WorstPetIncludesCrossTrafficArrivingAfterEgo)
{
  constexpr double ego_speed = 5.0;
  constexpr double crossing_speed = 10.0;
  const auto ego_first =
    planning_diagnostics::test::makeObstacle(1, 10.0, -32.0, M_PI_2, crossing_speed);
  const auto object_first =
    planning_diagnostics::test::makeObstacle(2, 20.0, -10.0, M_PI_2, crossing_speed);
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {ego_first, object_first};

  // Ego clears the first crossing about 0.49 s before the car arrives.
  // At the second crossing the car clears about 1.75 s before ego arrives.
  const double ego_exit =
    (10.0 + ego_first.shape.dimensions.y / 2.0 + vehicle_info_.rear_overhang_m) / ego_speed;
  const double object_entry =
    (32.0 - ego_first.shape.dimensions.x / 2.0 - vehicle_info_.vehicle_width_m / 2.0) /
    crossing_speed;

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, ego_speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(ego_speed)), object_entry - ego_exit,
    0.05);
}

TEST_F(EvalTest, WorstPetIgnoresTailgatingAfterAnOffCenterMerge)
{
  constexpr double speed = 10.0;
  const double behind = vehicle_info_.rear_overhang_m + 2.0;
  const double ahead = vehicle_info_.max_longitudinal_offset_m + 2.0;
  auto merging = planning_diagnostics::test::makeObstacle(1, -behind - 6.0, -3, 0, speed);
  merging.shape.dimensions.y = vehicle_info_.vehicle_width_m;
  auto & path = merging.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    const double t = 0.5 * i;
    path[i].position.y = std::min(-0.01, t - 3.0);
    path[i].position.x += 2.5 * std::clamp(t - 3.5, 0.0, 2.0);
  }
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {merging, planning_diagnostics::test::makeObstacle(2, ahead + 4, 0, 0, speed)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // The leader's 0.4 s beats the merge's 0.6 s. Later tailgating would give 0.1 s.
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), 0.4, 0.001);
}

TEST_F(EvalTest, WorstPetIncludesShallowCutInWithSharedDownstreamPath)
{
  constexpr double speed = 5.0;
  const double lead = vehicle_info_.max_longitudinal_offset_m + 2.0 + 1.5;
  auto merging = planning_diagnostics::test::makeObstacle(1, lead, -3.0, 0.0, speed);
  // Shift laterally over 2.5 s (13.5 degrees), then follow ego's path for over 5 m.
  auto & path = merging.kinematics.predicted_paths.front().path;
  for (size_t i = 0; i < path.size(); ++i) {
    path[i].position.y = i < 5 ? -3.0 + 0.6 * i : 0.0;
  }
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {merging, planning_diagnostics::test::makeObstacle(2, 10.0, -32.0, M_PI_2, 10.0)};

  // After the cut-in a 1.5 m bumper gap at 5 m/s gives 0.30 s at each shared
  // position. The other crossing has a larger gap of about 0.49 s.
  const double contact_offset =
    vehicle_info_.max_longitudinal_offset_m + merging.shape.dimensions.x / 2.0;
  const double expected_pet = (lead - contact_offset) / speed;

  setTargetMetric(planning_diagnostics::Metric::obstacle_pet, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), expected_pet, 0.05);
}

TEST_F(EvalTest, TestObstacleDRAC)
{
  constexpr double ego_speed = 10.0;
  constexpr double lead_speed = 5.0;
  constexpr double lead_x = 20.0;
  const auto lead = planning_diagnostics::test::makeObstacle(1, lead_x, 0.0, 0.0, lead_speed);
  const auto rear = planning_diagnostics::test::makeObstacle(2, -8.0, 0.0, 0.0, 20.0);
  const auto farther_lead = planning_diagnostics::test::makeObstacle(3, 30.0, 0.0, 0.0, lead_speed);
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {rear, lead, farther_lead};

  // The rear car catches ego first, but only the lead cars require ego to brake.
  // DRAC uses the initial distance between the two bumpers.
  const double initial_gap =
    lead_x - lead.shape.dimensions.x / 2.0 - vehicle_info_.max_longitudinal_offset_m;
  const double expected_drac = std::pow(ego_speed - lead_speed, 2) / (2.0 * initial_gap);

  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, ego_speed, 0.0);
  publishObjects(objs);
  EXPECT_NEAR(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(ego_speed)), expected_drac, 0.01);
}

TEST_F(EvalTest, WorstDracIsInfiniteForAnUnavoidableHeadOnConflict)
{
  constexpr double speed = 10.0;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {planning_diagnostics::test::makeObstacle(1, 24.0, 0.0, M_PI, speed)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  EXPECT_EQ(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)),
    std::numeric_limits<double>::infinity());
}

class PerObjectEvalTest : public EvalTest
{
protected:
  void SetUp() override
  {
    options_.append_parameter_override("obstacle.worst_only", false);
    EvalTest::SetUp();
  }
};

TEST_F(PerObjectEvalTest, DracPublishesInfForTheObjectAndWorstInTheSameFrame)
{
  constexpr double speed = 10.0;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(1, 24.0, 0.0, M_PI, speed),
    planning_diagnostics::test::makeObstacle(2, 16.0, 0.0, 0.0, 0.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  ASSERT_EQ(
    publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)),
    std::numeric_limits<double>::infinity());

  const auto & metrics = latest_metrics_->metric_array;
  for (const auto * name :
       {"obstacle_drac/01000000000000000000000000000000", "obstacle_drac/worst"}) {
    const auto it = std::find_if(
      metrics.begin(), metrics.end(), [name](const auto & metric) { return metric.name == name; });
    ASSERT_NE(it, metrics.end()) << name;
    EXPECT_EQ(it->value, "inf") << name;
  }
}

TEST_F(EvalTest, WorstDracDistinguishesLargeFiniteBrakingFromNoSolution)
{
  constexpr double speed = 10.0;
  const auto trajectory = makeStraightTrajectory(speed);
  const double x = vehicle_info_.max_longitudinal_offset_m + 2.0 + 1.25;
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {planning_diagnostics::test::makeObstacle(1, x, 0.0, 0.0, 0.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  // Stopping within the 1.25 m gap takes 40 m/s².
  EXPECT_NEAR(publishTrajectoryAndGetMetric(trajectory), 40.0, 0.01);

  objs.objects.push_back(planning_diagnostics::test::makeObstacle(2, 24.0, 0.0, M_PI, speed));
  publishObjects(objs);
  EXPECT_EQ(publishTrajectoryAndGetMetric(trajectory), std::numeric_limits<double>::infinity());
}

TEST(DracOutput, InfiniteFramesSurviveJsonSerializationAndPreserveTheFiniteMinimum)
{
  using planning_diagnostics::OutputMetric;
  constexpr auto metric = OutputMetric::obstacle_drac;
  planning_diagnostics::MetricsAccumulator summary;
  const auto record = [&](double value) {
    autoware_utils::Accumulator<double> worst;
    worst.add(value);
    summary.accumulate(metric, worst);
  };
  const auto read = [&]() { return nlohmann::json::parse(summary.getOutputJson(metric).dump()); };
  record(std::numeric_limits<double>::infinity());
  record(std::numeric_limits<double>::infinity());
  const auto only_infinite = read();
  const nlohmann::json expected_only_infinite = {
    {"min", "inf"}, {"max", "inf"}, {"mean", "inf"}, {"count", 2}};
  for (const auto & [key, value] : expected_only_infinite.items()) {
    EXPECT_EQ(only_infinite.at(key), value) << key;
  }

  summary.accumulate(metric, 40.0);
  summary.accumulate(metric, std::numeric_limits<double>::infinity());
  summary.accumulate(metric, 1.5);
  const auto mixed = read();
  const nlohmann::json expected_mixed = {
    {"min", 1.5}, {"max", "inf"}, {"mean", "inf"}, {"count", 5}};
  for (const auto & [key, value] : expected_mixed.items()) {
    EXPECT_EQ(mixed.at(key), value) << key;
  }
}

TEST(DracOutput, FiniteFramesKeepNumericStatistics)
{
  constexpr auto metric = planning_diagnostics::OutputMetric::obstacle_drac;
  planning_diagnostics::MetricsAccumulator summary;
  summary.accumulate(metric, 1.5);
  summary.accumulate(metric, 40.0);
  const auto result = nlohmann::json::parse(summary.getOutputJson(metric).dump());
  const nlohmann::json expected_result = {
    {"min", 1.5}, {"max", 40.0}, {"mean", 20.75}, {"count", 2}};
  for (const auto & [key, value] : expected_result.items()) {
    EXPECT_EQ(result.at(key), value) << key;
  }
}

TEST_F(EvalTest, WorstDracIncludesTheLastPartialPredictionStep)
{
  constexpr double speed = 10.0;
  constexpr double entry = 20.0;
  const double x = entry + vehicle_info_.max_longitudinal_offset_m + 1.0;
  auto crossing = planning_diagnostics::test::makeObstacle(1, x, -22.0, M_PI_2, speed);
  auto & path = crossing.kinematics.predicted_paths.front();
  path.time_step.nanosec = 487000000;
  path.path.resize(6);
  for (size_t i = 0; i < path.path.size(); ++i) {
    path.path[i].position.y = -22.0 + 4.87 * i;
  }
  Objects objs;
  objs.header.frame_id = "map";
  objs.objects = {
    planning_diagnostics::test::makeObstacle(2, 20.0, 0.0, 0.0, 5.0), crossing,
    planning_diagnostics::test::makeObstacle(3, -8.0, 0.0, 0.0, 20.0)};
  setTargetMetric(planning_diagnostics::Metric::obstacle_drac, "/worst");
  publishEgoPose(0.0, 0.0, 0.0, speed, 0.0);
  publishObjects(objs);
  constexpr double end = 2.435;
  const double expected = 2.0 * (speed * end - entry) / (end * end);
  EXPECT_NEAR(publishTrajectoryAndGetMetric(makeStraightTrajectory(speed)), expected, 0.001);
}
