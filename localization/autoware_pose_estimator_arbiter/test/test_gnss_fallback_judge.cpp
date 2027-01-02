// Copyright 2026 Autoware Foundation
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

#include "switch_rule/gnss_fallback_judge.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace autoware::pose_estimator_arbiter::switch_rule
{
using State = GnssFallbackJudge::State;

// Simulates the inputs at 10 Hz: the vehicle drives along x, and GNSS has an offset from it
class GnssFallbackJudgeTest : public ::testing::Test
{
protected:
  State run(const double duration_sec, const bool with_ndt, const bool with_gnss = true)
  {
    const int steps = static_cast<int>(std::lround(duration_sec / dt));
    for (int i = 0; i < steps; ++i) {
      step(with_ndt, with_gnss);
    }
    return judge.state();
  }

  State step(const bool with_ndt, const bool with_gnss = true)
  {
    now += dt;
    x += speed * dt;
    if (with_ndt) judge.on_ndt_pose(now);
    if (with_gnss) judge.on_gnss_pose(now, now - gnss_delay, make_gnss_pose());
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    judge.on_localization_pose(now, pose);
    return judge.update(now);
  }

  [[nodiscard]] geometry_msgs::msg::PoseWithCovariance make_gnss_pose() const
  {
    geometry_msgs::msg::PoseWithCovariance gnss;
    gnss.pose.position.x = x - speed * gnss_delay + gnss_offset_x;
    gnss.pose.orientation.z = std::sin(gnss_offset_yaw_deg * M_PI / 360.0);
    gnss.pose.orientation.w = std::cos(gnss_offset_yaw_deg * M_PI / 360.0);
    gnss.covariance[0] = gnss.covariance[7] = stddev_xy * stddev_xy;
    gnss.covariance[14] = stddev_z * stddev_z;
    gnss.covariance[35] = std::pow(stddev_yaw_deg * M_PI / 180.0, 2);
    return gnss;
  }

  static constexpr double dt = 0.1;
  double now{100.0};
  double x{0.0};
  double speed{0.0};
  double gnss_delay{0.0};
  double gnss_offset_x{0.1};
  double gnss_offset_yaw_deg{0.5};
  double stddev_xy{0.03};
  double stddev_z{0.07};
  double stddev_yaw_deg{0.2};
  GnssFallbackJudge judge{GnssFallbackParam{}};
};

TEST_F(GnssFallbackJudgeTest, unavailable_without_any_input)
{
  EXPECT_EQ(judge.update(now), State::UNAVAILABLE);
}

TEST_F(GnssFallbackJudgeTest, ndt_has_priority_over_good_gnss)
{
  EXPECT_EQ(run(10.0, true), State::NDT);
}

TEST_F(GnssFallbackJudgeTest, short_ndt_loss_is_ignored)
{
  run(2.0, true);
  EXPECT_EQ(run(0.4, false), State::NDT);
  EXPECT_EQ(run(1.0, true), State::NDT);
}

TEST_F(GnssFallbackJudgeTest, gnss_replaces_lost_ndt)
{
  run(2.0, true);
  EXPECT_EQ(run(0.7, false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, gnss_is_not_used_until_ndt_confirms_it)
{
  // The initial pose comes from GNSS, so they agree even if GNSS is wrong
  gnss_offset_x = 0.0;
  EXPECT_EQ(run(5.0, false), State::UNAVAILABLE);

  // NDT is not stable yet
  run(0.5, true);
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);

  run(2.0, true);
  EXPECT_EQ(run(1.0, false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, gnss_that_disagrees_with_ndt_is_not_confirmed)
{
  gnss_offset_x = 1.0;
  run(5.0, true);
  run(1.0, false);
  gnss_offset_x = 0.0;  // e.g. the localization result has drifted towards GNSS
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);
}

TEST_F(GnssFallbackJudgeTest, gnss_has_to_be_confirmed_again_after_a_reset)
{
  run(2.0, true);
  ASSERT_EQ(run(1.0, false), State::GNSS);
  judge.reset();
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);
  run(2.0, true);
  EXPECT_EQ(run(1.0, false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, ndt_is_trusted_again_only_after_the_recovery_time)
{
  run(2.0, true);
  run(1.0, false);
  EXPECT_EQ(run(0.8, true), State::GNSS);
  EXPECT_EQ(run(0.5, true), State::NDT);
}

TEST_F(GnssFallbackJudgeTest, recovery_time_restarts_after_a_new_loss)
{
  run(2.0, true);
  run(1.0, false);
  run(0.8, true);
  run(0.7, false);
  EXPECT_EQ(run(0.8, true), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, unstable_ndt_is_used_if_gnss_gets_lost)
{
  run(2.0, true);
  run(1.0, false);
  ASSERT_EQ(run(0.3, true), State::GNSS);
  stddev_xy = 0.5;
  EXPECT_EQ(step(true), State::NDT);
}

TEST_F(GnssFallbackJudgeTest, unavailable_if_gnss_gets_lost_during_the_fallback)
{
  run(2.0, true);
  ASSERT_EQ(run(1.0, false), State::GNSS);
  EXPECT_EQ(run(0.7, false, false), State::UNAVAILABLE);
}

TEST_F(GnssFallbackJudgeTest, inaccurate_gnss_is_rejected)
{
  run(2.0, true);
  stddev_xy = 0.11;
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);
  stddev_xy = 0.03;
  stddev_z = 0.21;
  EXPECT_EQ(step(false), State::UNAVAILABLE);
  stddev_z = 0.07;
  stddev_yaw_deg = 0.31;
  EXPECT_EQ(step(false), State::UNAVAILABLE);
  stddev_yaw_deg = 0.2;
  EXPECT_EQ(step(false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, gnss_without_covariance_is_rejected)
{
  run(2.0, true);
  stddev_yaw_deg = 0.0;  // e.g. a receiver that does not measure the heading
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);
  stddev_yaw_deg = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(step(false), State::UNAVAILABLE);
}

TEST_F(GnssFallbackJudgeTest, delayed_gnss_is_compared_at_its_own_time)
{
  speed = 14.0;
  gnss_delay = 0.2;  // the vehicle travels 2.8 m
  run(2.0, true);
  EXPECT_EQ(run(1.0, false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, gnss_older_than_the_localization_results_is_rejected)
{
  run(2.0, true);
  gnss_delay = 2.0;
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);
}

TEST_F(GnssFallbackJudgeTest, gnss_far_from_the_localization_result_is_rejected)
{
  run(2.0, true);
  gnss_offset_x = 0.6;
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);
  gnss_offset_x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(step(false), State::UNAVAILABLE);
  gnss_offset_x = 0.1;
  gnss_offset_yaw_deg = -2.5;
  EXPECT_EQ(step(false), State::UNAVAILABLE);
  gnss_offset_yaw_deg = 0.5;
  EXPECT_EQ(step(false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, distance_without_ndt_is_limited)
{
  speed = 5.0;
  run(2.0, true);
  EXPECT_EQ(run(15.0, false), State::GNSS);
  EXPECT_EQ(run(10.0, false), State::UNAVAILABLE);

  // A short recovery does not restart the distance
  EXPECT_EQ(run(0.3, true), State::NDT);
  EXPECT_EQ(run(1.0, false), State::UNAVAILABLE);

  // A full recovery does
  EXPECT_EQ(run(2.0, true), State::NDT);
  EXPECT_EQ(run(1.0, false), State::GNSS);
}

TEST_F(GnssFallbackJudgeTest, standstill_does_not_consume_the_distance)
{
  run(2.0, true);
  EXPECT_EQ(run(600.0, false), State::GNSS);
  EXPECT_DOUBLE_EQ(judge.fallback_distance(), 0.0);
}
}  // namespace autoware::pose_estimator_arbiter::switch_rule
