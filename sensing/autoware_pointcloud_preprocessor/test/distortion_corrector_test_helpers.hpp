// Copyright 2026 TIER IV, Inc.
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

#ifndef DISTORTION_CORRECTOR_TEST_HELPERS_HPP_
#define DISTORTION_CORRECTOR_TEST_HELPERS_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/time.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

inline Eigen::Isometry3d to_isometry(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & translation = transform.transform.translation;
  const auto & rotation = transform.transform.rotation;
  return Eigen::Translation3d(translation.x, translation.y, translation.z) *
         Eigen::Quaterniond(rotation.w, rotation.x, rotation.y, rotation.z);
}

/// The first sample stamped at or after `time_ns`, or the last sample if there is none.
template <typename SampleT>
const SampleT & sample_at(const std::deque<SampleT> & samples, std::int64_t time_ns)
{
  const auto it = std::find_if(samples.begin(), samples.end(), [time_ns](const auto & sample) {
    return rclcpp::Time(sample.header.stamp).nanoseconds() >= time_ns;
  });
  return it != samples.end() ? *it : samples.back();
}

/// The poses of the base frame at the times `offsets_ns` after `start`, relative to its pose at
/// `start`. `offsets_ns` must ascend. The motion is integrated in steps of a microsecond, with no
/// code shared with the corrector.
inline std::vector<Eigen::Isometry3d> integrate_reference_motion(
  const std::deque<geometry_msgs::msg::TwistStamped> & twists,
  const std::deque<geometry_msgs::msg::Vector3Stamped> & angular_velocities, bool is_planar,
  const rclcpp::Time & start, const std::vector<std::uint32_t> & offsets_ns)
{
  constexpr std::int64_t step_ns = 1000;
  constexpr double step_sec = 1e-9 * static_cast<double>(step_ns);

  std::vector<Eigen::Isometry3d> poses;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  std::int64_t time_ns = start.nanoseconds();
  for (const auto offset_ns : offsets_ns) {
    for (; time_ns < start.nanoseconds() + offset_ns; time_ns += step_ns) {
      const auto & twist = sample_at(twists, time_ns + step_ns).twist;
      Eigen::Vector3d linear(twist.linear.x, twist.linear.y, twist.linear.z);
      Eigen::Vector3d angular(twist.angular.x, twist.angular.y, twist.angular.z);
      if (!angular_velocities.empty()) {
        const auto & vector = sample_at(angular_velocities, time_ns + step_ns).vector;
        angular = Eigen::Vector3d(vector.x, vector.y, vector.z);
      }
      if (is_planar) {
        linear = Eigen::Vector3d(linear.x(), 0.0, 0.0);
        angular = Eigen::Vector3d(0.0, 0.0, angular.z());
      }

      pose.translate(linear * step_sec);
      if (!angular.isZero()) {
        pose.rotate(Eigen::AngleAxisd(angular.norm() * step_sec, angular.normalized()));
      }
    }
    poses.push_back(pose);
  }
  return poses;
}

/// The points of `pointcloud`, with point `i` of the result taken from point `order[i]`.
inline std::vector<std::uint8_t> gather_points(
  const sensor_msgs::msg::PointCloud2 & pointcloud, const std::vector<std::size_t> & order)
{
  std::vector<std::uint8_t> gathered(pointcloud.data.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    std::copy_n(
      pointcloud.data.begin() + order[i] * pointcloud.point_step, pointcloud.point_step,
      gathered.begin() + i * pointcloud.point_step);
  }
  return gathered;
}

/// The order that undoes `order` in `gather_points()`.
inline std::vector<std::size_t> invert_order(const std::vector<std::size_t> & order)
{
  std::vector<std::size_t> inverse(order.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    inverse[order[i]] = i;
  }
  return inverse;
}

#endif  // DISTORTION_CORRECTOR_TEST_HELPERS_HPP_
