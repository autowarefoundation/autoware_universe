// Copyright 2026 NEWSLab, National Taiwan University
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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__TRANSFORM_UTILS_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__TRANSFORM_UTILS_HPP_

#include "autoware/cuda_pointcloud_preprocessor/types.hpp"

#include <geometry_msgs/msg/transform.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace autoware::cuda_pointcloud_preprocessor
{

/// Converts a ROS transform to the single-precision form the kernels take.
inline TransformStruct to_transform_struct(const geometry_msgs::msg::Transform & transform)
{
  const tf2::Matrix3x3 rotation(
    tf2::Quaternion(
      transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w));

  TransformStruct result{};
  result.x = static_cast<float>(transform.translation.x);
  result.y = static_cast<float>(transform.translation.y);
  result.z = static_cast<float>(transform.translation.z);
  result.m11 = static_cast<float>(rotation[0][0]);
  result.m12 = static_cast<float>(rotation[0][1]);
  result.m13 = static_cast<float>(rotation[0][2]);
  result.m21 = static_cast<float>(rotation[1][0]);
  result.m22 = static_cast<float>(rotation[1][1]);
  result.m23 = static_cast<float>(rotation[1][2]);
  result.m31 = static_cast<float>(rotation[2][0]);
  result.m32 = static_cast<float>(rotation[2][1]);
  result.m33 = static_cast<float>(rotation[2][2]);
  return result;
}

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__TRANSFORM_UTILS_HPP_
