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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CROP_BOX_PARAMETERS_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CROP_BOX_PARAMETERS_HPP_

#include "autoware/cuda_pointcloud_preprocessor/types.hpp"

#include <rclcpp/rclcpp.hpp>

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{

/// Declares the `crop_box.*` array parameters on `node` and returns one entry per box.
/// Throws if the arrays differ in size.
inline std::vector<CropBoxParameters> declare_crop_box_parameters(rclcpp::Node & node)
{
  const auto min_x = node.declare_parameter<std::vector<double>>("crop_box.min_x");
  const auto min_y = node.declare_parameter<std::vector<double>>("crop_box.min_y");
  const auto min_z = node.declare_parameter<std::vector<double>>("crop_box.min_z");
  const auto max_x = node.declare_parameter<std::vector<double>>("crop_box.max_x");
  const auto max_y = node.declare_parameter<std::vector<double>>("crop_box.max_y");
  const auto max_z = node.declare_parameter<std::vector<double>>("crop_box.max_z");
  const auto negative = node.declare_parameter<std::vector<bool>>("crop_box.negative");

  const auto size = min_x.size();
  if (
    min_y.size() != size || min_z.size() != size || max_x.size() != size || max_y.size() != size ||
    max_z.size() != size || negative.size() != size) {
    throw std::runtime_error("Crop box parameters must have the same size");
  }

  std::vector<CropBoxParameters> crop_boxes;
  crop_boxes.reserve(size);
  for (std::size_t i = 0; i < size; ++i) {
    CropBoxParameters crop_box{};
    crop_box.min_x = static_cast<float>(min_x[i]);
    crop_box.min_y = static_cast<float>(min_y[i]);
    crop_box.min_z = static_cast<float>(min_z[i]);
    crop_box.max_x = static_cast<float>(max_x[i]);
    crop_box.max_y = static_cast<float>(max_y[i]);
    crop_box.max_z = static_cast<float>(max_z[i]);
    crop_box.negative = negative[i];
    crop_boxes.push_back(crop_box);
  }
  return crop_boxes;
}

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CROP_BOX_PARAMETERS_HPP_
