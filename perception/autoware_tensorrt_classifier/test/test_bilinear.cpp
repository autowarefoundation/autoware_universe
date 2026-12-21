// Copyright 2026 The Autoware Foundation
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

// Test of the arithmetic that the resizing kernels use. It runs on the CPU, so also in a CI without
// a GPU; test_preprocess covers the kernels themselves.

#include "bilinear.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

using autoware::tensorrt_classifier::lerp2d;
using autoware::tensorrt_classifier::linear_sample;

namespace
{
constexpr int width = 16;
constexpr int height = 12;

// An image whose value grows linearly: bilinear interpolation reproduces it at any scale
float ramp(float x, float y)
{
  return 3.0F * x + 2.0F * y;
}

// The value of an output pixel of the ramp resized by scale, computed as in the kernels
float resized_ramp(int out_x, int out_y, float scale)
{
  const auto h = linear_sample((out_y + 0.5F) / scale, height);
  const auto w = linear_sample((out_x + 0.5F) / scale, width);
  return lerp2d(
    ramp(w.first, h.first), ramp(w.second, h.first), ramp(w.first, h.second),
    ramp(w.second, h.second), h.weight, w.weight);
}

// Largest difference between the resized ramp and the ramp at the centers of the output pixels,
// held beyond the centers of the outermost pixels
float worst_error(float scale)
{
  float worst = 0.0F;
  for (int out_y = 0; out_y < static_cast<int>(height * scale); ++out_y) {
    for (int out_x = 0; out_x < static_cast<int>(width * scale); ++out_x) {
      const float x = std::clamp((out_x + 0.5F) / scale - 0.5F, 0.0F, width - 1.0F);
      const float y = std::clamp((out_y + 0.5F) / scale - 0.5F, 0.0F, height - 1.0F);
      worst = std::max(worst, std::abs(resized_ramp(out_x, out_y, scale) - ramp(x, y)));
    }
  }
  return worst;
}

constexpr float tolerance = 1e-3F;
}  // namespace

TEST(BilinearTest, EnlargesLinearly)
{
  EXPECT_LE(worst_error(8.0F), tolerance);
}

TEST(BilinearTest, EnlargesByFractionLinearly)
{
  EXPECT_LE(worst_error(2.5F), tolerance);
}

TEST(BilinearTest, KeepsImageOfSameSize)
{
  EXPECT_LE(worst_error(1.0F), tolerance);
}

TEST(BilinearTest, HalvesLinearly)
{
  EXPECT_LE(worst_error(0.5F), tolerance);
}

TEST(BilinearTest, WeightOfSecondPixelGrowsWithPosition)
{
  // from the center of pixel 1 to just before the center of pixel 2
  for (const float offset : {0.0F, 0.25F, 0.5F, 0.75F}) {
    const auto sample = linear_sample(1.5F + offset, width);
    EXPECT_EQ(sample.first, 1);
    EXPECT_EQ(sample.second, 2);
    EXPECT_NEAR(sample.weight, offset, tolerance);
  }
}

TEST(BilinearTest, StaysInsideImage)
{
  for (const float position : {0.0F, 0.25F, width - 0.25F, static_cast<float>(width)}) {
    const auto sample = linear_sample(position, width);
    EXPECT_GE(sample.first, 0);
    EXPECT_LT(sample.second, width);
  }
}
