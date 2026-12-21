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

#ifndef BILINEAR_HPP_
#define BILINEAR_HPP_

// The arithmetic of the bilinear resizing, apart from the kernels to test it without a GPU

#include <cmath>

// cspell: ignore CUDACC

#ifdef __CUDACC__
#define BILINEAR_HOST_DEVICE __host__ __device__
#else
#define BILINEAR_HOST_DEVICE
#endif

namespace autoware::tensorrt_classifier
{
// The two pixels around a position along one axis, and the weight of the second one
struct LinearSample
{
  int first;
  int second;
  float weight;
};

// Sample size pixels at a position given in pixels, where the center of pixel i is i + 0.5.
// Beyond the center of the first or last pixel, that pixel alone counts.
BILINEAR_HOST_DEVICE inline LinearSample linear_sample(float position, int size)
{
  const float index = fminf(fmaxf(position - 0.5f, 0.0f), size - 1.0f);
  const int first = static_cast<int>(index);
  return {first, first + 1 < size ? first + 1 : first, index - first};
}

BILINEAR_HOST_DEVICE inline float lerp1d(float a, float b, float w)
{
  return fmaf(w, b, fmaf(-w, a, a));
}

// f00 and f01 are the first and second pixels of the first row, f10 and f11 those of the second
BILINEAR_HOST_DEVICE inline float lerp2d(
  float f00, float f01, float f10, float f11, float weight_h, float weight_w)
{
  return lerp1d(lerp1d(f00, f01, weight_w), lerp1d(f10, f11, weight_w), weight_h);
}
}  // namespace autoware::tensorrt_classifier

#endif  // BILINEAR_HPP_
