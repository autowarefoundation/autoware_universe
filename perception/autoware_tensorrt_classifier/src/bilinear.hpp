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

// The arithmetic of the bilinear resizing, apart from the kernels so that it is tested without a
// GPU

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

// The arithmetic of the main branch, moved here unchanged to show that test_bilinear detects its
// error
BILINEAR_HOST_DEVICE inline LinearSample linear_sample(float position, int size)
{
  int first = lroundf(position) - 1;
  first = (first < 0) ? 0 : first;
  first = (first >= (size - 1)) ? size - 2 : first;
  return {first, first + 1, (1 + lroundf(position) - position) / 2};
}

BILINEAR_HOST_DEVICE inline double lerp1d(int a, int b, float w)
{
  return fmaf(w, static_cast<float>(b), fmaf(-w, static_cast<float>(a), static_cast<float>(a)));
}

BILINEAR_HOST_DEVICE inline float lerp2d(
  int f00, int f01, int f10, int f11, float weight_h, float weight_w)
{
  float r0, r1, r;
  r0 = lerp1d(f00, f01, weight_w);
  r1 = lerp1d(f10, f11, weight_w);

  r = lerp1d(r0, r1, weight_h);
  return r;
}
}  // namespace autoware::tensorrt_classifier

#endif  // BILINEAR_HPP_
