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

#include <autoware/tensorrt_classifier/preprocess.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace
{
constexpr int channels = 3;
constexpr int step_x = 3;
constexpr int step_y = 2;

// An image whose value grows linearly: bilinear interpolation reproduces it at any scale
std::vector<unsigned char> make_ramp(int width, int height)
{
  std::vector<unsigned char> image(width * height * channels);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      for (int c = 0; c < channels; ++c) {
        image[(y * width + x) * channels + c] =
          static_cast<unsigned char>(step_x * x + step_y * y + c);
      }
    }
  }
  return image;
}

struct OutputPixel
{
  int x;
  int y;
  int c;
};

// The ramp at the center of an output pixel, held beyond the centers of the outermost pixels
float ramp_at(const Roi & roi, float scale, const OutputPixel & pixel)
{
  const float x = std::clamp((pixel.x + 0.5F) / scale - 0.5F, 0.0F, roi.w - 1.0F);
  const float y = std::clamp((pixel.y + 0.5F) / scale - 0.5F, 0.0F, roi.h - 1.0F);
  return step_x * (roi.x + x) + step_y * (roi.y + y) + pixel.c;
}

class PreprocessTest : public ::testing::Test
{
protected:
  static constexpr int width = 48;
  static constexpr int height = 40;
  static constexpr int out_size = 256;
  static constexpr size_t out_elements = out_size * out_size * channels;

  void SetUp() override
  {
    int count = 0;
    if (cudaGetDeviceCount(&count) != cudaSuccess || count == 0) {
      GTEST_SKIP() << "no CUDA device";
    }
    const auto image = make_ramp(width, height);
    ASSERT_EQ(cudaMalloc(&image_d_, image.size()), cudaSuccess);
    ASSERT_EQ(cudaMalloc(&out_d_, out_elements * sizeof(float)), cudaSuccess);
    ASSERT_EQ(cudaMalloc(&roi_d_, sizeof(Roi)), cudaSuccess);
    ASSERT_EQ(cudaStreamCreate(&stream_), cudaSuccess);
    ASSERT_EQ(
      cudaMemcpy(image_d_, image.data(), image.size(), cudaMemcpyHostToDevice), cudaSuccess);
    ASSERT_EQ(cudaMemcpy(roi_d_, &roi_, sizeof(Roi), cudaMemcpyHostToDevice), cudaSuccess);
  }

  void TearDown() override
  {
    if (stream_) {
      cudaStreamDestroy(stream_);
    }
    cudaFree(roi_d_);
    cudaFree(out_d_);
    cudaFree(image_d_);
  }

  std::vector<float> output()
  {
    std::vector<float> out(out_elements);
    EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
    EXPECT_EQ(
      cudaMemcpy(out.data(), out_d_, out_elements * sizeof(float), cudaMemcpyDeviceToHost),
      cudaSuccess);
    return out;
  }

  // Largest difference between a planar output and the ramp in roi
  static float worst_error(const std::vector<float> & out, const Roi & roi)
  {
    const float scale =
      std::min(out_size / static_cast<float>(roi.w), out_size / static_cast<float>(roi.h));
    float worst = 0.0F;
    for (int c = 0; c < channels; ++c) {
      for (int y = 0; y < static_cast<int>(scale * roi.h); ++y) {
        for (int x = 0; x < static_cast<int>(scale * roi.w); ++x) {
          const float value = out[(c * out_size + y) * out_size + x];
          worst = std::max(worst, std::abs(value - ramp_at(roi, scale, {x, y, c})));
        }
      }
    }
    return worst;
  }

  // the results are rounded to an integer
  static constexpr float tolerance = 0.51F;
  const Roi whole_{0, 0, width, height};
  const Roi roi_{8, 4, 16, 32};
  unsigned char * image_d_ = nullptr;
  float * out_d_ = nullptr;
  Roi * roi_d_ = nullptr;
  cudaStream_t stream_ = nullptr;
};
}  // namespace

// The preprocessing of TrtClassifier, which also swaps blue and red and normalizes
TEST_F(PreprocessTest, BatchEnlargesLinearly)
{
  resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu(
    out_d_, image_d_, out_size, out_size, channels, width, height, channels, 1, 1.0F, stream_);
  const auto normalized = output();

  const std::array<float, channels> mean{123.675F, 116.28F, 103.53F};
  const std::array<float, channels> std_dev{58.395F, 57.12F, 57.375F};
  const size_t plane = out_size * out_size;
  std::vector<float> out(out_elements);
  for (int c = 0; c < channels; ++c) {
    for (size_t i = 0; i < plane; ++i) {
      out[(channels - c - 1) * plane + i] = normalized[c * plane + i] * std_dev[c] + mean[c];
    }
  }
  EXPECT_LE(worst_error(out, whole_), tolerance);
}

TEST_F(PreprocessTest, SingleEnlargesLinearly)
{
  resize_bilinear_letterbox_nhwc_to_nchw32_gpu(
    out_d_, image_d_, out_size, out_size, channels, width, height, channels, 1.0F, stream_);
  EXPECT_LE(worst_error(output(), whole_), tolerance);
}

TEST_F(PreprocessTest, CropEnlargesLinearly)
{
  crop_resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu(
    out_d_, image_d_, out_size, out_size, channels, roi_d_, width, height, channels, 1, 1.0F,
    stream_);
  EXPECT_LE(worst_error(output(), roi_), tolerance);
}

TEST_F(PreprocessTest, MultiScaleEnlargesLinearly)
{
  multi_scale_resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu(
    out_d_, image_d_, out_size, out_size, channels, roi_d_, width, height, channels, 1, 1.0F,
    stream_);
  EXPECT_LE(worst_error(output(), roi_), tolerance);
}
