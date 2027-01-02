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

#include <autoware/tensorrt_yolox/preprocess.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

using autoware::tensorrt_yolox::multi_scale_resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu;
using autoware::tensorrt_yolox::resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu;
using autoware::tensorrt_yolox::Roi;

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
  void SetUp() override
  {
    int count = 0;
    if (cudaGetDeviceCount(&count) != cudaSuccess || count == 0) {
      GTEST_SKIP() << "no CUDA device";
    }
  }

  // Resize the crop of the image, or the whole image without a crop, and compare with the ramp
  void expect_ramp(int width, int height, const std::optional<Roi> & crop, int out_size)
  {
    const Roi roi = crop.value_or(Roi{0, 0, width, height});
    const auto image = make_ramp(width, height);
    const size_t out_elements = out_size * out_size * channels;
    std::vector<float> out(out_elements);

    unsigned char * image_d = nullptr;
    float * out_d = nullptr;
    Roi * roi_d = nullptr;
    cudaStream_t stream = nullptr;
    ASSERT_EQ(cudaMalloc(&image_d, image.size()), cudaSuccess);
    ASSERT_EQ(cudaMalloc(&out_d, out_elements * sizeof(float)), cudaSuccess);
    ASSERT_EQ(cudaMalloc(&roi_d, sizeof(Roi)), cudaSuccess);
    ASSERT_EQ(cudaStreamCreate(&stream), cudaSuccess);
    ASSERT_EQ(cudaMemcpy(image_d, image.data(), image.size(), cudaMemcpyHostToDevice), cudaSuccess);
    ASSERT_EQ(cudaMemcpy(roi_d, &roi, sizeof(Roi), cudaMemcpyHostToDevice), cudaSuccess);

    if (crop) {
      multi_scale_resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu(
        out_d, image_d, out_size, out_size, channels, roi_d, width, height, channels, 1, 1.0F,
        stream);
    } else {
      resize_bilinear_letterbox_nhwc_to_nchw32_batch_gpu(
        out_d, image_d, out_size, out_size, channels, width, height, channels, 1, 1.0F, stream);
    }
    ASSERT_EQ(cudaStreamSynchronize(stream), cudaSuccess);
    ASSERT_EQ(
      cudaMemcpy(out.data(), out_d, out_elements * sizeof(float), cudaMemcpyDeviceToHost),
      cudaSuccess);
    cudaStreamDestroy(stream);
    cudaFree(roi_d);
    cudaFree(out_d);
    cudaFree(image_d);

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
    // the result is rounded to an integer
    EXPECT_LE(worst, 0.51F);
  }
};
}  // namespace

// A small region of interest, as of a distant traffic light, is enlarged several times
TEST_F(PreprocessTest, EnlargesRoiLinearly)
{
  expect_ramp(48, 40, Roi{8, 4, 16, 32}, 256);
}

TEST_F(PreprocessTest, EnlargesImageLinearly)
{
  expect_ramp(32, 32, std::nullopt, 256);
}

TEST_F(PreprocessTest, HalvesImageLinearly)
{
  expect_ramp(32, 32, std::nullopt, 16);
}
