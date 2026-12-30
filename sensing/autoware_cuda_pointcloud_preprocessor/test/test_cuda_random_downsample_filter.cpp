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

#include "autoware/cuda_pointcloud_preprocessor/cuda_downsample_filter/cuda_random_downsample_filter.hpp"

#include <autoware/cuda_utils/cuda_gtest_utils.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{
namespace
{

constexpr std::int64_t mem_pool_size = 100'000'000;

/// A point that carries its input index, and a checksum of it in the last word.
struct IndexedPoint
{
  std::uint32_t index;
  std::uint32_t padding[2];
  std::uint32_t checksum;
};

IndexedPoint make_point(const std::uint32_t index)
{
  return {index, {index * 3, index * 5}, ~index};
}

cuda_blackboard::CudaPointCloud2 make_cloud(const std::uint32_t num_points)
{
  std::vector<IndexedPoint> points(num_points);
  for (std::uint32_t i = 0; i < num_points; ++i) {
    points[i] = make_point(i);
  }
  cuda_blackboard::CudaPointCloud2 cloud;
  cloud.point_step = sizeof(IndexedPoint);
  cloud.height = 1;
  cloud.width = num_points;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_dense = false;
  if (num_points > 0) {
    cloud.data = cuda_blackboard::make_unique<std::uint8_t[]>(cloud.row_step);
    EXPECT_EQ(
      cudaMemcpy(cloud.data.get(), points.data(), cloud.row_step, cudaMemcpyHostToDevice),
      cudaSuccess);
  }
  return cloud;
}

/// Checks that the points are whole, distinct and in input order, and returns their indices.
std::vector<std::uint32_t> read_indices(const cuda_blackboard::CudaPointCloud2 & cloud)
{
  std::vector<IndexedPoint> points(cloud.width);
  if (!points.empty()) {
    EXPECT_EQ(
      cudaMemcpy(points.data(), cloud.data.get(), cloud.row_step, cudaMemcpyDeviceToHost),
      cudaSuccess);
  }
  std::vector<std::uint32_t> indices;
  for (const auto & point : points) {
    const auto expected = make_point(point.index);
    EXPECT_EQ(std::memcmp(&point, &expected, sizeof(point)), 0) << "index " << point.index;
    EXPECT_TRUE(indices.empty() || indices.back() < point.index);
    indices.push_back(point.index);
  }
  return indices;
}

class CudaRandomDownsampleFilterTest : public autoware::cuda_utils::CudaTest
{
};

TEST_F(CudaRandomDownsampleFilterTest, KeepsExactlySampleNumPoints)
{
  CudaRandomDownsampleFilter filter(1500, mem_pool_size);
  for (const std::uint32_t num_points : {1501u, 5'000u, 200'000u, 1'000'000u}) {
    SCOPED_TRACE(num_points);
    const auto output = filter.filter(make_cloud(num_points));
    EXPECT_EQ(output->width, 1500u);
    EXPECT_EQ(output->row_step, output->width * output->point_step);
    const auto indices = read_indices(*output);
    ASSERT_EQ(indices.size(), 1500u);
    EXPECT_LT(indices.back(), num_points);
  }
}

TEST_F(CudaRandomDownsampleFilterTest, PassesSmallCloudsThroughUnchanged)
{
  CudaRandomDownsampleFilter filter(1500, mem_pool_size);
  for (const std::uint32_t num_points : {0u, 1u, 1499u, 1500u}) {
    SCOPED_TRACE(num_points);
    const auto output = filter.filter(make_cloud(num_points));
    std::vector<std::uint32_t> expected(num_points);
    std::iota(expected.begin(), expected.end(), 0u);
    EXPECT_EQ(read_indices(*output), expected);
    EXPECT_FALSE(output->is_dense);
  }
}

TEST_F(CudaRandomDownsampleFilterTest, DrawsANewSubsetForEveryFrame)
{
  CudaRandomDownsampleFilter filter(1000, mem_pool_size);
  const auto cloud = make_cloud(10'000);
  EXPECT_NE(read_indices(*filter.filter(cloud)), read_indices(*filter.filter(cloud)));
}

TEST_F(CudaRandomDownsampleFilterTest, SelectsEveryPointEquallyOften)
{
  // Each point is selected binomial(num_frames, 1/10) times
  constexpr std::uint32_t num_points = 10'000;
  constexpr int num_frames = 500;
  constexpr double probability = 0.1;
  CudaRandomDownsampleFilter filter(num_points / 10, mem_pool_size);
  const auto cloud = make_cloud(num_points);

  std::vector<int> counts(num_points, 0);
  for (int frame = 0; frame < num_frames; ++frame) {
    for (const auto index : read_indices(*filter.filter(cloud))) {
      ++counts[index];
    }
  }

  const double mean = num_frames * probability;
  const double variance = mean * (1.0 - probability);
  double chi_square = 0.0;
  for (const int count : counts) {
    chi_square += (count - mean) * (count - mean) / variance;
  }
  // Mean num_points, standard deviation sqrt(2 * num_points); the draw is deterministic
  EXPECT_NEAR(chi_square, num_points, 5.0 * std::sqrt(2.0 * num_points));
}

TEST_F(CudaRandomDownsampleFilterTest, RejectsInvalidConfiguration)
{
  EXPECT_THROW(CudaRandomDownsampleFilter(0, mem_pool_size), std::invalid_argument);
  EXPECT_THROW(CudaRandomDownsampleFilter(-1, mem_pool_size), std::invalid_argument);
  EXPECT_THROW(CudaRandomDownsampleFilter(1500, -1), std::invalid_argument);
}

}  // namespace
}  // namespace autoware::cuda_pointcloud_preprocessor
