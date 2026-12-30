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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_DOWNSAMPLE_FILTER__CUDA_RANDOM_DOWNSAMPLE_FILTER_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_DOWNSAMPLE_FILTER__CUDA_RANDOM_DOWNSAMPLE_FILTER_HPP_

#include "autoware/cuda_pointcloud_preprocessor/cuda_outlier_filter/cub_executor.hpp"

#include <autoware/cuda_utils/stream_unique_ptr.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <cuda_runtime.h>

#include <cstdint>
#include <memory>

namespace autoware::cuda_pointcloud_preprocessor
{

/// Keeps a uniformly random subset of exactly min(input size, sample_num) points.
class CudaRandomDownsampleFilter
{
public:
  CudaRandomDownsampleFilter(std::int64_t sample_num, std::int64_t max_mem_pool_size_in_byte);
  ~CudaRandomDownsampleFilter();

  CudaRandomDownsampleFilter(const CudaRandomDownsampleFilter &) = delete;
  CudaRandomDownsampleFilter & operator=(const CudaRandomDownsampleFilter &) = delete;

  /// Points are copied whole and keep their input order. Every call draws a new subset.
  std::unique_ptr<cuda_blackboard::CudaPointCloud2> filter(
    const cuda_blackboard::CudaPointCloud2 & input);

  /// CUDA stream used by this filter to consume input pointclouds.
  cudaStream_t stream() const { return *stream_; }

private:
  std::uint32_t sample_num_{0};
  std::uint32_t frame_count_{0};
  int max_blocks_per_grid_{0};

  autoware::cuda_utils::StreamUniquePtr stream_;
  cudaMemPool_t mem_pool_{};
  std::unique_ptr<CubExecutor> cub_executor_;
};

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_DOWNSAMPLE_FILTER__CUDA_RANDOM_DOWNSAMPLE_FILTER_HPP_
