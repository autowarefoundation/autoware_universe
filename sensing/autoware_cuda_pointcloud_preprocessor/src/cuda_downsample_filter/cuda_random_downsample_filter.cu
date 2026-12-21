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
#include "autoware/cuda_pointcloud_preprocessor/masked_gather.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_memory_pool.hpp>
#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <cub/device/device_radix_sort.cuh>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

namespace autoware::cuda_pointcloud_preprocessor
{
namespace
{

constexpr int threads_per_block = 256;

/// The SplitMix64 finalizer. It is a bijection, so distinct inputs never share a key.
__device__ __forceinline__ std::uint64_t mix64(std::uint64_t x)
{
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}

__global__ void randomKeysKernel(
  std::uint64_t * __restrict__ keys, std::uint32_t * __restrict__ indices, std::uint32_t num_points,
  std::uint32_t seed)
{
  for (std::uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x; idx < num_points;
       idx += blockDim.x * gridDim.x) {
    keys[idx] = mix64((static_cast<std::uint64_t>(seed) << 32) | idx);
    indices[idx] = idx;
  }
}

__global__ void markIndicesKernel(
  const std::uint32_t * __restrict__ indices, std::uint32_t num_indices,
  std::uint32_t * __restrict__ mask)
{
  for (std::uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x; idx < num_indices;
       idx += blockDim.x * gridDim.x) {
    mask[indices[idx]] = 1;
  }
}

}  // namespace

CudaRandomDownsampleFilter::CudaRandomDownsampleFilter(
  const std::int64_t sample_num, const std::int64_t max_mem_pool_size_in_byte)
{
  if (sample_num <= 0 || sample_num > std::numeric_limits<std::int32_t>::max()) {
    throw std::invalid_argument("sample_num must be a positive 32-bit integer");
  }
  if (max_mem_pool_size_in_byte < 0) {
    throw std::invalid_argument("max_mem_pool_size_in_byte must not be negative");
  }
  sample_num_ = static_cast<std::uint32_t>(sample_num);

  int device_id{};
  int num_sm{};
  CHECK_CUDA_ERROR(cudaGetDevice(&device_id));
  CHECK_CUDA_ERROR(cudaDeviceGetAttribute(&num_sm, cudaDevAttrMultiProcessorCount, device_id));
  max_blocks_per_grid_ = 4 * num_sm;  // used for strided loops

  stream_ = autoware::cuda_utils::makeCudaStream();
  if (!stream_) {
    throw std::runtime_error("failed to create a CUDA stream");
  }
  mem_pool_ = autoware::cuda_utils::create_memory_pool(
    static_cast<std::size_t>(max_mem_pool_size_in_byte), device_id);
  cub_executor_ = std::make_unique<CubExecutor>();
}

CudaRandomDownsampleFilter::~CudaRandomDownsampleFilter()
{
  cub_executor_.reset();
  cudaStreamSynchronize(*stream_);
  cudaMemPoolDestroy(mem_pool_);
}

std::unique_ptr<cuda_blackboard::CudaPointCloud2> CudaRandomDownsampleFilter::filter(
  const cuda_blackboard::CudaPointCloud2 & input)
{
  cudaStream_t stream = *stream_;
  const std::uint32_t num_points = input.width * input.height;
  if (num_points == 0) {
    return gather_masked_points(input, nullptr, *cub_executor_, stream, mem_pool_);
  }

  const auto blocks_per_grid = [this](const std::uint32_t count) {
    return std::min(
      static_cast<int>((count + threads_per_block - 1) / threads_per_block), max_blocks_per_grid_);
  };

  auto keys = autoware::cuda_utils::make_unique<std::uint64_t>(num_points, stream, mem_pool_);
  auto indices = autoware::cuda_utils::make_unique<std::uint32_t>(num_points, stream, mem_pool_);
  randomKeysKernel<<<blocks_per_grid(num_points), threads_per_block, 0, stream>>>(
    keys.get(), indices.get(), num_points, frame_count_++);
  CHECK_CUDA_ERROR(cudaGetLastError());

  if (num_points > sample_num_) {
    auto sorted_keys =
      autoware::cuda_utils::make_unique<std::uint64_t>(num_points, stream, mem_pool_);
    auto sorted_indices =
      autoware::cuda_utils::make_unique<std::uint32_t>(num_points, stream, mem_pool_);
    const auto sort_pairs = [](auto &&... args) {
      return cub::DeviceRadixSort::SortPairs(std::forward<decltype(args)>(args)...);
    };
    constexpr int begin_bit = 0;
    constexpr int end_bit = 64;
    cub_executor_->run_with_temp_storage(
      sort_pairs, stream, mem_pool_, keys.get(), sorted_keys.get(), indices.get(),
      sorted_indices.get(), num_points, begin_bit, end_bit, stream);
    indices = std::move(sorted_indices);
  }

  // Zeroed by make_unique
  auto mask = autoware::cuda_utils::make_unique<std::uint32_t>(num_points, stream, mem_pool_);
  const std::uint32_t num_samples = std::min(num_points, sample_num_);
  markIndicesKernel<<<blocks_per_grid(num_samples), threads_per_block, 0, stream>>>(
    indices.get(), num_samples, mask.get());
  CHECK_CUDA_ERROR(cudaGetLastError());

  auto output = gather_masked_points(input, mask.get(), *cub_executor_, stream, mem_pool_);

  // CudaBlackboardPublisher does not take a stream, so a subscriber has no event to wait on: the
  // output must be complete before it is published.
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream));
  return output;
}

}  // namespace autoware::cuda_pointcloud_preprocessor
