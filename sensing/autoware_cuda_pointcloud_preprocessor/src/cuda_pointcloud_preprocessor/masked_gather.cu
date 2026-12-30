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

#include "autoware/cuda_pointcloud_preprocessor/masked_gather.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <cub/device/device_scan.cuh>

#include <algorithm>
#include <cstddef>
#include <utility>

namespace autoware::cuda_pointcloud_preprocessor
{
namespace
{

/// Copies whole points as `point_step / sizeof(ChunkT)` chunks.
/// `output_positions` is the inclusive scan of `mask`, hence the -1.
template <typename ChunkT>
__global__ void gatherMaskedPointsKernel(
  const std::uint8_t * __restrict__ input, const std::uint32_t * __restrict__ mask,
  const std::uint32_t * __restrict__ output_positions, std::size_t num_points,
  std::size_t point_step, std::uint8_t * __restrict__ output)
{
  const std::size_t num_chunks = point_step / sizeof(ChunkT);
  for (std::size_t idx = blockIdx.x * blockDim.x + threadIdx.x; idx < num_points;
       idx += blockDim.x * gridDim.x) {
    if (mask[idx] == 0) {
      continue;
    }
    const auto * src = reinterpret_cast<const ChunkT *>(input + idx * point_step);
    auto * dst = reinterpret_cast<ChunkT *>(output + (output_positions[idx] - 1) * point_step);
    for (std::size_t i = 0; i < num_chunks; ++i) {
      dst[i] = src[i];
    }
  }
}

}  // namespace

std::unique_ptr<cuda_blackboard::CudaPointCloud2> gather_masked_points(
  const cuda_blackboard::CudaPointCloud2 & input, const std::uint32_t * mask,
  CubExecutor & cub_executor, cudaStream_t stream, cudaMemPool_t mem_pool)
{
  const auto num_points = static_cast<std::size_t>(input.width) * input.height;
  const std::size_t point_step = input.point_step;

  auto output = std::make_unique<cuda_blackboard::CudaPointCloud2>();
  output->header = input.header;
  output->fields = input.fields;
  output->is_bigendian = input.is_bigendian;
  output->is_dense = input.is_dense;
  output->point_step = input.point_step;
  output->height = 1;
  output->width = 0;
  output->row_step = 0;

  if (num_points == 0 || point_step == 0) {
    return output;
  }

  auto output_positions =
    autoware::cuda_utils::make_unique<std::uint32_t>(num_points, stream, mem_pool);
  const auto inclusive_scan = [](auto &&... args) {
    return cub::DeviceScan::InclusiveSum(std::forward<decltype(args)>(args)...);
  };
  cub_executor.run_with_temp_storage(
    inclusive_scan, stream, mem_pool, mask, output_positions.get(), static_cast<int>(num_points),
    stream);

  std::uint32_t num_output_points = 0;
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    &num_output_points, output_positions.get() + num_points - 1, sizeof(num_output_points),
    cudaMemcpyDeviceToHost, stream));
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream));

  if (num_output_points == 0) {
    return output;
  }

  output->width = num_output_points;
  output->row_step = num_output_points * output->point_step;
  output->data = cuda_blackboard::make_unique<std::uint8_t[]>(output->row_step);

  int num_sm{};
  int device_id{};
  CHECK_CUDA_ERROR(cudaGetDevice(&device_id));
  CHECK_CUDA_ERROR(cudaDeviceGetAttribute(&num_sm, cudaDevAttrMultiProcessorCount, device_id));
  constexpr int threads_per_block = 256;
  const int blocks_per_grid = static_cast<int>(std::min<std::size_t>(
    (num_points + threads_per_block - 1) / threads_per_block,
    4 * static_cast<std::size_t>(num_sm)));

  const auto launch = [&](auto * kernel) {
    kernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
      input.data.get(), mask, output_positions.get(), num_points, point_step, output->data.get());
  };
  // Device allocations are 256-byte aligned, so point_step alone decides the chunk alignment.
  if (point_step % sizeof(uint4) == 0) {
    launch(gatherMaskedPointsKernel<uint4>);
  } else if (point_step % sizeof(std::uint32_t) == 0) {
    launch(gatherMaskedPointsKernel<std::uint32_t>);
  } else {
    launch(gatherMaskedPointsKernel<std::uint8_t>);
  }
  CHECK_CUDA_ERROR(cudaGetLastError());

  return output;
}

}  // namespace autoware::cuda_pointcloud_preprocessor
