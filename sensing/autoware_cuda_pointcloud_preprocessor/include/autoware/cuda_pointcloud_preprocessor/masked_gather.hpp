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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__MASKED_GATHER_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__MASKED_GATHER_HPP_

#include "autoware/cuda_pointcloud_preprocessor/cuda_outlier_filter/cub_executor.hpp"

#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <cuda_runtime.h>

#include <cstdint>
#include <memory>

namespace autoware::cuda_pointcloud_preprocessor
{

/// Copies the points whose mask entry is 1 into a new, compact cloud, keeping their input order.
///
/// Points are copied whole (`point_step` bytes), so every field survives whatever the layout.
/// `mask` holds width * height device-side entries, each 0 or 1, written on `stream`.
///
/// Synchronizes `stream` once, to read the output size. The copy itself is only queued: the caller
/// must synchronize `stream` before it publishes the result.
std::unique_ptr<cuda_blackboard::CudaPointCloud2> gather_masked_points(
  const cuda_blackboard::CudaPointCloud2 & input, const std::uint32_t * mask,
  CubExecutor & cub_executor, cudaStream_t stream, cudaMemPool_t mem_pool);

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__MASKED_GATHER_HPP_
