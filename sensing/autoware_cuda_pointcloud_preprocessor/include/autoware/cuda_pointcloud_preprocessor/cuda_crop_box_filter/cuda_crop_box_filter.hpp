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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_CROP_BOX_FILTER__CUDA_CROP_BOX_FILTER_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_CROP_BOX_FILTER__CUDA_CROP_BOX_FILTER_HPP_

#include "autoware/cuda_pointcloud_preprocessor/cuda_outlier_filter/cub_executor.hpp"
#include "autoware/cuda_pointcloud_preprocessor/types.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/cuda_utils/stream_unique_ptr.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{

/// Keeps the points that pass every crop box. A point passes a box when it is strictly inside it,
/// or, for a `negative` box, when it is not. Points with a non-finite coordinate are always
/// dropped.
class CudaCropBoxFilter
{
public:
  struct Result
  {
    std::unique_ptr<cuda_blackboard::CudaPointCloud2> cloud;
    int num_nan_points{0};
  };

  CudaCropBoxFilter(
    const std::vector<CropBoxParameters> & crop_boxes, std::int64_t max_mem_pool_size_in_byte);
  ~CudaCropBoxFilter();

  CudaCropBoxFilter(const CudaCropBoxFilter &) = delete;
  CudaCropBoxFilter & operator=(const CudaCropBoxFilter &) = delete;

  /// Crops `input`. When `transform` is set, it takes the points to the frame of the crop boxes,
  /// and the output coordinates are in that frame; the caller sets the output's frame_id. All other
  /// fields are copied as they are.
  /// \throws std::invalid_argument if the cloud has no float x, y and z.
  Result filter(
    const cuda_blackboard::CudaPointCloud2 & input,
    const std::optional<TransformStruct> & transform = std::nullopt);

  /// CUDA stream used by this filter to consume input pointclouds.
  cudaStream_t stream() const { return *stream_; }

private:
  [[nodiscard]] int blocks_per_grid(std::size_t num_points) const;

  // The pool and the stream outlive everything allocated from them: see the destructor.
  autoware::cuda_utils::StreamUniquePtr stream_;
  cudaMemPool_t mem_pool_{};
  std::unique_ptr<CubExecutor> cub_executor_;

  autoware::cuda_utils::CudaUniquePtr<CropBoxParameters[]> crop_boxes_;
  int num_crop_boxes_{0};
  int max_blocks_per_grid_{0};
};

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_CROP_BOX_FILTER__CUDA_CROP_BOX_FILTER_HPP_
