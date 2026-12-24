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

#include "autoware/cuda_pointcloud_preprocessor/common_kernels.hpp"
#include "autoware/cuda_pointcloud_preprocessor/cuda_crop_box_filter/cuda_crop_box_filter.hpp"
#include "autoware/cuda_pointcloud_preprocessor/masked_gather.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_memory_pool.hpp>
#include <cub/device/device_reduce.cuh>

#include <sensor_msgs/msg/point_field.hpp>

#include <thrust/iterator/transform_iterator.h>

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace autoware::cuda_pointcloud_preprocessor
{
namespace
{

constexpr int threads_per_block = 256;
constexpr TransformStruct identity{0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
                                   0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};

/// Widens the 8-bit mask entries, so that their sum does not overflow.
struct ToUint32
{
  __host__ __device__ std::uint32_t operator()(const std::uint8_t value) const { return value; }
};

std::uint32_t find_coordinate_offset(
  const cuda_blackboard::CudaPointCloud2 & cloud, const std::string & name)
{
  const auto field = std::find_if(
    cloud.fields.begin(), cloud.fields.end(), [&](const auto & f) { return f.name == name; });
  if (field == cloud.fields.end()) {
    throw std::invalid_argument("input pointcloud has no field '" + name + "'");
  }
  if (field->datatype != sensor_msgs::msg::PointField::FLOAT32 || field->count != 1) {
    throw std::invalid_argument("input pointcloud field '" + name + "' is not a single FLOAT32");
  }
  if (field->offset + sizeof(float) > cloud.point_step) {
    throw std::invalid_argument("input pointcloud field '" + name + "' exceeds point_step");
  }
  return field->offset;
}

}  // namespace

CudaCropBoxFilter::CudaCropBoxFilter(
  const std::vector<CropBoxParameters> & crop_boxes, const std::int64_t max_mem_pool_size_in_byte)
: num_crop_boxes_(static_cast<int>(crop_boxes.size()))
{
  if (crop_boxes.empty()) {
    throw std::invalid_argument("the crop box filter needs at least one crop box");
  }
  if (max_mem_pool_size_in_byte < 0) {
    throw std::invalid_argument("max_mem_pool_size_in_byte must not be negative");
  }

  int device_id{};
  int num_sm{};
  CHECK_CUDA_ERROR(cudaGetDevice(&device_id));
  CHECK_CUDA_ERROR(cudaDeviceGetAttribute(&num_sm, cudaDevAttrMultiProcessorCount, device_id));
  max_blocks_per_grid_ = 4 * num_sm;  // used for strided loops

  crop_boxes_ = autoware::cuda_utils::make_unique<CropBoxParameters[]>(crop_boxes.size());
  CHECK_CUDA_ERROR(cudaMemcpy(
    crop_boxes_.get(), crop_boxes.data(), crop_boxes.size() * sizeof(CropBoxParameters),
    cudaMemcpyHostToDevice));

  stream_ = autoware::cuda_utils::makeCudaStream();
  if (!stream_) {
    throw std::runtime_error("failed to create a CUDA stream");
  }
  mem_pool_ = autoware::cuda_utils::create_memory_pool(
    static_cast<std::size_t>(max_mem_pool_size_in_byte), device_id);
  cub_executor_ = std::make_unique<CubExecutor>();
}

CudaCropBoxFilter::~CudaCropBoxFilter()
{
  cub_executor_.reset();
  cudaStreamSynchronize(*stream_);
  cudaMemPoolDestroy(mem_pool_);
}

int CudaCropBoxFilter::blocks_per_grid(const std::size_t num_points) const
{
  return static_cast<int>(std::min<std::size_t>(
    (num_points + threads_per_block - 1) / threads_per_block, max_blocks_per_grid_));
}

CudaCropBoxFilter::Result CudaCropBoxFilter::filter(
  const cuda_blackboard::CudaPointCloud2 & input, const std::optional<TransformStruct> & transform)
{
  cudaStream_t stream = *stream_;
  const PointCloud2Layout layout{
    input.point_step, find_coordinate_offset(input, "x"), find_coordinate_offset(input, "y"),
    find_coordinate_offset(input, "z")};
  const auto num_points = static_cast<std::size_t>(input.width) * input.height;

  Result result;
  if (num_points == 0) {
    result.cloud = gather_masked_points(input, nullptr, *cub_executor_, stream, mem_pool_);
    result.cloud->is_dense = true;
    return result;
  }

  // Zeroed by make_unique, as the kernel requires
  auto crop_mask = autoware::cuda_utils::make_unique<std::uint32_t>(num_points, stream, mem_pool_);
  auto nan_mask = autoware::cuda_utils::make_unique<std::uint8_t>(num_points, stream, mem_pool_);
  auto nan_count = autoware::cuda_utils::make_unique<std::uint32_t>(stream, mem_pool_);

  cropBoxLaunch(
    input.data.get(), layout, transform.value_or(identity), crop_mask.get(), nan_mask.get(),
    static_cast<int>(num_points), crop_boxes_.get(), num_crop_boxes_, threads_per_block,
    blocks_per_grid(num_points), stream);

  const auto sum = [](auto &&... args) {
    return cub::DeviceReduce::Sum(std::forward<decltype(args)>(args)...);
  };
  cub_executor_->run_with_temp_storage(
    sum, stream, mem_pool_, thrust::make_transform_iterator(nan_mask.get(), ToUint32{}),
    nan_count.get(), static_cast<int>(num_points), stream);
  std::uint32_t num_nan_points = 0;
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    &num_nan_points, nan_count.get(), sizeof(num_nan_points), cudaMemcpyDeviceToHost, stream));

  result.cloud = gather_masked_points(input, crop_mask.get(), *cub_executor_, stream, mem_pool_);
  result.cloud->is_dense = true;  // non-finite points were dropped

  if (transform && result.cloud->width > 0) {
    transformPointsInPlaceLaunch(
      result.cloud->data.get(), layout, *transform, static_cast<int>(result.cloud->width),
      threads_per_block, blocks_per_grid(result.cloud->width), stream);
  }

  // CudaBlackboardPublisher does not take a stream, so a subscriber has no event to wait on: the
  // output must be complete before it is published.
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream));
  result.num_nan_points = static_cast<int>(num_nan_points);
  return result;
}

}  // namespace autoware::cuda_pointcloud_preprocessor
