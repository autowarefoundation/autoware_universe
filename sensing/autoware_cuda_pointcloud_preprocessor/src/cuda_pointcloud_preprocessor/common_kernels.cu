// Copyright 2025 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/cuda_pointcloud_preprocessor/common_kernels.hpp"
#include "autoware/cuda_pointcloud_preprocessor/point_types.hpp"
#include "autoware/cuda_pointcloud_preprocessor/types.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/point_types/types.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace autoware::cuda_pointcloud_preprocessor
{
__global__ void ringKeysKernel(
  const InputPointType * __restrict__ input_points, std::uint16_t * __restrict__ ring_keys,
  int num_points)
{
  int idx = blockIdx.x * blockDim.x + threadIdx.x;
  if (idx < num_points) {
    ring_keys[idx] = input_points[idx].channel;
  }
}

// The largest ring of the frame, for diagnostics: the first point of each ring (a run start in
// the sorted keys) binary-searches its run's end; every other thread returns at once.
__global__ void maxRingSizeKernel(
  const std::uint16_t * __restrict__ sorted_ring_keys, int num_points,
  std::uint32_t * __restrict__ output_max)
{
  const int idx = blockIdx.x * blockDim.x + threadIdx.x;
  if (idx >= num_points) {
    return;
  }
  const auto ring = sorted_ring_keys[idx];
  if (idx > 0 && sorted_ring_keys[idx - 1] == ring) {
    return;
  }
  int lo = idx + 1;
  int hi = num_points;
  while (lo < hi) {
    const int mid = (lo + hi) / 2;
    if (sorted_ring_keys[mid] == ring) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  atomicMax(output_max, static_cast<std::uint32_t>(lo - idx));
}

// Gathers the points in ring order (point_indices is the sorted index list) while transforming
// them, so no separate organized copy of the input is needed.
__global__ void transformPointsKernel(
  const InputPointType * __restrict__ input_points,
  const std::uint32_t * __restrict__ point_indices, InputPointType * output_points, int num_points,
  TransformStruct transform)
{
  int idx = blockIdx.x * blockDim.x + threadIdx.x;
  if (idx < num_points) {
    const InputPointType & input_point = input_points[point_indices[idx]];
    output_points[idx] = input_point;

    const float x = input_point.x;
    const float y = input_point.y;
    const float z = input_point.z;

    output_points[idx].x = transform.m11 * x + transform.m12 * y + transform.m13 * z + transform.x;
    output_points[idx].y = transform.m21 * x + transform.m22 * y + transform.m23 * z + transform.y;
    output_points[idx].z = transform.m31 * x + transform.m32 * y + transform.m33 * z + transform.z;
  }
}

namespace
{

__device__ __forceinline__ float3 transform_point(const TransformStruct & transform, const float3 p)
{
  return make_float3(
    transform.m11 * p.x + transform.m12 * p.y + transform.m13 * p.z + transform.x,
    transform.m21 * p.x + transform.m22 * p.y + transform.m23 * p.z + transform.y,
    transform.m31 * p.x + transform.m32 * p.y + transform.m33 * p.z + transform.z);
}

/// Points of the preprocessor's own layout, already in the frame of the crop boxes.
struct InputPointAccessor
{
  const InputPointType * points;

  __device__ bool is_valid(const int idx) const { return points[idx].distance != 0.0f; }
  __device__ float3 position(const int idx) const
  {
    return make_float3(points[idx].x, points[idx].y, points[idx].z);
  }
};

/// Points of any layout with float x, y and z, moved to the frame of the crop boxes when read.
struct PointCloud2Accessor
{
  const std::uint8_t * data;
  PointCloud2Layout layout;
  TransformStruct transform;

  __device__ bool is_valid(const int) const { return true; }
  __device__ float3 position(const int idx) const
  {
    // memcpy, because a PointCloud2 field may be unaligned
    const std::uint8_t * point = data + static_cast<std::size_t>(idx) * layout.point_step;
    float3 position;
    memcpy(&position.x, point + layout.x_offset, sizeof(float));
    memcpy(&position.y, point + layout.y_offset, sizeof(float));
    memcpy(&position.z, point + layout.z_offset, sizeof(float));
    return transform_point(transform, position);
  }
};

}  // namespace

template <typename PointAccessor>
__global__ void cropBoxKernel(
  const PointAccessor points, std::uint32_t * __restrict__ output_crop_mask,
  std::uint8_t * __restrict__ output_nan_mask, int num_points,
  const CropBoxParameters * __restrict__ crop_box_parameters_ptr, int num_crop_boxes)
{
  for (int idx = blockIdx.x * blockDim.x + threadIdx.x; idx < num_points;
       idx += blockDim.x * gridDim.x) {
    if (!points.is_valid(idx)) {
      continue;
    }
    const float3 position = points.position(idx);
    const float x = position.x;
    const float y = position.y;
    const float z = position.z;

    if (!isfinite(x) || !isfinite(y) || !isfinite(z)) {
      output_nan_mask[idx] = 1;
      continue;
    }

    std::uint32_t passed_crop_box_mask = 1;

    for (int i = 0; i < num_crop_boxes; i++) {
      const CropBoxParameters & crop_box_parameters = crop_box_parameters_ptr[i];
      const float & min_x = crop_box_parameters.min_x;
      const float & min_y = crop_box_parameters.min_y;
      const float & min_z = crop_box_parameters.min_z;
      const float & max_x = crop_box_parameters.max_x;
      const float & max_y = crop_box_parameters.max_y;
      const float & max_z = crop_box_parameters.max_z;
      const bool negative = crop_box_parameters.negative;

      // Check if point is inside the box
      const bool point_is_inside =
        (x > min_x && x < max_x) && (y > min_y && y < max_y) && (z > min_z && z < max_z);

      // If negative mode (negative == true): remove points within the box → preserve points outside
      // If positive mode (negative == false): remove points outside the box → preserve points
      // inside
      const bool should_preserve = negative ? !point_is_inside : point_is_inside;
      passed_crop_box_mask &= should_preserve;
    }

    output_crop_mask[idx] = passed_crop_box_mask;
  }
}

__global__ void transformPointsInPlaceKernel(
  std::uint8_t * __restrict__ data, const PointCloud2Layout layout, const TransformStruct transform,
  int num_points)
{
  for (int idx = blockIdx.x * blockDim.x + threadIdx.x; idx < num_points;
       idx += blockDim.x * gridDim.x) {
    const float3 position = PointCloud2Accessor{data, layout, transform}.position(idx);
    std::uint8_t * point = data + static_cast<std::size_t>(idx) * layout.point_step;
    memcpy(point + layout.x_offset, &position.x, sizeof(float));
    memcpy(point + layout.y_offset, &position.y, sizeof(float));
    memcpy(point + layout.z_offset, &position.z, sizeof(float));
  }
}

__global__ void combineMasksKernel(
  const std::uint32_t * __restrict__ mask1, const std::uint32_t * __restrict__ mask2,
  int num_points, std::uint32_t * __restrict__ output_mask)
{
  int idx = blockIdx.x * blockDim.x + threadIdx.x;
  if (idx < num_points) {
    output_mask[idx] = mask1[idx] & mask2[idx];
  }
}

template <typename OutputPointT>
__global__ void extractPointsKernel(
  InputPointType * __restrict__ input_points, std::uint32_t * __restrict__ masks,
  std::uint32_t * __restrict__ indices, int num_points, OutputPointT * __restrict__ output_points)
{
  int idx = blockIdx.x * blockDim.x + threadIdx.x;
  if (idx < num_points && masks[idx] == 1) {
    InputPointType & input_point = input_points[idx];
    OutputPointT & output_point = output_points[indices[idx] - 1];
    output_point.x = input_point.x;
    output_point.y = input_point.y;
    output_point.z = input_point.z;
    output_point.intensity = input_point.intensity;
    output_point.return_type = input_point.return_type;
    output_point.channel = input_point.channel;
    if constexpr (std::is_same_v<OutputPointT, autoware::point_types::PointXYZIRCT>) {
      output_point.time_stamp = input_point.time_stamp;
    }
  }
}

void ringKeysLaunch(
  const InputPointType * input_points, std::uint16_t * ring_keys, int num_points,
  int threads_per_block, int blocks_per_grid, cudaStream_t & stream)
{
  ringKeysKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    input_points, ring_keys, num_points);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

void maxRingSizeLaunch(
  const std::uint16_t * sorted_ring_keys, int num_points, std::uint32_t * output_max,
  int threads_per_block, int blocks_per_grid, cudaStream_t & stream)
{
  maxRingSizeKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    sorted_ring_keys, num_points, output_max);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

void transformPointsLaunch(
  const InputPointType * input_points, const std::uint32_t * point_indices,
  InputPointType * output_points, int num_points, TransformStruct transform, int threads_per_block,
  int blocks_per_grid, cudaStream_t & stream)
{
  transformPointsKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    input_points, point_indices, output_points, num_points, transform);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

void cropBoxLaunch(
  InputPointType * d_points, std::uint32_t * output_crop_mask, std::uint8_t * output_nan_mask,
  int num_points, const CropBoxParameters * crop_box_parameters_ptr, int num_crop_boxes,
  int threads_per_block, int blocks_per_grid, cudaStream_t & stream)
{
  cropBoxKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    InputPointAccessor{d_points}, output_crop_mask, output_nan_mask, num_points,
    crop_box_parameters_ptr, num_crop_boxes);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

void cropBoxLaunch(
  const std::uint8_t * data, const PointCloud2Layout & layout, const TransformStruct & transform,
  std::uint32_t * output_crop_mask, std::uint8_t * output_nan_mask, int num_points,
  const CropBoxParameters * crop_box_parameters_ptr, int num_crop_boxes, int threads_per_block,
  int blocks_per_grid, cudaStream_t stream)
{
  cropBoxKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    PointCloud2Accessor{data, layout, transform}, output_crop_mask, output_nan_mask, num_points,
    crop_box_parameters_ptr, num_crop_boxes);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

void transformPointsInPlaceLaunch(
  std::uint8_t * data, const PointCloud2Layout & layout, const TransformStruct & transform,
  int num_points, int threads_per_block, int blocks_per_grid, cudaStream_t stream)
{
  transformPointsInPlaceKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    data, layout, transform, num_points);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

void combineMasksLaunch(
  const std::uint32_t * mask1, const std::uint32_t * mask2, int num_points,
  std::uint32_t * output_mask, int threads_per_block, int blocks_per_grid, cudaStream_t & stream)
{
  combineMasksKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    mask1, mask2, num_points, output_mask);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

template <typename OutputPointT>
void extractPointsLaunch(
  InputPointType * input_points, std::uint32_t * masks, std::uint32_t * indices, int num_points,
  OutputPointT * output_points, int threads_per_block, int blocks_per_grid, cudaStream_t & stream)
{
  extractPointsKernel<<<blocks_per_grid, threads_per_block, 0, stream>>>(
    input_points, masks, indices, num_points, output_points);
  CHECK_CUDA_ERROR(cudaGetLastError());
}

template void extractPointsLaunch<autoware::point_types::PointXYZIRC>(
  InputPointType *, std::uint32_t *, std::uint32_t *, int, autoware::point_types::PointXYZIRC *,
  int, int, cudaStream_t &);
template void extractPointsLaunch<autoware::point_types::PointXYZIRCT>(
  InputPointType *, std::uint32_t *, std::uint32_t *, int, autoware::point_types::PointXYZIRCT *,
  int, int, cudaStream_t &);

}  // namespace autoware::cuda_pointcloud_preprocessor
