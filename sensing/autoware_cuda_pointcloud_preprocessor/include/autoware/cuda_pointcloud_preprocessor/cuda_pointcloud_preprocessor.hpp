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

#ifndef AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_POINTCLOUD_PREPROCESSOR_HPP_
#define AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_POINTCLOUD_PREPROCESSOR_HPP_

#include "autoware/cuda_pointcloud_preprocessor/point_types.hpp"
#include "autoware/cuda_pointcloud_preprocessor/types.hpp"
#include "autoware/cuda_pointcloud_preprocessor/undistort_kernels.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <autoware/cuda_utils/thrust_utils.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <thrust/device_vector.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{

struct PreprocessorCapacity
{
  std::size_t max_input_point_count{0};
};

struct ProcessingStats
{
  // Points that were undistorted: those of the input, up to the capacity. They include the points
  // that the later stages remove.
  int num_undistorted_points{0};
  // Undistorted points without a twist nearby, or without an IMU sample nearby if the IMU is used
  int mismatch_count{0};
  int num_crop_box_passed_points{0};
  int num_nan_points{0};
  int max_points_per_ring{0};
};

class CudaPointcloudPreprocessor
{
public:
  enum class UndistortionType { Invalid, Undistortion2D, Undistortion3D };
  enum class OutputPointFormat { XYZIRC, XYZIRCT };

  CudaPointcloudPreprocessor(
    const PreprocessorCapacity & capacity, OutputPointFormat output_point_format);

  void setCropBoxParameters(const std::vector<CropBoxParameters> & crop_box_parameters);
  void setRingOutlierFilterParameters(const RingOutlierFilterParameters & ring_outlier_parameters);
  void setRingOutlierFilterActive(const bool enable_filter);
  void setUndistortionType(const UndistortionType & undistortion_type);
  /// Whether the angular velocities passed to `process()` are used. If so, they are expected, and
  /// points without one nearby count towards the timestamp mismatch.
  void setUseImu(bool use_imu);

  void preallocateOutput();
  [[nodiscard]] ProcessingStats getProcessingStats() const { return stats_; }

  std::unique_ptr<cuda_blackboard::CudaPointCloud2> process(
    const sensor_msgs::msg::PointCloud2 & input_pointcloud_msg,
    const geometry_msgs::msg::TransformStamped & transform_msg,
    const std::deque<geometry_msgs::msg::TwistWithCovarianceStamped> & twist_queue,
    const std::deque<geometry_msgs::msg::Vector3Stamped> & angular_velocity_queue);

private:
  static cudaStream_t initialize_stream();

  void initializeBuffers();
  void sortPointsByRing();

  CropBoxParameters self_crop_box_parameters_{};
  CropBoxParameters mirror_crop_box_parameters_{};
  RingOutlierFilterParameters ring_outlier_parameters_{};
  UndistortionType undistortion_type_{UndistortionType::Invalid};
  bool use_imu_{false};
  bool enable_ring_outlier_filter_{true};

  PreprocessorCapacity capacity_{};
  // Points of the current frame, after truncation to capacity_.max_input_point_count. Every
  // buffer holds the capacity; every kernel and library call covers exactly this many.
  std::size_t num_raw_points_{};

  OutputPointFormat output_point_format_;
  std::size_t output_point_step_{};
  std::vector<sensor_msgs::msg::PointField> point_fields_;
  std::unique_ptr<cuda_blackboard::CudaPointCloud2> output_pointcloud_ptr_;

  cudaStream_t stream_{};
  int max_blocks_per_grid_{};
  const int threads_per_block_{256};
  cudaMemPool_t device_memory_pool_{};

  ProcessingStats stats_;

  // Ring ordering: a stable radix sort of the point indices by ring key gives the input
  // order within each ring, rings contiguous, without an organized layout.
  thrust::device_vector<InputPointType> device_input_points_;
  thrust::device_vector<std::uint16_t> device_ring_keys_;
  thrust::device_vector<std::uint16_t> device_sorted_ring_keys_;
  thrust::device_vector<std::uint32_t> device_point_indices_;
  thrust::device_vector<std::uint32_t> device_sorted_point_indices_;

  thrust::device_vector<std::uint8_t> device_scratch_workspace_;
  std::size_t workspace_bytes_{0};

  // Pointcloud preprocessing buffers
  thrust::device_vector<InputPointType> device_transformed_points_;
  thrust::device_vector<std::uint32_t> device_crop_mask_;
  thrust::device_vector<std::uint8_t> device_nan_mask_;
  thrust::device_vector<std::uint8_t> device_mismatch_mask_;
  thrust::device_vector<std::uint32_t> device_ring_outlier_mask_;
  thrust::device_vector<std::uint32_t> device_indices_;
  std::vector<MotionBin2D> host_motion_bins_2d_;
  std::vector<MotionBin3D> host_motion_bins_3d_;
  thrust::device_vector<MotionBin2D> device_motion_bins_2d_;
  thrust::device_vector<MotionBin3D> device_motion_bins_3d_;
  thrust::device_vector<CropBoxParameters> device_crop_box_structs_;
  // Layout of `device_processing_stats_` and of the host buffer it is read back into
  static constexpr std::size_t crop_box_passed_stat_index = 0U;
  static constexpr std::size_t nan_stat_index = 1U;
  static constexpr std::size_t mismatch_stat_index = 2U;
  static constexpr std::size_t max_points_per_ring_stat_index = 3U;
  static constexpr std::size_t processing_stat_count = 4U;
  thrust::device_vector<std::uint32_t> device_processing_stats_;
};

}  // namespace autoware::cuda_pointcloud_preprocessor

#endif  // AUTOWARE__CUDA_POINTCLOUD_PREPROCESSOR__CUDA_POINTCLOUD_PREPROCESSOR_HPP_
