cmake_minimum_required(VERSION 3.14)
project(autoware_cuda_pointcloud_preprocessor)

find_package(ament_cmake_auto REQUIRED)
find_package(CUDA)

if("$ENV{ENABLE_AGNOCAST}")
  find_package(agnocastlib)
endif()

if(NOT ${CUDA_FOUND})
  message(WARNING "cuda was not found, so the autoware_cuda_pointcloud_preprocessor package will not be built.")
  return()
elseif(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(CMAKE_CUDA_FLAGS ${CMAKE_CUDA_FLAGS} "-g -G")
  set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} "-g -G")
endif()

if("$ENV{ENABLE_AGNOCAST}" AND NOT agnocastlib_FOUND)
  message(FATAL_ERROR "agnocastlib is required when Agnocast is enabled")
endif()

ament_auto_find_build_dependencies()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Wunused-function)
endif()

if("$ENV{ENABLE_AGNOCAST}")
    message("Agnocast support is enabled")
    add_definitions(-DUSE_AGNOCAST_ENABLED)
endif()

if(BUILD_TESTING)
    list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)
    find_package(ament_lint_auto REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

include_directories(
    include
    SYSTEM
    ${CUDA_INCLUDE_DIRS}
)

# cSpell: ignore expt
list(APPEND CUDA_NVCC_FLAGS "--expt-relaxed-constexpr -diag-suppress 20012")
list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_75,code=sm_75")
list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_86,code=sm_86")
list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_87,code=sm_87")
list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_89,code=sm_89")
if(CUDA_VERSION VERSION_GREATER_EQUAL "12.8")
  if(CUDA_VERSION VERSION_LESS "13.0")
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_101,code=sm_101")
  else()  # CUDA 13.0 renamed SM101 to SM110
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_110,code=sm_110")
  endif()
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_120,code=sm_120")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_120,code=compute_120")
else()
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_89,code=compute_89")
endif()

# __host__ or __device__ annotation on lambda requires --extended-lambda nvcc flag
list(APPEND CUDA_NVCC_FLAGS "--extended-lambda")

# cSpell: ignore fmad
# NOTE(manato): adding `--fmad=false` can reduce numerical discrepancies between CPU implementations
# and GPU implementations of the filters. But a slight performance impact can also be introduced
# To prioritize performance, the flag is disabled
#
# list(APPEND CUDA_NVCC_FLAGS "--fmad=false")

################################################################################
### cuda_pointcloud_preprocessor ###
cuda_add_library(cuda_pointcloud_preprocessor_lib SHARED
  src/cuda_concatenate_data/cuda_combine_cloud_handler.cpp
  src/cuda_concatenate_data/cuda_combine_cloud_handler_kernel.cu
  src/cuda_pointcloud_preprocessor/cuda_pointcloud_preprocessor.cu
  src/cuda_pointcloud_preprocessor/common_kernels.cu
  src/cuda_pointcloud_preprocessor/masked_gather.cu
  src/cuda_pointcloud_preprocessor/outlier_kernels.cu
  src/cuda_outlier_filter/cuda_polar_voxel_noise_filter.cu
  src/cuda_pointcloud_preprocessor/undistort_kernels.cu
  src/cuda_downsample_filter/cuda_voxel_grid_downsample_filter.cu
  src/cuda_downsample_filter/cuda_random_downsample_filter.cu
  src/cuda_outlier_filter/cuda_polar_voxel_outlier_filter.cu
  src/cuda_crop_box_filter/cuda_crop_box_filter.cu
)

target_link_libraries(cuda_pointcloud_preprocessor_lib
  ${autoware_pointcloud_preprocessor_TARGETS}
  ${cuda_blackboard_LIBRARIES}
)

target_include_directories(cuda_pointcloud_preprocessor_lib SYSTEM PRIVATE
  ${autoware_pointcloud_preprocessor_INCLUDE_DIRS}
  ${autoware_point_types_INCLUDE_DIRS}
  ${autoware_sensing_msgs_INCLUDE_DIRS}
  ${cuda_blackboard_INCLUDE_DIRS}
  ${diagnostic_msgs_INCLUDE_DIRS}
  ${geometry_msgs_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${rclcpp_components_INCLUDE_DIRS}
  ${rcl_interfaces_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${tf2_msgs_INCLUDE_DIRS}
  ${autoware_cuda_utils_INCLUDE_DIRS}
)

if("$ENV{ENABLE_AGNOCAST}")
    target_include_directories(cuda_pointcloud_preprocessor_lib SYSTEM PRIVATE
        ${autoware_agnocast_wrapper_INCLUDE_DIRS}
        ${agnocastlib_INCLUDE_DIRS}
    )
    target_link_libraries(cuda_pointcloud_preprocessor_lib
        ${agnocastlib_LIBRARIES}
    )
endif()


# Targets
ament_auto_add_library(cuda_pointcloud_preprocessor SHARED
  src/cuda_concatenate_data/cuda_concatenate_and_time_sync_node.cpp
  src/cuda_pointcloud_preprocessor/cuda_pointcloud_preprocessor_node.cpp
  src/cuda_downsample_filter/cuda_voxel_grid_downsample_filter_node.cpp
  src/cuda_downsample_filter/cuda_random_downsample_filter_node.cpp
  src/cuda_outlier_filter/cuda_polar_voxel_outlier_filter_node.cpp
  src/cuda_outlier_filter/cuda_polar_voxel_noise_filter_node.cpp
  src/cuda_crop_box_filter/cuda_crop_box_filter_node.cpp
)

target_link_libraries(cuda_pointcloud_preprocessor
  ${CUDA_LIBRARIES}
  ${diagnostic_msgs_LIBRARIES}
  cuda_pointcloud_preprocessor_lib
)

# ========== Concatenate and Sync data ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaPointCloudConcatenateDataSynchronizerComponent"
  EXECUTABLE cuda_concatenate_and_time_sync_node)

# ========== Pointcloud preprocessor ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaPointcloudPreprocessorNode"
  EXECUTABLE cuda_pointcloud_preprocessor_node
)

# ========== VoxelGrid downsample filter ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaVoxelGridDownsampleFilterNode"
  EXECUTABLE cuda_voxel_grid_downsample_filter_node
)

# ========== PolarVoxel outlier filter ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaPolarVoxelOutlierFilterNode"
  EXECUTABLE cuda_polar_voxel_outlier_filter_node
)

# ========== PolarVoxel noise filter ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaPolarVoxelNoiseFilterNode"
  EXECUTABLE cuda_polar_voxel_noise_filter_node
)

# ========== CropBox filter ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaCropBoxFilterNode"
  EXECUTABLE cuda_crop_box_filter_node
)

# ========== Random downsample filter ==========
rclcpp_components_register_node(cuda_pointcloud_preprocessor
  PLUGIN "autoware::cuda_pointcloud_preprocessor::CudaRandomDownsampleFilterNode"
  EXECUTABLE cuda_random_downsample_filter_node
)

################################################################################
# Tests (registered here, after the library target exists)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cuda_combine_cloud_handler
    test/cuda_concatenate_data/test_cuda_combine_cloud_handler.cpp)
  ament_target_dependencies(test_cuda_combine_cloud_handler
    autoware_cuda_utils
    autoware_pointcloud_preprocessor
    autoware_point_types
    autoware_sensing_msgs
    autoware_utils
    builtin_interfaces
    cuda_blackboard
    geometry_msgs
    nav_msgs
    rclcpp
    sensor_msgs
    tf2
  )
  target_link_libraries(test_cuda_combine_cloud_handler
    cuda_pointcloud_preprocessor_lib
    ${CUDA_LIBRARIES}
  )
  target_include_directories(test_cuda_combine_cloud_handler SYSTEM PRIVATE ${CUDA_INCLUDE_DIRS})
endif()

################################################################################
# Install
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  ament_add_gtest(test_cuda_pointcloud_preprocessor
    test/test_cuda_pointcloud_preprocessor.cpp
  )
  target_link_libraries(test_cuda_pointcloud_preprocessor
    cuda_pointcloud_preprocessor_lib
    autoware_cuda_utils::autoware_cuda_utils
    ${CUDA_LIBRARIES}
  )
  target_include_directories(test_cuda_pointcloud_preprocessor SYSTEM PRIVATE
    ${autoware_cuda_utils_INCLUDE_DIRS}
    ${autoware_pointcloud_preprocessor_INCLUDE_DIRS}
    ${autoware_point_types_INCLUDE_DIRS}
    ${cuda_blackboard_INCLUDE_DIRS}
  )

  ament_add_gtest(test_cuda_crop_box_filter
    test/test_cuda_crop_box_filter.cpp
  )
  target_link_libraries(test_cuda_crop_box_filter
    cuda_pointcloud_preprocessor_lib
    autoware_cuda_utils::autoware_cuda_utils
    ${CUDA_LIBRARIES}
  )
  target_include_directories(test_cuda_crop_box_filter SYSTEM PRIVATE
    ${autoware_cuda_utils_INCLUDE_DIRS}
    ${autoware_pointcloud_preprocessor_INCLUDE_DIRS}
    ${autoware_point_types_INCLUDE_DIRS}
    ${cuda_blackboard_INCLUDE_DIRS}
  )

  ament_add_gtest(test_cuda_random_downsample_filter
    test/test_cuda_random_downsample_filter.cpp
  )
  target_link_libraries(test_cuda_random_downsample_filter
    cuda_pointcloud_preprocessor_lib
    autoware_cuda_utils::autoware_cuda_utils
    ${CUDA_LIBRARIES}
  )
  target_include_directories(test_cuda_random_downsample_filter SYSTEM PRIVATE
    ${autoware_cuda_utils_INCLUDE_DIRS}
    ${autoware_pointcloud_preprocessor_INCLUDE_DIRS}
    ${autoware_point_types_INCLUDE_DIRS}
    ${cuda_blackboard_INCLUDE_DIRS}
  )
endif()

install(
  TARGETS cuda_pointcloud_preprocessor_lib
  LIBRARY DESTINATION lib
)

ament_auto_package()

# Set ROS_DISTRO macros
set(ROS_DISTRO $ENV{ROS_DISTRO})
if(${ROS_DISTRO} STREQUAL "rolling")
    add_compile_definitions(ROS_DISTRO_ROLLING)
elseif(${ROS_DISTRO} STREQUAL "foxy")
    add_compile_definitions(ROS_DISTRO_FOXY)
elseif(${ROS_DISTRO} STREQUAL "galactic")
    add_compile_definitions(ROS_DISTRO_GALACTIC)
elseif(${ROS_DISTRO} STREQUAL "humble")
    add_compile_definitions(ROS_DISTRO_HUMBLE)
endif()
