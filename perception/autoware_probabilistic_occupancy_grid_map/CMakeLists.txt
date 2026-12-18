cmake_minimum_required(VERSION 3.14)
project(autoware_probabilistic_occupancy_grid_map)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(CUDA)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

if(NOT ${CUDA_FOUND})
  message(WARNING "cuda was not found, so only LaserscanBasedOccupancyGridMapNode and VirtualScanNode will be built.")
else()
  add_definitions(-DUSE_CUDA)
endif()

include_directories(
  include
  SYSTEM
    ${EIGEN3_INCLUDE_DIR}
    ${grid_map_ros_INCLUDE_DIRS}
)

if(${CUDA_FOUND})
  include_directories(
    SYSTEM
      ${CUDA_INCLUDE_DIRS}
  )

  # cSpell: ignore expt
  list(APPEND CUDA_NVCC_FLAGS --expt-relaxed-constexpr -diag-suppress 20012 --compiler-options -fPIC)
  list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_75,code=sm_75)
  list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_86,code=sm_86)
  list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_87,code=sm_87)
  list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_89,code=sm_89)
  if(CUDA_VERSION VERSION_GREATER_EQUAL "12.8")
    if(CUDA_VERSION VERSION_LESS "13.0")
      list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_101,code=sm_101)
    else()  # CUDA 13.0 renamed SM101 to SM110
      list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_110,code=sm_110)
    endif()
    list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_120,code=sm_120)
    list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_120,code=compute_120)
  else()
    list(APPEND CUDA_NVCC_FLAGS -gencode arch=compute_89,code=compute_89)
  endif()

  set(CUDA_SEPARABLE_COMPILATION ON)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)

  cuda_add_library(${PROJECT_NAME}_cuda SHARED
    lib/costmap_2d/occupancy_grid_map_fixed_kernel.cu
    lib/costmap_2d/occupancy_grid_map_projective_kernel.cu
    lib/updater/binary_bayes_filter_updater_kernel.cu
    lib/updater/log_odds_bayes_filter_updater_kernel.cu
    lib/utils/utils_kernel.cu
  )

  target_link_libraries(${PROJECT_NAME}_cuda
    ${CUDA_LIBRARIES}
  )

  ament_auto_add_library(${PROJECT_NAME}_common SHARED
    lib/costmap_2d/occupancy_grid_map_base.cpp
    lib/updater/binary_bayes_filter_updater.cpp
    lib/utils/utils.cpp
  )
  target_link_libraries(${PROJECT_NAME}_common
    ${PCL_LIBRARIES}
    ${PROJECT_NAME}_cuda
  )

  # PointcloudBasedOccupancyGridMap
  ament_auto_add_library(pointcloud_based_occupancy_grid_map SHARED
    src/pointcloud_based_occupancy_grid_map/pointcloud_based_occupancy_grid_map_node.cpp
    lib/costmap_2d/occupancy_grid_map_fixed.cpp
    lib/costmap_2d/occupancy_grid_map_projective.cpp
  )

  target_link_libraries(pointcloud_based_occupancy_grid_map
    ${PCL_LIBRARIES}
    ${PROJECT_NAME}_common
    ${PROJECT_NAME}_cuda
  )

  autoware_agnocast_wrapper_setup(pointcloud_based_occupancy_grid_map)

  autoware_agnocast_wrapper_register_node(pointcloud_based_occupancy_grid_map
    PLUGIN "autoware::occupancy_grid_map::PointcloudBasedOccupancyGridMapNode"
    EXECUTABLE pointcloud_based_occupancy_grid_map_node
    AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
    ROS2_EXECUTOR SingleThreadedExecutor
  )

  # GridMapFusionNode
  ament_auto_add_library(synchronized_grid_map_fusion SHARED
    src/fusion/synchronized_grid_map_fusion_node.cpp
    lib/fusion_policy/fusion_policy.cpp
    lib/costmap_2d/occupancy_grid_map_fixed.cpp
    lib/updater/log_odds_bayes_filter_updater.cpp
    lib/utils/utils.cpp
  )

  target_link_libraries(synchronized_grid_map_fusion
    ${PCL_LIBRARIES}
  )

  rclcpp_components_register_node(synchronized_grid_map_fusion
    PLUGIN "autoware::occupancy_grid_map::GridMapFusionNode"
    EXECUTABLE synchronized_grid_map_fusion_node
  )
else()
  ament_auto_add_library(${PROJECT_NAME}_common SHARED
    lib/costmap_2d/occupancy_grid_map_base.cpp
    lib/updater/binary_bayes_filter_updater.cpp
    lib/utils/utils.cpp
  )

  target_link_libraries(${PROJECT_NAME}_common
    ${PCL_LIBRARIES}
  )
endif()


# LaserscanBasedOccupancyGridMap
ament_auto_add_library(laserscan_based_occupancy_grid_map SHARED
  src/laserscan_based_occupancy_grid_map/laserscan_based_occupancy_grid_map_node.cpp
  lib/costmap_2d/occupancy_grid_map.cpp
)

target_link_libraries(laserscan_based_occupancy_grid_map
  ${PCL_LIBRARIES}
  ${PROJECT_NAME}_common
)

rclcpp_components_register_node(laserscan_based_occupancy_grid_map
  PLUGIN "autoware::occupancy_grid_map::LaserscanBasedOccupancyGridMapNode"
  EXECUTABLE laserscan_based_occupancy_grid_map_node
)

# VirtualScan
ament_auto_add_library(virtual_scan SHARED
  src/virtual_scan/virtual_scan_node.cpp
  src/virtual_scan/virtual_scan.cpp
)

rclcpp_components_register_node(virtual_scan
  PLUGIN "autoware::occupancy_grid_map::VirtualScanNode"
  EXECUTABLE virtual_scan_node
)


if(${CUDA_FOUND})
  install(
    TARGETS ${PROJECT_NAME}_cuda
    DESTINATION lib
  )
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(autoware_point_types REQUIRED)

  ament_add_gtest(test_virtual_scan
    test/test_virtual_scan.cpp
  )
  target_include_directories(test_virtual_scan PRIVATE src)
  target_include_directories(test_virtual_scan SYSTEM PRIVATE
    ${autoware_point_types_INCLUDE_DIRS}
  )
  target_link_libraries(test_virtual_scan
    ${PCL_LIBRARIES}
    virtual_scan
  )
endif()

autoware_ament_auto_package(
  INSTALL_TO_SHARE
    launch
    config
)

# test
# Temporary disabled, tracked by:
# https://github.com/autowarefoundation/autoware_universe/issues/7724
#if(BUILD_TESTING)
#  # launch_testing
#  find_package(launch_testing_ament_cmake REQUIRED)
#  add_launch_test(test/test_pointcloud_based_method.py)
#  add_launch_test(test/test_synchronized_grid_map_fusion_node.py)
#
#  # gtest
#  ament_add_gtest(test_utils
#    test/test_utils.cpp
#  )
#  ament_add_gtest(costmap_unit_tests
#    test/cost_value_test.cpp
#  )
#  ament_add_gtest(fusion_policy_unit_tests
#    test/fusion_policy_test.cpp
#    lib/fusion_policy/fusion_policy.cpp
#  )
#  ament_add_gtest(occupancy_grid_map_projective_unit_tests
#    test/occupancy_grid_map_projective_test.cpp
#  )
#  target_link_libraries(test_utils
#    ${CUDA_LIBRARIES}
#    ${PCL_LIBRARIES}
#    ${PROJECT_NAME}_common
#    ${PROJECT_NAME}_cuda
#  )
#  target_link_libraries(occupancy_grid_map_projective_unit_tests
#    pointcloud_based_occupancy_grid_map
#  )
#  target_include_directories(costmap_unit_tests PRIVATE "include")
#  target_include_directories(fusion_policy_unit_tests PRIVATE "include")
#endif()
