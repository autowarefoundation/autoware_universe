cmake_minimum_required(VERSION 3.14)
project(autoware_compare_map_segmentation)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenMP)

include_directories(
  include
  SYSTEM
  ${Boost_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GRID_MAP_INCLUDE_DIR}
)

add_library(${PROJECT_NAME} SHARED
  lib/voxel_grid_map_loader.cpp
  src/distance_based_compare_map_filter/node.cpp
  src/voxel_based_approximate_compare_map_filter/node.cpp
  src/voxel_based_compare_map_filter/node.cpp
  src/voxel_distance_based_compare_map_filter/node.cpp
  src/compare_elevation_map_filter/node.cpp
  src/lanelet_elevation_filter/node.cpp
  src/lanelet_elevation_filter/lanelet_elevation_filter.cpp
  src/lanelet_elevation_filter/grid_processor.cpp
)

target_link_libraries(${PROJECT_NAME}
  autoware_pointcloud_preprocessor::pointcloud_preprocessor_filter_base
  ${autoware_utils_system_TARGETS}
  ${Boost_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
)

if(pcl_conversions_TARGETS)
  set(pcl_conversions_deps ${pcl_conversions_TARGETS})
else()
  ament_libraries_deduplicate(pcl_conversions_deps ${pcl_conversions_LIBRARIES})
endif()
if(tf2_sensor_msgs_TARGETS)
  set(tf2_sensor_msgs_deps ${tf2_sensor_msgs_TARGETS})
else()
  ament_libraries_deduplicate(tf2_sensor_msgs_deps ${tf2_sensor_msgs_LIBRARIES})
endif()

ament_libraries_deduplicate(map_libraries
  ${autoware_qos_utils_LIBRARIES}
  ${grid_map_pcl_LIBRARIES}
  ${grid_map_ros_LIBRARIES}
  ${autoware_utils_LIBRARIES}
  ${lanelet2_core_LIBRARIES}
  ${lanelet2_projection_LIBRARIES}
  ${lanelet2_routing_LIBRARIES}
)
target_include_directories(${PROJECT_NAME} PUBLIC
  ${autoware_qos_utils_INCLUDE_DIRS}
  ${grid_map_pcl_INCLUDE_DIRS}
  ${grid_map_ros_INCLUDE_DIRS}
  ${autoware_utils_INCLUDE_DIRS}
  ${lanelet2_core_INCLUDE_DIRS}
  ${lanelet2_projection_INCLUDE_DIRS}
  ${lanelet2_routing_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
  ${tf2_sensor_msgs_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${sensor_msgs_TARGETS}
  ${autoware_internal_debug_msgs_TARGETS}
  ${autoware_map_msgs_TARGETS}
  ${autoware_lanelet2_utils_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${visualization_msgs_TARGETS}
  ${pcl_conversions_deps}
  ${tf2_sensor_msgs_deps}
  ${map_libraries}
)

if(OPENMP_FOUND)
  set_target_properties(${PROJECT_NAME} PROPERTIES
    COMPILE_FLAGS ${OpenMP_CXX_FLAGS}
    LINK_FLAGS ${OpenMP_CXX_FLAGS}
  )
endif()

# ========== Compare Map Filter ==========
# -- Distance Based Compare Map Filter --
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::compare_map_segmentation::DistanceBasedCompareMapFilterComponent"
  EXECUTABLE distance_based_compare_map_filter_node)

# -- Voxel Based Approximate Compare Map Filter --
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::compare_map_segmentation::VoxelBasedApproximateCompareMapFilterComponent"
  EXECUTABLE voxel_based_approximate_compare_map_filter_node)

# -- Voxel Based Compare Map Filter --
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::compare_map_segmentation::VoxelBasedCompareMapFilterComponent"
  EXECUTABLE voxel_based_compare_map_filter_node)

# -- Voxel Distance Based Compare Map Filter --
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::compare_map_segmentation::VoxelDistanceBasedCompareMapFilterComponent"
  EXECUTABLE voxel_distance_based_compare_map_filter_node)

# -- Compare Elevation Map Filter --
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::compare_map_segmentation::CompareElevationMapFilterComponent"
  EXECUTABLE compare_elevation_map_filter_node)

# -- Lanelet Elevation Filter --
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::compare_map_segmentation::LaneletElevationFilterComponent"
  EXECUTABLE lanelet_elevation_filter_node)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_auto_add_gtest(test_voxel_based_compare_map_filter
    test/test_voxel_based_compare_map_filter.cpp
  )
  target_link_libraries(test_voxel_based_compare_map_filter ${PROJECT_NAME})

  ament_auto_add_gtest(test_distance_based_compare_map_filter
    test/test_distance_based_compare_map_filter.cpp
  )
  target_link_libraries(test_distance_based_compare_map_filter ${PROJECT_NAME})

  ament_auto_add_gtest(test_voxel_based_approximate_compare_map_filter
    test/test_voxel_based_approximate_compare_map_filter.cpp
  )
  target_link_libraries(test_voxel_based_approximate_compare_map_filter ${PROJECT_NAME})

  ament_auto_add_gtest(test_voxel_distance_based_compare_map_filter
    test/test_voxel_distance_based_compare_map_filter.cpp
  )
  target_link_libraries(test_voxel_distance_based_compare_map_filter ${PROJECT_NAME})

  ament_auto_add_gtest(test_compare_elevation_map_filter
    test/test_compare_elevation_map_filter.cpp
  )
  target_link_libraries(test_compare_elevation_map_filter ${PROJECT_NAME})

endif()
autoware_ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
  data
)
