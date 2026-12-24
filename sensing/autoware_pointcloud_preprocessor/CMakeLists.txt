cmake_minimum_required(VERSION 3.14)
project(autoware_pointcloud_preprocessor)

find_package(autoware_cmake REQUIRED)
find_package(autoware_agnocast_wrapper REQUIRED)
autoware_package()

# Suppress CGAL warning
set(CGAL_DATA_DIR ".")

find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)
find_package(Boost REQUIRED)
find_package(PCL REQUIRED)
find_package(CGAL REQUIRED COMPONENTS Core)
find_package(tf2_sensor_msgs REQUIRED)
find_package(fmt REQUIRED)

include_directories(
  include
  SYSTEM
  ${Boost_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# Point layout checks (utility/memory.hpp), free of rclcpp for distortion_corrector_core.
add_library(pointcloud_preprocessor_memory_utils SHARED
  src/utility/memory.cpp
)
target_include_directories(pointcloud_preprocessor_memory_utils PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_include_directories(pointcloud_preprocessor_memory_utils SYSTEM PUBLIC
  ${autoware_point_types_INCLUDE_DIRS}
)
target_link_libraries(pointcloud_preprocessor_memory_utils PUBLIC
  ${sensor_msgs_TARGETS}
)

add_library(pointcloud_preprocessor_filter_base SHARED
  src/filter.cpp
)
target_link_libraries(pointcloud_preprocessor_filter_base pointcloud_preprocessor_memory_utils)

target_include_directories(pointcloud_preprocessor_filter_base PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
  ${autoware_point_types_INCLUDE_DIRS}
)

if(pcl_conversions_TARGETS)
  set(pcl_conversions_deps ${pcl_conversions_TARGETS})
else()
  ament_libraries_deduplicate(pcl_conversions_deps ${pcl_conversions_LIBRARIES})
endif()

ament_libraries_deduplicate(pointcloud_libraries
  ${autoware_utils_LIBRARIES}
  ${autoware_point_types_LIBRARIES}
)
target_include_directories(pointcloud_preprocessor_filter_base SYSTEM PUBLIC
  ${autoware_utils_INCLUDE_DIRS}
  ${autoware_point_types_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
)
target_link_libraries(pointcloud_preprocessor_filter_base
  ${message_filters_TARGETS}
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS}
  ${tf2_ros_TARGETS}
  ${pcl_ros_TARGETS}
  ${managed_transform_buffer_TARGETS}
  ${autoware_agnocast_wrapper_TARGETS}
  ${pcl_conversions_deps}
  ${pointcloud_libraries}
)

autoware_agnocast_wrapper_setup(pointcloud_preprocessor_filter_base)

add_library(faster_voxel_grid_downsample_filter SHARED
  src/downsample_filter/faster_voxel_grid_downsample_filter.cpp
)

target_include_directories(faster_voxel_grid_downsample_filter PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

target_include_directories(faster_voxel_grid_downsample_filter SYSTEM PUBLIC
  ${pcl_conversions_INCLUDE_DIRS}
)
target_link_libraries(faster_voxel_grid_downsample_filter
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS}
  ${pcl_conversions_deps}
)

# ROS-runtime-free core (no rclcpp/tf/pcl_ros). Links message targets directly to keep it that way.
add_library(concatenate_core SHARED
  src/concatenate_data/combine_cloud_handler.cpp
  src/concatenate_data/combine_cloud_handler_base.cpp
  src/concatenate_data/concatenation_diagnostics.cpp
  src/concatenate_data/cloud_concatenator.cpp
  src/concatenate_data/matching_policy.cpp
)
target_include_directories(concatenate_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
# Header-only dependencies (tf2 is used for LinearMath only).
target_include_directories(concatenate_core SYSTEM PUBLIC
  ${autoware_utils_INCLUDE_DIRS}
  ${autoware_point_types_INCLUDE_DIRS}
  ${point_cloud_msg_wrapper_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
)
target_link_libraries(concatenate_core PUBLIC
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${autoware_sensing_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}
  ${diagnostic_msgs_TARGETS}
)

add_library(concatenate_data SHARED
  src/concatenate_data/concatenate_pointclouds.cpp
)
target_link_libraries(concatenate_data concatenate_core)

target_include_directories(concatenate_data PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

# concatenate_data uses utils::is_data_layout_compatible_* from filter_base
target_link_libraries(concatenate_data pointcloud_preprocessor_filter_base)

target_include_directories(concatenate_data SYSTEM PUBLIC
  ${autoware_point_types_INCLUDE_DIRS}
  ${autoware_utils_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
)
target_link_libraries(concatenate_data
  ${autoware_sensing_msgs_TARGETS}
  ${autoware_vehicle_msgs_TARGETS}
  ${managed_transform_buffer_TARGETS}
  ${pcl_ros_TARGETS}
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS}
  ${tf2_ros_TARGETS}
  ${pcl_conversions_deps}
  ${pointcloud_libraries}
)

# Distortion corrector core, without rclcpp or tf.
find_package(autoware_utils_math REQUIRED)
add_library(distortion_corrector_core SHARED
  src/distortion_corrector/distortion_corrector.cpp
)
target_include_directories(distortion_corrector_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
# Header-only dependencies (tf2 is used for LinearMath only).
target_include_directories(distortion_corrector_core SYSTEM PUBLIC
  ${autoware_utils_INCLUDE_DIRS}
  ${autoware_point_types_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
)
target_link_libraries(distortion_corrector_core PRIVATE Sophus::Sophus)
target_link_libraries(distortion_corrector_core PUBLIC
  Eigen3::Eigen
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${autoware_utils_math_LIBRARIES}
  pointcloud_preprocessor_memory_utils
)

ament_auto_add_library(pointcloud_preprocessor_filter SHARED
  src/concatenate_data/concatenate_and_time_sync_node.cpp
  src/crop_box_filter/crop_box_filter_node.cpp
  src/time_synchronizer/time_synchronizer_node.cpp
  src/downsample_filter/voxel_grid_downsample_filter_node.cpp
  src/downsample_filter/random_downsample_filter_node.cpp
  src/downsample_filter/approximate_downsample_filter_node.cpp
  src/downsample_filter/pickup_based_voxel_grid_downsample_filter_node.cpp
  src/outlier_filter/ring_outlier_filter_node.cpp
  src/outlier_filter/radius_search_2d_outlier_filter_node.cpp
  src/outlier_filter/voxel_grid_outlier_filter_node.cpp
  src/outlier_filter/polar_voxel_outlier_filter_node.cpp
  src/outlier_filter/dual_return_outlier_filter_node.cpp
  src/outlier_filter/polar_voxel_noise_filter_node.cpp
  src/passthrough_filter/passthrough_filter_node.cpp
  src/passthrough_filter/passthrough_filter_uint16_node.cpp
  src/passthrough_filter/passthrough_uint16.cpp
  src/pointcloud_accumulator/pointcloud_accumulator_node.cpp
  src/vector_map_filter/lanelet2_map_filter_node.cpp
  src/distortion_corrector/distortion_corrector_node.cpp
  src/blockage_diag/blockage_detection.cpp
  src/blockage_diag/blockage_diag.cpp
  src/blockage_diag/blockage_diag_node.cpp
  src/blockage_diag/dust_detection.cpp
  src/blockage_diag/multi_frame_detection_aggregator.cpp
  src/blockage_diag/pointcloud2_to_depth_image.cpp
  src/polygon_remover/polygon_remover.cpp
  src/vector_map_filter/vector_map_inside_area_filter_node.cpp
  src/utility/geometry.cpp
  src/utility/point_cloud.cpp
  src/pointcloud_densifier/pointcloud_densifier_node.cpp
  src/pointcloud_densifier/occupancy_grid.cpp
)

target_link_libraries(pointcloud_preprocessor_filter
  pointcloud_preprocessor_filter_base
  faster_voxel_grid_downsample_filter
  concatenate_data
  ${Boost_LIBRARIES}
  opencv_core
  opencv_imgproc
  ${PCL_LIBRARIES}
  ${tf2_sensor_msgs_LIBRARIES}
  gmp
  CGAL::CGAL
  CGAL::CGAL_Core
)

target_include_directories(pointcloud_preprocessor_filter PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
  ${autoware_agnocast_wrapper_INCLUDE_DIRS}
)

# ========== Time synchronizer ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PointCloudDataSynchronizerComponent"
  EXECUTABLE time_synchronizer_node)

# ========== Concatenate data ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PointCloudConcatenationComponent"
  EXECUTABLE concatenate_pointclouds_node)

# ========== Concatenate and Sync data ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PointCloudConcatenateDataSynchronizerComponent"
  EXECUTABLE concatenate_and_time_sync_node)

# ========== CropBox ==========
autoware_agnocast_wrapper_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::CropBoxFilterComponent"
  EXECUTABLE crop_box_filter_node
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

# ========== Down Sampler Filter ==========
# -- Voxel Grid Downsample Filter --
autoware_agnocast_wrapper_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::VoxelGridDownsampleFilterComponent"
  EXECUTABLE voxel_grid_downsample_filter_node
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

# -- Pickup Based Voxel Grid Downsample Filter --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PickupBasedVoxelGridDownsampleFilterComponent"
  EXECUTABLE pickup_based_voxel_grid_downsample_filter_node)

# -- Random Downsample Filter --
autoware_agnocast_wrapper_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::RandomDownsampleFilterComponent"
  EXECUTABLE random_downsample_filter_node
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::ApproximateDownsampleFilterComponent"
  EXECUTABLE approximate_downsample_filter_node)

# ========== Outlier Filter ==========
# -- Ring Outlier Filter --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::RingOutlierFilterComponent"
  EXECUTABLE ring_outlier_filter_node)

# -- Voxel Grid Outlier Filter --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::VoxelGridOutlierFilterComponent"
  EXECUTABLE voxel_grid_outlier_filter_node)

# -- Polar Voxel Outlier Filter --
autoware_agnocast_wrapper_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PolarVoxelOutlierFilterComponent"
  EXECUTABLE polar_voxel_outlier_filter_node
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

# -- Polar Voxel Noise Filter --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PolarVoxelNoiseFilterComponent"
  EXECUTABLE polar_voxel_noise_filter_node)

# -- Radius Search 2D Outlier Filter --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::RadiusSearch2DOutlierFilterComponent"
  EXECUTABLE radius_search_2d_outlier_filter_node)

# -- DualReturn Outlier Filter--
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::DualReturnOutlierFilterComponent"
  EXECUTABLE dual_return_outlier_filter_node)

# ========== Passthrough Filter ==========
# -- Passthrough Filter --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PassThroughFilterComponent"
  EXECUTABLE passthrough_filter_node)

# -- Passthrough Filter Uint16 --
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PassThroughFilterUInt16Component"
  EXECUTABLE passthrough_filter_uint16_node)

# ========== Pointcloud Accumulator Filter ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PointcloudAccumulatorComponent"
  EXECUTABLE pointcloud_accumulator_node)

# ========== Vector Map Filter ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::Lanelet2MapFilterComponent"
  EXECUTABLE vector_map_filter_node)

# ========== Distortion Corrector ==========
target_link_libraries(pointcloud_preprocessor_filter distortion_corrector_core)
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::DistortionCorrectorComponent"
  EXECUTABLE distortion_corrector_node)

# ========== Blockage Diagnostics ===========
autoware_agnocast_wrapper_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::BlockageDiagComponent"
  EXECUTABLE blockage_diag_node
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

# ========== PolygonRemover ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PolygonRemoverComponent"
  EXECUTABLE polygon_remover_node)

set(CGAL_DO_NOT_WARN_ABOUT_CMAKE_BUILD_TYPE TRUE)
target_link_libraries(polygon_remover_node gmp CGAL CGAL::CGAL CGAL::CGAL_Core)

# ========== Vector Map Inside Area Filter ===========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::VectorMapInsideAreaFilterComponent"
  EXECUTABLE vector_map_inside_area_filter_node)

# ========== Pointcloud Densifier ==========
rclcpp_components_register_node(pointcloud_preprocessor_filter
  PLUGIN "autoware::pointcloud_preprocessor::PointCloudDensifierNode"
  EXECUTABLE pointcloud_densifier_node)

# Make sure launch directory is installed
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

install(
  TARGETS pointcloud_preprocessor_memory_utils pointcloud_preprocessor_filter_base
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS distortion_corrector_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS faster_voxel_grid_downsample_filter EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS concatenate_core concatenate_data EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

ament_export_dependencies(Eigen3 CGAL)
ament_export_targets(export_${PROJECT_NAME})

# Off by default so release builds don't pay for it: enable with -DBUILD_EXAMPLES=ON.
option(BUILD_EXAMPLES "Build the examples for this package" OFF)

if(BUILD_EXAMPLES)
  # Shows the core concatenating clouds with no node and no executor. Links concatenate_core only,
  # so a stray rclcpp dependency creeping back into the core breaks this build.
  add_executable(concatenate_without_ros_node
    examples/concatenate_without_ros_node.cpp
  )
  target_link_libraries(concatenate_without_ros_node concatenate_core)
endif()

# Python bindings of the concatenation and distortion corrector cores, for offline use. Messages
# cross the boundary as CDR bytes, so only these modules link rclcpp (for rclcpp::Serialization);
# the cores do not.
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
pybind11_add_module(_concatenate_pointclouds_pybind
  src/concatenate_data/concatenate_pointclouds_pybind.cpp
)
target_link_libraries(_concatenate_pointclouds_pybind PRIVATE concatenate_core rclcpp::rclcpp)
pybind11_add_module(_distortion_corrector_pybind
  src/distortion_corrector/distortion_corrector_pybind.cpp
)
target_link_libraries(_distortion_corrector_pybind PRIVATE distortion_corrector_core rclcpp::rclcpp)
ament_get_python_install_dir(python_install_dir)
install(TARGETS _concatenate_pointclouds_pybind _distortion_corrector_pybind
  DESTINATION "${python_install_dir}/${PROJECT_NAME}"
)
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR python/${PROJECT_NAME})

autoware_ament_auto_package(
  EXPORT_LIBRARY_TARGETS
  CONFIG_EXTRAS cmake/find_dependencies.cmake
  INSTALL_TO_SHARE
  launch
  config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest)

  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_utilities
    test/test_utilities.cpp
  )

  ament_add_gtest(test_azimuth_utils
    test/test_azimuth_utils.cpp
  )

  ament_add_gtest(test_distortion_corrector_node
    test/test_distortion_corrector_node.cpp
  )

  # Black-box characterization test used as a refactoring safety net for the
  # distortion_corrector module. See the comment at the top of the test for details.
  ament_add_gtest(test_distortion_corrector_node_characterization
    test/test_distortion_corrector_node_characterization.cpp
    TIMEOUT 180
  )

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_distortion_corrector_py
    test/test_distortion_corrector_py.py
  )

  ament_add_gtest(test_concatenate_node_unit
    test/test_concatenate_node_unit.cpp
  )

  ament_add_gtest(test_motion_correction_synthetic
    test/test_motion_correction_synthetic.cpp
  )

  ament_add_gtest(test_pickup_based_voxel_grid_downsample_filter_node
    test/test_pickup_based_voxel_grid_downsample_filter_node.cpp
  )

  ament_add_gtest(test_concatenation_info
    test/test_concatenation_info.cpp
  )

  ament_add_gtest(test_matching_policy
    test/test_matching_policy.cpp
  )

  ament_add_gtest(test_concatenation_diagnostics
    test/test_concatenation_diagnostics.cpp
  )

  ament_add_gtest(test_cloud_concatenator
    test/test_cloud_concatenator.cpp
  )

  ament_add_gtest(test_polar_voxel_noise_filter_node
    test/test_polar_voxel_noise_filter_node.cpp
  )

  ament_add_gtest(test_dual_return_outlier_filter_utils
    test/test_dual_return_outlier_filter_utils.cpp
  )

  ament_add_gtest(test_blockage_diag
    test/blockage_diag/test_blockage_diag.cpp
  )

  if(NOT "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
    ament_add_gtest(test_polar_voxel_outlier_filter_node
      test/test_polar_voxel_outlier_filter_node.cpp
    )
    target_link_libraries(test_polar_voxel_outlier_filter_node pointcloud_preprocessor_filter)

    ament_add_gtest(test_ring_outlier_filter_node
      test/test_ring_outlier_filter_node.cpp
    )
    target_link_libraries(test_ring_outlier_filter_node pointcloud_preprocessor_filter)

    ament_add_gtest(test_dual_return_outlier_filter_node
      test/test_dual_return_outlier_filter_node.cpp
    )
    target_link_libraries(test_dual_return_outlier_filter_node pointcloud_preprocessor_filter)

    ament_add_gtest(test_blockage_diag_node
      test/blockage_diag/test_blockage_diag_node.cpp
    )
    target_link_libraries(test_blockage_diag_node pointcloud_preprocessor_filter)

    ament_add_gtest(test_keep_input_fields
      test/test_keep_input_fields.cpp
    )
    target_link_libraries(test_keep_input_fields pointcloud_preprocessor_filter)

    ament_add_gtest(test_voxel_grid_downsample_filter_node
      test/test_voxel_grid_downsample_filter_node.cpp
    )
    target_link_libraries(test_voxel_grid_downsample_filter_node pointcloud_preprocessor_filter)
  endif()

  ament_add_gtest(test_pointcloud2_to_depth_image
    test/blockage_diag/test_pointcloud2_to_depth_image.cpp
  )

  ament_add_gtest(test_blockage_detection
    test/blockage_diag/test_blockage_detection.cpp
  )

  ament_add_gtest(test_dust_detection
    test/blockage_diag/test_dust_detection.cpp
  )

  ament_add_gtest(test_multi_frame_detection_aggregator
    test/blockage_diag/test_multi_frame_detection_aggregator.cpp
  )

  target_link_libraries(test_utilities pointcloud_preprocessor_filter)
  target_link_libraries(test_distortion_corrector_node pointcloud_preprocessor_filter)
  target_link_libraries(test_distortion_corrector_node_characterization
    pointcloud_preprocessor_filter
    ${rclcpp_components_TARGETS}
    ${tf2_ros_TARGETS}
  )
  target_link_libraries(test_concatenate_node_unit pointcloud_preprocessor_filter)
  target_link_libraries(test_motion_correction_synthetic pointcloud_preprocessor_filter fmt)
  target_link_libraries(test_pickup_based_voxel_grid_downsample_filter_node pointcloud_preprocessor_filter)
  target_link_libraries(test_concatenation_info concatenate_data)
  target_link_libraries(test_matching_policy concatenate_core)
  target_link_libraries(test_concatenation_diagnostics concatenate_core)
  target_link_libraries(test_cloud_concatenator concatenate_core)
  target_link_libraries(test_polar_voxel_noise_filter_node pointcloud_preprocessor_filter)
  target_link_libraries(test_blockage_diag pointcloud_preprocessor_filter)
  target_link_libraries(test_pointcloud2_to_depth_image pointcloud_preprocessor_filter)
  target_link_libraries(test_blockage_detection pointcloud_preprocessor_filter)
  target_link_libraries(test_dust_detection pointcloud_preprocessor_filter)
  target_link_libraries(test_multi_frame_detection_aggregator pointcloud_preprocessor_filter)

  add_ros_test(
    test/test_concatenate_node_component.py
    TIMEOUT "50"
  )

  # Black-box characterization test used as a refactoring safety net for the
  # concatenate_data module. See the comment at the top of the test for details.
  ament_add_gtest(test_concatenate_node_characterization
    test/test_concatenate_node_characterization.cpp
    TIMEOUT 180
  )
  find_package(rosgraph_msgs REQUIRED)
  target_link_libraries(test_concatenate_node_characterization
    pointcloud_preprocessor_filter
    ${rclcpp_components_TARGETS}
    ${rosgraph_msgs_TARGETS}
    ${tf2_ros_TARGETS}
  )

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_concatenate_pointclouds_py
    test/test_concatenate_pointclouds_py.py
  )

endif()
