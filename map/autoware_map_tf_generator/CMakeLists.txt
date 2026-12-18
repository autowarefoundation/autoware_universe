cmake_minimum_required(VERSION 3.14)
project(autoware_map_tf_generator)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(PCL REQUIRED)

include_directories(
  include
  SYSTEM
  ${PCL_INCLUDE_DIRS}
)

ament_auto_add_library(pcd_map_tf_generator_node SHARED
  src/pcd_map_tf_generator_node.cpp
)
target_link_libraries(pcd_map_tf_generator_node ${PCL_LIBRARIES})

rclcpp_components_register_node(pcd_map_tf_generator_node
  PLUGIN "autoware::map_tf_generator::PcdMapTFGeneratorNode"
  EXECUTABLE autoware_pcd_map_tf_generator
)

ament_auto_add_library(vector_map_tf_generator_node SHARED
  src/vector_map_tf_generator_node.cpp
)

autoware_agnocast_wrapper_register_node(vector_map_tf_generator_node
  PLUGIN "autoware::map_tf_generator::VectorMapTFGeneratorNode"
  EXECUTABLE autoware_vector_map_tf_generator
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

if(BUILD_TESTING)
  function(add_testcase filepath)
    get_filename_component(filename ${filepath} NAME)
    string(REGEX REPLACE ".cpp" "" test_name ${filename})

    ament_add_gmock(${test_name} ${filepath})
    target_include_directories(${test_name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
    ament_target_dependencies(${test_name} ${${PROJECT_NAME}_FOUND_BUILD_DEPENDS})
  endfunction()

  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_testcase(test/test_uniform_random.cpp)
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE
  config
  launch
)
