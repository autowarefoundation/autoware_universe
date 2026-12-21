cmake_minimum_required(VERSION 3.14)
project(autoware_minimum_rule_based_planner)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(OpenCV REQUIRED)
find_package(magic_enum CONFIG REQUIRED)

generate_parameter_library(minimum_rule_based_planner_parameters
  param/minimum_rule_based_planner_parameters.yaml
)

ament_auto_add_library(${PROJECT_NAME}_lib SHARED
  src/minimum_rule_based_planner.cpp
  src/path_planner.cpp
  src/velocity_smoother.cpp
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/plugins>
)

target_include_directories(${PROJECT_NAME}_lib SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME}_lib
  ${OpenCV_LIBRARIES}
  minimum_rule_based_planner_parameters
)

# Keep warnings from the deprecated Lanelet2 API local to the library.
target_compile_options(${PROJECT_NAME}_lib PRIVATE -Wno-deprecated-declarations)

# Older generate_parameter_library versions expose a deprecated constant in parameter_traits.
if(TARGET parameter_traits::parameter_traits)
  target_include_directories(${PROJECT_NAME}_lib SYSTEM PUBLIC
    $<TARGET_PROPERTY:parameter_traits::parameter_traits,INTERFACE_INCLUDE_DIRECTORIES>
  )
endif()

autoware_agnocast_wrapper_register_node(${PROJECT_NAME}_lib
  PLUGIN "autoware::minimum_rule_based_planner::MinimumRuleBasedPlannerNode"
  EXECUTABLE ${PROJECT_NAME}_node
  ROS2_EXECUTOR SingleThreadedExecutor
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
)

pluginlib_export_plugin_description_file(${PROJECT_NAME} plugins.xml)

ament_auto_add_library(${PROJECT_NAME}_plugins SHARED
  plugins/obstacle_stop.cpp
  plugins/surround_obstacle_stop.cpp
)

target_include_directories(${PROJECT_NAME}_plugins PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/plugins
)

autoware_agnocast_wrapper_setup(${PROJECT_NAME}_plugins)

target_link_libraries(${PROJECT_NAME}_plugins
  ${PROJECT_NAME}_lib
)

if(BUILD_TESTING)
  file(GLOB_RECURSE TEST_SOURCES test/*.cpp)
  ament_add_ros_isolated_gmock(test_${PROJECT_NAME} ${TEST_SOURCES})

  target_include_directories(test_${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )

  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}_lib
  )
endif()

ament_auto_package(
  INSTALL_TO_SHARE
    config
    launch
)
