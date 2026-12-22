cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_path_static_obstacle_avoidance_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_path_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/scene.cpp
  src/debug.cpp
  src/utils.cpp
  src/manager.cpp
  src/shift_line_generator.cpp
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gmock(test_${PROJECT_NAME}
    test/test_utils.cpp
    test/test_behavior_path_planner_node_interface.cpp
    test/test_planning_factor.cpp
  )

  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}
    ${autoware_utils_system_TARGETS}
  )

  target_include_directories(test_${PROJECT_NAME} PRIVATE src)
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE config test_data)
