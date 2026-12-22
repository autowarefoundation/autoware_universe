cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_velocity_crosswalk_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY
  src
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_crosswalk.cpp
    test/test_node_interface.cpp
    test/test_planning_factor.cpp
  )
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME} ${autoware_utils_system_TARGETS})
endif()

install(DIRECTORY test/test_config DESTINATION share/${PROJECT_NAME})

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE config)

install(PROGRAMS
  scripts/time_to_collision_plotter.py
  DESTINATION lib/${PROJECT_NAME}
)
