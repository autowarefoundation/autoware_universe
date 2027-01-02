cmake_minimum_required(VERSION 3.14)
project(autoware_mission_planner_universe)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME}_goal_pose_visualizer_component SHARED
  src/goal_pose_visualizer/goal_pose_visualizer.cpp
)

autoware_agnocast_wrapper_register_node(${PROJECT_NAME}_goal_pose_visualizer_component
  PLUGIN "autoware::mission_planner_universe::GoalPoseVisualizer"
  EXECUTABLE goal_pose_visualizer
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

ament_auto_add_library(${PROJECT_NAME}_lanelet2_plugins SHARED
  src/lanelet2_plugins/default_planner.cpp
  src/lanelet2_plugins/utility_functions.cpp
)

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/mission_planner/arrival_checker.cpp
  src/mission_planner/service_utils.cpp
  src/mission_planner/mission_planner.cpp
  src/mission_planner/route_selector.cpp
)
target_link_libraries(${PROJECT_NAME}_component ${PROJECT_NAME}_lanelet2_plugins)

autoware_agnocast_wrapper_register_node(${PROJECT_NAME}_component
  PLUGIN "autoware::mission_planner_universe::MissionPlanner"
  EXECUTABLE mission_planner
  ROS2_EXECUTOR MultiThreadedExecutor
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
)

autoware_agnocast_wrapper_register_node(${PROJECT_NAME}_component
  PLUGIN "autoware::mission_planner_universe::RouteSelector"
  EXECUTABLE route_selector
  ROS2_EXECUTOR MultiThreadedExecutor
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
  test/test_lanelet2_plugins_default_planner.cpp
  test/test_utility_functions.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}_lanelet2_plugins
    ${autoware_test_utils_TARGETS}
  )

  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}_arrival_checker
    test/test_arrival_checker.cpp
    src/mission_planner/arrival_checker.cpp
  )
  ament_libraries_deduplicate(utils_libraries ${autoware_utils_LIBRARIES})
  target_include_directories(test_${PROJECT_NAME}_arrival_checker PUBLIC
    ${autoware_utils_INCLUDE_DIRS}
  )
  target_link_libraries(test_${PROJECT_NAME}_arrival_checker
    ${autoware_planning_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${rclcpp_TARGETS}
    ${tf2_TARGETS}
    ${tf2_geometry_msgs_TARGETS}
    ${utils_libraries}
  )
endif()

autoware_ament_auto_package(
  EXPORT_LIBRARY_TARGETS
  INSTALL_TO_SHARE
  config
  launch
)
