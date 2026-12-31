cmake_minimum_required(VERSION 3.22)
project(autoware_planning_evaluator)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(pluginlib REQUIRED)

ament_auto_add_library(planning_evaluator_node SHARED
  DIRECTORY src
)

autoware_agnocast_wrapper_register_node(planning_evaluator_node
  PLUGIN "planning_diagnostics::PlanningEvaluatorNode"
  EXECUTABLE planning_evaluator
  AGNOCAST_EXECUTOR AgnocastOnlyCallbackIsolatedExecutor
  ROS2_EXECUTOR SingleThreadedExecutor
)

rclcpp_components_register_node(planning_evaluator_node
  PLUGIN "planning_diagnostics::MotionEvaluatorNode"
  EXECUTABLE motion_evaluator
)

if(BUILD_TESTING)
  if(NOT (DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1"))
    ament_add_ros_isolated_gtest(test_planning_evaluator
      test/test_planning_evaluator_node.cpp
      test/test_obstacle_metrics_calculator.cpp
      test/test_obstacle_braking.cpp
      test/test_obstacle_node.cpp
      test/test_obstacle_passage.cpp
    )
    target_link_libraries(test_planning_evaluator
      planning_evaluator_node
      ${autoware_utils_system_TARGETS}
    )
  endif()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
    launch
    config
)
