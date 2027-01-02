cmake_minimum_required(VERSION 3.14)
project(autoware_pose_estimator_arbiter)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(magic_enum CONFIG REQUIRED)

find_package(PCL REQUIRED COMPONENTS common kdtree)
include_directories(
  SYSTEM ${PCL_INCLUDE_DIRS}
  src
)

# ==============================
# pose estimator arbiter node
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/pose_estimator_arbiter_core.cpp
  src/switch_rule/enable_all_rule.cpp
  src/switch_rule/gnss_fallback_judge.cpp
  src/switch_rule/ndt_gnss_fallback_rule.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC src)
target_link_libraries(${PROJECT_NAME} magic_enum::magic_enum)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::pose_estimator_arbiter::PoseEstimatorArbiter"
  EXECUTABLE ${PROJECT_NAME}_node
  EXECUTOR MultiThreadedExecutor
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # define test definition macro
  function(add_testcase filepath)
    get_filename_component(filename ${filepath} NAME)
    string(REGEX REPLACE ".cpp" "" test_name ${filename})
    ament_add_gmock(${test_name} ${filepath})
    target_include_directories(${test_name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(${test_name}
      fmt
      ${autoware_adapi_v1_msgs_TARGETS}
      ${autoware_map_msgs_TARGETS}
      ${geometry_msgs_TARGETS}
      ${sensor_msgs_TARGETS}
    )
  endfunction()

  add_testcase(test/test_shared_data.cpp)
  add_testcase(test/test_gnss_fallback_judge.cpp)
  target_link_libraries(test_gnss_fallback_judge ${PROJECT_NAME})
  add_ros_test(
    test/test_pose_estimator_arbiter.py
    TIMEOUT "30"
  )
  add_ros_test(
    test/test_ndt_gnss_fallback_rule.py
    TIMEOUT "60"
  )
endif()

# ==============================
# In practice, the example rule is not used as autoware code.
# It exists only for user reference and is tested only.
add_subdirectory(example_rule)

# ==============================
ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
