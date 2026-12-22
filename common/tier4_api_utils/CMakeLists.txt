cmake_minimum_required(VERSION 3.14)
project(tier4_api_utils)

find_package(autoware_cmake REQUIRED)
autoware_package()

if(BUILD_TESTING)
  include_directories(include)
  ament_add_ros_isolated_gtest(${PROJECT_NAME}_test test/test.cpp)
  target_link_libraries(${PROJECT_NAME}_test ${rclcpp_TARGETS} ${tier4_external_api_msgs_TARGETS})
endif()

ament_auto_package()
