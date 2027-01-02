cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_velocity_blind_spot_module)

option(EXPORT_TEST_PLOT_FIGURE "Export plot figures in test" OFF)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/debug.cpp
  src/manager.cpp
  src/scene.cpp
  src/decisions.cpp
  src/util.cpp
  src/parameter.cpp
  src/time_to_collision.cpp
  src/experimental/manager.cpp
  src/experimental/scene.cpp
  src/experimental/decisions.cpp
  src/experimental/time_to_collision.cpp
  src/experimental/util.cpp
)
# GCC 15 reports a false -Wmaybe-uninitialized inside Boost.Geometry disjoint (linear_areal.hpp).
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 15)
  target_compile_options(${PROJECT_NAME} PRIVATE -Wno-error=maybe-uninitialized)
endif()

if(BUILD_TESTING)
  if(EXPORT_TEST_PLOT_FIGURE)
    add_definitions(-DEXPORT_TEST_PLOT_FIGURE "-Wno-attributes") # // cspell: ignore DEXPORT
  endif()
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  # NOTE(soblin): pybind11::scoped_interpreter needs to be initialized globally, not in the FixtureClass instantiated for each test suite
  # ament_add_gtest(test_${PROJECT_NAME}_util
  #   test/test_util.cpp
  # )
  #target_link_libraries(test_${PROJECT_NAME}_util ${PROJECT_NAME} ${autoware_utils_system_TARGETS})
endif()

ament_auto_package(INSTALL_TO_SHARE config test_data)
