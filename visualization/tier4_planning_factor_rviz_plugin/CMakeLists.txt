cmake_minimum_required(VERSION 3.14)
project(tier4_planning_factor_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

# rviz_common 15.1.8 changed the time arguments of update() from float to std::chrono::nanoseconds.
if(rviz_common_VERSION VERSION_GREATER_EQUAL 15.1.8)
  add_compile_definitions(RVIZ_COMMON_CHRONO_UPDATE)
endif()

# Use the Qt version of rviz_common. RViz cannot load a plugin built with another Qt version.
if(Qt6_FOUND)
  set(QT_VERSION_MAJOR 6)
else()
  set(QT_VERSION_MAJOR 5)
endif()
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Widgets)
set(QT_LIBRARIES Qt${QT_VERSION_MAJOR}::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

ament_auto_add_library(tier4_planning_factor_rviz_plugin SHARED
  src/planning_factor_rviz_plugin.cpp
)

target_link_libraries(tier4_planning_factor_rviz_plugin
  ${QT_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)

ament_auto_package(
  INSTALL_TO_SHARE
  icons
)
