cmake_minimum_required(VERSION 3.14)
project(tier4_dummy_object_rviz_plugin)

find_package(autoware_cmake REQUIRED)
autoware_package()

# Use the Qt version of rviz_common. RViz cannot load a plugin built with another Qt version.
if(Qt6_FOUND)
  set(QT_VERSION_MAJOR 6)
else()
  set(QT_VERSION_MAJOR 5)
endif()
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Widgets)
find_package(magic_enum CONFIG REQUIRED)
set(QT_LIBRARIES Qt${QT_VERSION_MAJOR}::Widgets)

set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

## Declare a C++ library
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/tools/util.cpp
  src/tools/interactive_object.cpp
  src/tools/pedestrian_pose.cpp
  src/tools/car_pose.cpp
  src/tools/unknown_pose.cpp
  src/tools/static_pose.cpp
  src/tools/delete_all_objects.cpp
)

target_link_libraries(${PROJECT_NAME}
  magic_enum::magic_enum
  ${QT_LIBRARIES})

# Export the plugin to be imported by rviz2
pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

ament_auto_package(
  INSTALL_TO_SHARE
  icons
  plugins
)
