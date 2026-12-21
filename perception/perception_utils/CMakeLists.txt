cmake_minimum_required(VERSION 3.14)
project(perception_utils)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/detection_class_remapper.cpp
  src/iou_bev_nms.cpp
  src/run_length_encoder.cpp
)

find_package(OpenCV REQUIRED)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBS}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  ament_auto_add_gtest(test_iou_bev_nms
    test/test_iou_bev_nms.cpp
  )
  ament_auto_add_gtest(test_detection_class_remapper
    test/test_detection_class_remapper.cpp
  )
  ament_auto_add_gtest(test_utils
    test/test_utils.cpp
  )
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS)
