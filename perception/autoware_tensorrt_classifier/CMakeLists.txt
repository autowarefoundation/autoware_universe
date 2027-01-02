cmake_minimum_required(VERSION 3.5)
project(autoware_tensorrt_classifier)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -Wno-write-strings -fopenmp -Wall")

find_package(autoware_cmake REQUIRED)
autoware_package()

# TODO(amadeuszsz): Remove -Wno-deprecated-declarations once removing implicit quantization
add_compile_options(-Wno-deprecated-declarations)

find_package(CUDA)
find_package(TENSORRT)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# Before the return below, so that it also runs without CUDA
if(BUILD_TESTING)
  # Test of the arithmetic of the image resizing on the CPU; it runs in a CI without a GPU.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bilinear
    test/test_bilinear.cpp
  )
  target_include_directories(test_bilinear PRIVATE src)
endif()

if(NOT (${CUDA_FOUND} AND ${TENSORRT_FOUND}))
  message(WARNING "cuda, tensorrt libraries are not found")
  return()
endif()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/tensorrt_classifier.cpp
)

target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} opencv_core opencv_imgproc opencv_imgcodecs)

  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_75,code=sm_75")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_86,code=sm_86")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_87,code=sm_87")
  list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_89,code=sm_89")
  if(CUDA_VERSION VERSION_GREATER_EQUAL "12.8")
    if(CUDA_VERSION VERSION_LESS "13.0")
      list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_101,code=sm_101")
    else()  # CUDA 13.0 renamed SM101 to SM110
      list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_110,code=sm_110")
    endif()
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_120,code=sm_120")
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_120,code=compute_120")
  else()
    list(APPEND CUDA_NVCC_FLAGS "-gencode arch=compute_89,code=compute_89")
  endif()

cuda_add_library(${PROJECT_NAME}_gpu_preprocess
  SHARED
  src/preprocess.cu
)

target_include_directories(${PROJECT_NAME}_gpu_preprocess
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${TENSORRT_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  ${TENSORRT_LIBRARIES}
  ${PROJECT_NAME}_gpu_preprocess
  stdc++fs
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
  TENSORRT_VERSION_MAJOR=${TENSORRT_VERSION_MAJOR}
)

list(APPEND ${PROJECT_NAME}_LIBRARIES "${PROJECT_NAME}")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Test of the image resizing on the GPU, without a model; self-skips without a GPU.
  ament_auto_add_gtest(test_preprocess
    test/test_preprocess.cpp
  )
  target_include_directories(test_preprocess PRIVATE ${CUDA_INCLUDE_DIRS})
  target_link_libraries(test_preprocess
    ${PROJECT_NAME}_gpu_preprocess
    ${CUDA_LIBRARIES}
  )
endif()

ament_export_include_directories(include)
ament_export_dependencies(CUDA)
ament_export_dependencies(tensorrt_cmake_module)
ament_export_dependencies(TENSORRT)

list(APPEND ${PROJECT_NAME}_TARGETS ${PROJECT_NAME}_gpu_preprocess)
autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS)
