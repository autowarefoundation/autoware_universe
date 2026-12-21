cmake_minimum_required(VERSION 3.17)
project(autoware_tensorrt_yolox)

find_package(autoware_tensorrt_common)
if(NOT ${autoware_tensorrt_common_FOUND})
  message(WARNING "The autoware_tensorrt_common package is not found. Please check its dependencies.")
  return()
endif()

find_package(autoware_cmake REQUIRED)
autoware_package()

# TODO(amadeuszsz): Remove -Wno-deprecated-declarations once removing implicit quantization
add_compile_options(-Wno-deprecated-declarations)

find_package(OpenCV REQUIRED)

option(CUDA_VERBOSE "Verbose output of CUDA modules" OFF)

# set flags for CUDA availability
option(CUDA_AVAIL "CUDA available" OFF)
find_package(CUDA)
if(CUDA_FOUND)
  find_library(CUBLAS_LIBRARIES cublas HINTS
    ${CUDA_TOOLKIT_ROOT_DIR}/lib64
    ${CUDA_TOOLKIT_ROOT_DIR}/lib
  )
  if(CUDA_VERBOSE)
    message("CUDA is available!")
    message("CUDA Libs: ${CUDA_LIBRARIES}")
    message("CUDA Headers: ${CUDA_INCLUDE_DIRS}")
  endif()
  # Note: cublas_device was depreciated in CUDA version 9.2
  #       https://forums.developer.nvidia.com/t/where-can-i-find-libcublas-device-so-or-libcublas-device-a/67251/4
  #       In LibTorch, CUDA_cublas_device_LIBRARY is used.
  unset(CUDA_cublas_device_LIBRARY CACHE)
  set(CUDA_AVAIL ON)
else()
  message("CUDA NOT FOUND")
  set(CUDA_AVAIL OFF)
endif()

# set flags for TensorRT availability
option(TRT_AVAIL "TensorRT available" OFF)
# try to find the tensorRT modules
find_library(NVINFER nvinfer)
find_library(NVONNXPARSER nvonnxparser)
if(NVINFER AND NVONNXPARSER)
  if(CUDA_VERBOSE)
    message("TensorRT is available!")
    message("NVINFER: ${NVINFER}")
    message("NVONNXPARSER: ${NVONNXPARSER}")
  endif()
  set(TRT_AVAIL ON)
else()
  message("TensorRT is NOT Available")
  set(TRT_AVAIL OFF)
endif()

find_package(OpenMP)
if(OpenMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

##########
# tensorrt_yolox
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/tensorrt_yolox.cpp
  src/label.cpp
  src/tensorrt_yolox_detector.cpp
)

target_link_libraries(${PROJECT_NAME} opencv_core opencv_imgproc opencv_imgcodecs opencv_dnn)

if(TRT_AVAIL AND CUDA_AVAIL)
  # Officially, add_library supports .cu file compilation.
  # However, as of cmake 3.22.1, it seems to fail compilation because compiler flags for
  # C++ are directly passed to nvcc (they are originally space separated
  # but nvcc assume comma separated as argument of `-Xcompiler` option).
  # That is why `cuda_add_library` is used here.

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

  target_include_directories(${PROJECT_NAME}_gpu_preprocess PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  target_link_libraries(${PROJECT_NAME}
    ${autoware_tensorrt_common_LIBRARIES}
    ${PROJECT_NAME}_gpu_preprocess
  )

  list(APPEND ${PROJECT_NAME}_TARGETS ${PROJECT_NAME}_gpu_preprocess)
else()
  target_link_libraries(${PROJECT_NAME}
    ${autoware_tensorrt_common_LIBRARIES}
  )
endif()

target_compile_definitions(${PROJECT_NAME} PRIVATE
  TENSORRT_VERSION_MAJOR=${TENSORRT_VERSION_MAJOR}
)

ament_auto_add_library(yolox_single_image_inference_node SHARED
  src/yolox_single_image_inference_node.cpp
)

target_link_libraries(yolox_single_image_inference_node
  opencv_core
  opencv_imgproc
  opencv_imgcodecs
  opencv_highgui
  ${PROJECT_NAME}
  stdc++fs
)

target_compile_definitions(yolox_single_image_inference_node PRIVATE
  TENSORRT_VERSION_MAJOR=${TENSORRT_VERSION_MAJOR}
)

rclcpp_components_register_node(yolox_single_image_inference_node
  PLUGIN "autoware::tensorrt_yolox::YoloXSingleImageInferenceNode"
  EXECUTABLE yolox_single_image_inference
)

ament_auto_add_library(${PROJECT_NAME}_node SHARED
  src/tensorrt_yolox_node.cpp
)

target_link_libraries(${PROJECT_NAME}_node opencv_core ${PROJECT_NAME})

target_compile_definitions(${PROJECT_NAME}_node PRIVATE
  TENSORRT_VERSION_MAJOR=${TENSORRT_VERSION_MAJOR}
)

rclcpp_components_register_node(${PROJECT_NAME}_node
  PLUGIN "autoware::tensorrt_yolox::TrtYoloXNode"
  EXECUTABLE ${PROJECT_NAME}_node_exe
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_auto_add_gtest(test_label
    test/test_label.cpp
  )

  # Test of the arithmetic of the image resizing on the CPU; it runs in a CI without a GPU.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bilinear
    test/test_bilinear.cpp
  )
  target_include_directories(test_bilinear PRIVATE src)

  # Characterization test that drives the node end-to-end through ROS topics. It needs an NVIDIA
  # GPU, TensorRT and the ONNX model, so it is gated here and additionally self-skips at runtime
  # (GTEST_SKIP) when the GPU or model is unavailable. The TIMEOUT covers the first-time TensorRT
  # engine build (a few minutes) on machines without a cached engine.
  if(TRT_AVAIL AND CUDA_AVAIL)
    # Test of the image resizing on the GPU, without a model; self-skips without a GPU.
    ament_auto_add_gtest(test_preprocess
      test/test_preprocess.cpp
    )
    target_include_directories(test_preprocess PRIVATE ${CUDA_INCLUDE_DIRS})
    target_link_libraries(test_preprocess
      ${PROJECT_NAME}_gpu_preprocess
      ${CUDA_LIBRARIES}
    )

    ament_auto_add_gtest(test_tensorrt_yolox_node
      test/test_tensorrt_yolox_node.cpp
      TIMEOUT 600
    )
    target_link_libraries(test_tensorrt_yolox_node
      ${PROJECT_NAME}
      ${PROJECT_NAME}_node
      ${OpenCV_LIBRARIES}
    )

    # Unit test that drives TrtYoloXDetector::detect() directly (no ROS topics). Same GPU / TensorRT
    # / ONNX model requirements as the node test, so it is gated here and self-skips at runtime.
    ament_auto_add_gtest(test_tensorrt_yolox_detector
      test/test_tensorrt_yolox_detector.cpp
      TIMEOUT 600
    )
    target_link_libraries(test_tensorrt_yolox_detector
      ${PROJECT_NAME}
      ${PROJECT_NAME}_node
      ${OpenCV_LIBRARIES}
    )
    install(FILES test/test_image.jpg DESTINATION share/${PROJECT_NAME}/test)
  endif()
endif()

autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS INSTALL_TO_SHARE
  launch
  config
)
