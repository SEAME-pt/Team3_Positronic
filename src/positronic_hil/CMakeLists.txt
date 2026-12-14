# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

cmake_minimum_required(VERSION 3.8)
project(positronic_hil)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# trt_check: runs a TensorRT engine once on the Jetson's GPU (#270). TensorRT and CUDA are not
# in the image: the nvidia runtime mounts them from the Jetson (NANO_RUN in the Makefile). Where
# they are missing (CI, laptops) the target is left out and the rest of the package builds.
find_path(TENSORRT_INCLUDE_DIR NvInfer.h)
find_library(NVINFER_LIBRARY nvinfer)
find_path(CUDA_INCLUDE_DIR cuda_runtime_api.h PATHS /usr/local/cuda-10.2/include)
find_library(CUDART_LIBRARY cudart PATHS /usr/local/cuda-10.2/lib64)
if(TENSORRT_INCLUDE_DIR AND NVINFER_LIBRARY AND CUDA_INCLUDE_DIR AND CUDART_LIBRARY)
  find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
  add_executable(trt_check src/trt_check.cpp)
  target_include_directories(trt_check PRIVATE ${TENSORRT_INCLUDE_DIR} ${CUDA_INCLUDE_DIR})
  target_link_libraries(trt_check ${NVINFER_LIBRARY} ${CUDART_LIBRARY} ${OpenCV_LIBS})
  # libnvinfer needs the Jetson's driver libraries, which the nvidia runtime mounts here.
  target_link_options(trt_check PRIVATE -Wl,-rpath-link,/usr/lib/aarch64-linux-gnu/tegra)
  install(TARGETS trt_check DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "TensorRT or CUDA not found: trt_check is not built")
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_hil test/test_hil.py TIMEOUT 300)
  ament_add_pytest_test(test_hil_trajectory test/test_hil_trajectory.py TIMEOUT 300)
endif()

ament_package()
