cmake_minimum_required(VERSION 3.8)
project(positronic_detector)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)

# While the package is being written (#271), a part is built once its source file is there, so
# the package builds and its tests run at every step. With every part in, this is a plain list.
set(include_dir "${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}")
set(parts)
foreach(part letterbox decode nms to_msg tensor_file fake_inference detector_node)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/${part}.cpp" AND EXISTS "${include_dir}/types.hpp")
    list(APPEND parts ${part})
  endif()
endforeach()
if(NOT EXISTS "${include_dir}/inference.hpp")
  list(REMOVE_ITEM parts fake_inference)
endif()

# The library has no TensorRT and no CUDA: CI builds and tests all of it.
if(parts)
  set(sources)
  foreach(part ${parts})
    list(APPEND sources src/${part}.cpp)
  endforeach()
  add_library(${PROJECT_NAME} SHARED ${sources})
  target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
  target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(${PROJECT_NAME} PUBLIC
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${vision_msgs_TARGETS}
    ${OpenCV_LIBS}
  )
  install(
    TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
endif()

if(TARGET ${PROJECT_NAME} AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp")
  add_executable(detector_node src/main.cpp)
  target_link_libraries(detector_node ${PROJECT_NAME})
  install(TARGETS detector_node DESTINATION lib/${PROJECT_NAME})
endif()

# The TensorRT backend: built only where the nvidia runtime mounts TensorRT and CUDA (the
# Jetson), as trt_check in positronic_hil. Why: docs/03_verification/tensorrt_in_container.
find_path(TENSORRT_INCLUDE_DIR NvInfer.h)
find_library(NVINFER_LIBRARY nvinfer)
find_path(CUDA_INCLUDE_DIR cuda_runtime_api.h PATHS /usr/local/cuda-10.2/include)
find_library(CUDART_LIBRARY cudart PATHS /usr/local/cuda-10.2/lib64)
if(TENSORRT_INCLUDE_DIR AND NVINFER_LIBRARY AND CUDA_INCLUDE_DIR AND CUDART_LIBRARY)
  if(TARGET detector_node AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/tensorrt_inference.cpp")
    add_library(${PROJECT_NAME}_tensorrt SHARED src/tensorrt_inference.cpp)
    target_include_directories(${PROJECT_NAME}_tensorrt PRIVATE
      ${TENSORRT_INCLUDE_DIR} ${CUDA_INCLUDE_DIR})
    target_link_libraries(${PROJECT_NAME}_tensorrt
      PUBLIC ${PROJECT_NAME}
      PRIVATE ${NVINFER_LIBRARY} ${CUDART_LIBRARY})
    # libnvinfer needs the Jetson's driver libraries, which the nvidia runtime mounts here.
    target_link_options(${PROJECT_NAME}_tensorrt PUBLIC
      -Wl,-rpath-link,/usr/lib/aarch64-linux-gnu/tegra)
    target_link_libraries(detector_node ${PROJECT_NAME}_tensorrt)
    target_compile_definitions(detector_node PRIVATE POSITRONIC_HAS_TENSORRT)
    # Records the output of the network for a saved image (test/data).
    add_executable(detect_image src/detect_image.cpp)
    target_link_libraries(detect_image ${PROJECT_NAME}_tensorrt)
    install(
      TARGETS ${PROJECT_NAME}_tensorrt
      ARCHIVE DESTINATION lib
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION bin
    )
    install(TARGETS detect_image DESTINATION lib/${PROJECT_NAME})
  endif()
else()
  message(STATUS "TensorRT or CUDA not found: the TensorRT backend is not built")
endif()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)

  # One test per part of the library, no ROS node and no GPU.
  foreach(part letterbox decode nms to_msg tensor_file fake_inference)
    if(part IN_LIST parts)
      ament_add_gtest(test_${part} test/test_${part}.cpp)
      target_link_libraries(test_${part} ${PROJECT_NAME})
    endif()
  endforeach()

  # An output tensor recorded on the Jetson (test/data), through the fake inference, the decode
  # and the NMS: the boxes of the Jetson within 1 px.
  if(TARGET test_letterbox AND TARGET test_decode AND TARGET test_nms
      AND TARGET test_tensor_file AND TARGET test_fake_inference
      AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_recorded_tensor.cpp")
    ament_add_gtest(test_recorded_tensor test/test_recorded_tensor.cpp)
    target_link_libraries(test_recorded_tensor ${PROJECT_NAME})
    target_compile_definitions(test_recorded_tensor PRIVATE
      TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  endif()

  # The node with the fake inference: the detections carry the header of the image. It starts
  # ROS, so it is isolated: a ROS_DOMAIN_ID of its own when tests run in parallel (#144).
  if(detector_node IN_LIST parts AND TARGET test_recorded_tensor)
    ament_add_ros_isolated_gtest(test_detector_node test/test_detector_node.cpp TIMEOUT 60)
    target_link_libraries(test_detector_node ${PROJECT_NAME})
    target_compile_definitions(test_detector_node PRIVATE
      TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  endif()
endif()

ament_package()
