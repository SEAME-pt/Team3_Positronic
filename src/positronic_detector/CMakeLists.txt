cmake_minimum_required(VERSION 3.8)
project(positronic_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# With no build type the compiler does not optimise, and decode() and the check of the output
# take several times longer on each image.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(${PROJECT_NAME} SHARED
  src/decode.cpp
  src/detector_node.cpp
  src/fake_inference.cpp
  src/letterbox.cpp
  src/nms.cpp
  src/tensor_file.cpp
  src/to_msg.cpp
)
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

add_executable(detector_node src/main.cpp)
target_link_libraries(detector_node ${PROJECT_NAME})
install(TARGETS detector_node DESTINATION lib/${PROJECT_NAME})

# The TensorRT inference: only where the nvidia runtime mounts TensorRT and CUDA (the Jetson).
# Why: docs/03_verification/tensorrt_in_container.
find_path(TENSORRT_INCLUDE_DIR NvInfer.h)
find_library(NVINFER_LIBRARY nvinfer)
find_path(CUDA_INCLUDE_DIR cuda_runtime_api.h PATHS /usr/local/cuda-10.2/include)
find_library(CUDART_LIBRARY cudart PATHS /usr/local/cuda-10.2/lib64)
if(TENSORRT_INCLUDE_DIR AND NVINFER_LIBRARY AND CUDA_INCLUDE_DIR AND CUDART_LIBRARY)
  target_sources(${PROJECT_NAME} PRIVATE src/tensorrt_inference.cpp)
  target_include_directories(${PROJECT_NAME} PRIVATE ${TENSORRT_INCLUDE_DIR} ${CUDA_INCLUDE_DIR})
  target_link_libraries(${PROJECT_NAME} PRIVATE ${NVINFER_LIBRARY} ${CUDART_LIBRARY})
  # libnvinfer needs the driver libraries of the Jetson. PUBLIC: also to link a program with this
  # library.
  target_link_options(${PROJECT_NAME} PUBLIC -Wl,-rpath-link,/usr/lib/aarch64-linux-gnu/tegra)
  target_compile_definitions(detector_node PRIVATE POSITRONIC_HAS_TENSORRT)

  find_package(OpenCV REQUIRED COMPONENTS imgcodecs)
  add_executable(detect_image src/detect_image.cpp)
  target_link_libraries(detect_image ${PROJECT_NAME} opencv_imgcodecs)
  install(TARGETS detect_image DESTINATION lib/${PROJECT_NAME})
endif()

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # One test per part of the library, and one with an output recorded on the Jetson (test/data).
  # No ROS node and no GPU.
  foreach(part letterbox decode nms to_msg tensor_file fake_inference recorded_tensor)
    ament_add_gtest(test_${part} test/test_${part}.cpp)
    target_link_libraries(test_${part} ${PROJECT_NAME})
    target_compile_definitions(test_${part} PRIVATE
      TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  endforeach()

  # The node with the fake inference. It starts ROS, so it gets a ROS_DOMAIN_ID of its own: the
  # tests of other packages run at the same time.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_detector_node test/test_detector_node.cpp)
  target_link_libraries(test_detector_node ${PROJECT_NAME})
  target_compile_definitions(test_detector_node PRIVATE
    TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")

  # The installed executable and the launch file, with the fake inference.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_ros_isolated_pytest_test(test_detector_main test/test_detector_main.py TIMEOUT 300)

  # detect_image with a saved output in place of TensorRT: no GPU, and no change to the tool.
  find_package(OpenCV REQUIRED COMPONENTS imgcodecs)
  add_executable(detect_image_saved src/detect_image.cpp test/saved_engine.cpp)
  target_link_libraries(detect_image_saved ${PROJECT_NAME} opencv_imgcodecs)
  ament_add_pytest_test(test_detect_image test/test_detect_image.py
    ENV DETECT_IMAGE=$<TARGET_FILE:detect_image_saved>)
endif()

ament_package()
