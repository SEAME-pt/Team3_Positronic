cmake_minimum_required(VERSION 3.8)
project(positronic_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # -Werror=switch: a FaultCode without its line in describe_fault() does not compile (#121).
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=switch)
endif()

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  diagnostic_msgs
  diagnostic_updater
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  positronic_interfaces
  positronic_protocol
  realtime_tools
  urdf
  yaml-cpp
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

# The plugin: a shared library that pluginlib loads at runtime
add_library(${PROJECT_NAME} SHARED
  src/parameters.cpp
  src/positronic_hardware.cpp
  src/serial_arm.cpp
  src/servo_gains.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${diagnostic_msgs_TARGETS}
  diagnostic_updater::diagnostic_updater
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${positronic_interfaces_TARGETS}
  positronic_protocol::positronic_protocol
  realtime_tools::realtime_tools
  urdf::urdf
  yaml-cpp::yaml-cpp
)

# Registers positronic_hardware.xml with hardware_interface, so the
# ResourceManager can find RobotSystem by the name used in the URDF
pluginlib_export_plugin_description_file(hardware_interface positronic_hardware.xml)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(lifecycle_msgs REQUIRED)

  # M2: load RobotSystem through the ResourceManager, as the controller manager does.
  # It does not link the plugin: pluginlib must find it, so registration is tested too.
  # Isolated: it starts rclcpp, so it gets a ROS_DOMAIN_ID of its own when tests run in
  # parallel (make test unsets ROS_DOMAIN_ID for that, #144).
  # Two tests wait for the fixed 10 s temperature stale_timeout (#291): over the 60 s default.
  ament_add_ros_isolated_gtest(test_load_robot_system test/test_load_robot_system.cpp TIMEOUT 120)
  # Only the headers (FakeArm::START_POSE), not the plugin library itself.
  target_include_directories(test_load_robot_system PRIVATE include)
  target_link_libraries(test_load_robot_system
    ament_index_cpp::ament_index_cpp
    ${diagnostic_msgs_TARGETS}
    hardware_interface::hardware_interface
    ${lifecycle_msgs_TARGETS}
    ${positronic_interfaces_TARGETS}
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
  )

  # The table of the fault codes (#121): header-only, no ROS.
  ament_add_gtest(test_fault_code test/test_fault_code.cpp)
  target_include_directories(test_fault_code PRIVATE include)
  # Pure-logic unit test for the MEASURED mode of the fake arm (#122): no ROS, the test sets the
  # clock, header-only.
  ament_add_gtest(test_fake_arm test/test_fake_arm.cpp)
  target_include_directories(test_fake_arm PRIVATE include)
  # Pure-logic unit test for the velocity estimator: no ROS, no arm, header-only.
  ament_add_gtest(test_velocity_estimator test/test_velocity_estimator.cpp)
  target_include_directories(test_velocity_estimator PRIVATE include)

  # Pure-logic unit test for the joint limit check (#34): no ROS, no arm, header-only.
  ament_add_gtest(test_joint_limit_check test/test_joint_limit_check.cpp)
  target_include_directories(test_joint_limit_check PRIVATE include)

  # Links the library rather than compiling src/serial_arm.cpp a second time.
  ament_add_gtest(test_serial_arm test/test_serial_arm.cpp)
  target_link_libraries(test_serial_arm ${PROJECT_NAME})

  # Pure-logic unit test for the reply assembler: no port, no thread, header-only.
  ament_add_gtest(test_reply_assembler test/test_reply_assembler.cpp)
  target_include_directories(test_reply_assembler PRIVATE include)
  target_link_libraries(test_reply_assembler positronic_protocol::positronic_protocol)

  # Pure-logic unit test for who may publish the supervisor heartbeat (#209, ADR 0009).
  ament_add_gtest(test_heartbeat_senders test/test_heartbeat_senders.cpp)
  target_include_directories(test_heartbeat_senders PRIVATE include)
  # Pure-logic unit test for the link watchdog (#35): no port, no thread, header-only.
  ament_add_gtest(test_link_watchdog test/test_link_watchdog.cpp)
  target_include_directories(test_link_watchdog PRIVATE include)
  # Pure-logic unit test of when read() warns about sends without a sync-write (#150).
  ament_add_gtest(test_echo_timeout_report test/test_echo_timeout_report.cpp)
  target_include_directories(test_echo_timeout_report PRIVATE include)

  # Pure-logic unit test for the servo over-temperature cut: no port, no thread, header-only.
  ament_add_gtest(test_servo_temperature test/test_servo_temperature.cpp)
  target_include_directories(test_servo_temperature PRIVATE include)
  # Pure-logic unit test for the unfollowed-command check (#103): no port, no thread, header-only.
  ament_add_gtest(test_tracking_check test/test_tracking_check.cpp)
  target_include_directories(test_tracking_check PRIVATE include)
  # Pure-logic unit test for the load relief of a still joint pushing short of its target (#183).
  ament_add_gtest(test_load_relief test/test_load_relief.cpp)
  target_include_directories(test_load_relief PRIVATE include)
  target_link_libraries(test_load_relief positronic_protocol::positronic_protocol)
  # The request table (#149): the frame, the command and the wait of every request to the Atom.
  ament_add_gtest(test_requests test/test_requests.cpp)
  target_include_directories(test_requests PRIVATE include)
  target_link_libraries(test_requests positronic_protocol::positronic_protocol)
  # The hardware parameters (#163): names, ranges, defaults and messages, without a ResourceManager.
  ament_add_gtest(test_parameters test/test_parameters.cpp)
  target_link_libraries(test_parameters ${PROJECT_NAME})
  # The servo gains file (#160): every check of parse_servo_gains, and the shipped file itself.
  ament_add_gtest(test_servo_gains test/test_servo_gains.cpp)
  target_link_libraries(test_servo_gains ${PROJECT_NAME})
  target_compile_definitions(test_servo_gains PRIVATE
    SHIPPED_GAINS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../positronic_bringup/config/servo_gains.yaml")
  # #35 hardware check: built with the tests, run by hand on the Jetson, never by ctest. It
  # moves the real arm (see the header of the file).
  add_executable(hil_link_timeout test/hil_link_timeout.cpp)
  target_link_libraries(hil_link_timeout ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
