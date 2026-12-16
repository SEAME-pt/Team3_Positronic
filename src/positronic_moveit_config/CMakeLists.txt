# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

cmake_minimum_required(VERSION 3.8)
project(positronic_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/planning_scene.py scripts/go_to_point.py scripts/send_goals.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_pytest_test(test_planning_scene test/test_planning_scene.py TIMEOUT 60)
  ament_add_pytest_test(test_planning_scene_node test/test_planning_scene_node.py TIMEOUT 60)

  ament_add_pytest_test(test_srdf test/test_srdf.py TIMEOUT 60)

  # The mission node gets robot_description_planning from joint_limits.yaml (#214).
  ament_add_pytest_test(test_mission_launch test/test_mission_launch.py TIMEOUT 60)
  # The terminal client of the mission node, against a fake action server (#207).
  ament_add_pytest_test(test_go_to_point test/test_go_to_point.py TIMEOUT 120)
  # The Pilz PTP goal sender of #53, against a fake move_group.
  ament_add_pytest_test(test_send_goals test/test_send_goals.py TIMEOUT 120)

  # The mission chain on the fake arm: one goal OK, one stopped mid-motion, issue #104
  # Isolated: a ROS_DOMAIN_ID of its own, so it cannot reach the Jetson (#144).
  ament_add_ros_isolated_pytest_test(test_mission_chain test/test_mission_chain.py TIMEOUT 300)
  # laptop.launch.py (#304): what it starts and when it configures and activates mission_node.
  ament_add_pytest_test(test_laptop_launch test/test_laptop_launch.py TIMEOUT 60)
  # The run of #304 on the fake arm: supervised.launch.py and laptop.launch.py, then the
  # supervisor's activate, stop and activate again. Isolated like test_mission_chain.
  ament_add_ros_isolated_pytest_test(test_laptop_chain test/test_laptop_chain.py TIMEOUT 300)
endif()

ament_package()
