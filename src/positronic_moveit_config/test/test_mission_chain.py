#!/usr/bin/env python3

# Copyright 2026 Positronic
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from positronic_interfaces.action import GoToPose
from positronic_interfaces.srv import StateTrigger
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
import yaml

FRAME = 'g_base'
MOTION_THRESHOLD = 0.01  # rad: a joint moved this much, the arm is moving
STILL_TOLERANCE = 1e-3   # rad: below this over 1 s, the arm is still

# tcp targets: the flange poses run by hand on the fake backend, moved to tcp
NEAR_POSE = ((0.264, -0.022, 0.22), (0.0, 0.70711, 0.0, 0.70711))
FAR_POSE = ((0.2477, 0.0120, 0.3367), (-0.43534, 0.69380, -0.01436, 0.57352))


def make_goal(position, orientation):
    goal = GoToPose.Goal()
    goal.mode = GoToPose.Goal.MODE_POSE
    goal.target_pose.header.frame_id = FRAME
    p = goal.target_pose.pose.position
    p.x, p.y, p.z = position
    o = goal.target_pose.pose.orientation
    o.x, o.y, o.z, o.w = orientation
    return goal


def max_change(before, after):
    return max(abs(after[name] - before[name]) for name in before)


class TestMissionChain(unittest.TestCase):
    joints: dict[str, float] = {}

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('mission_test_client')
        cls.joints = {}
        cls.node.create_subscription(JointState, '/joint_states', cls._on_joints, 10)
        cls.go_to_pose = ActionClient(cls.node, GoToPose, '/mission/go_to_pose')
        cls.stop = cls.node.create_client(StateTrigger, '/mission/stop')
        cls.change_state = cls.node.create_client(ChangeState, '/mission_node/change_state')

        # The chain is up: MoveIt, the arm controller, the mission node
        move_group = ActionClient(cls.node, MoveGroup, '/move_action')
        assert move_group.wait_for_server(timeout_sec=60.0), 'move_group never came up'
        cls._wait_for_controller('arm_controller', timeout=30.0)
        # joint_state_broadcaster has its own spawner and can come up after arm_controller.
        # Without /joint_states, move_group plans from a default state and aborts the execution.
        cls._wait_for_joint_states(timeout=30.0)
        # The mission refuses goals until the loader has put the scene into move_group (#205)
        cls._wait_for_scene(timeout=30.0)
        assert cls.change_state.wait_for_service(timeout_sec=30.0), 'mission_node not up'

        cls._transition(Transition.TRANSITION_CONFIGURE)
        # The action server and /mission/stop only exist after on_configure
        assert cls.go_to_pose.wait_for_server(timeout_sec=10.0), 'no go_to_pose server'
        assert cls.stop.wait_for_service(timeout_sec=10.0), 'no /mission/stop'
        cls._transition(Transition.TRANSITION_ACTIVATE)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    # ---- helpers ----

    @classmethod
    def _on_joints(cls, msg):
        cls.joints = dict(zip(msg.name, msg.position))

    @classmethod
    def _spin_until_done(cls, future, timeout):
        rclpy.spin_until_future_complete(cls.node, future, timeout_sec=timeout)
        assert future.done(), f'no answer within {timeout} s'
        return future.result()

    @classmethod
    def _spin_for(cls, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.05)

    @classmethod
    def _transition(cls, transition_id):
        request = ChangeState.Request()
        request.transition.id = transition_id
        response = cls._spin_until_done(cls.change_state.call_async(request), 30.0)
        assert response.success, f'lifecycle transition {transition_id} failed'

    @classmethod
    def _wait_for_controller(cls, name, timeout):
        client = cls.node.create_client(ListControllers, '/controller_manager/list_controllers')
        assert client.wait_for_service(timeout_sec=timeout), 'no controller_manager'
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            response = cls._spin_until_done(client.call_async(ListControllers.Request()), 5.0)
            if any(c.name == name and c.state == 'active' for c in response.controller):
                return
            cls._spin_for(0.5)
        raise AssertionError(f'{name} not active after {timeout} s')

    @classmethod
    def _wait_for_joint_states(cls, timeout):
        end = time.monotonic() + timeout
        while not cls.joints:
            assert time.monotonic() < end, f'no /joint_states after {timeout} s'
            rclpy.spin_once(cls.node, timeout_sec=0.05)

    @classmethod
    def _wait_for_scene(cls, timeout):
        path = os.path.join(get_package_share_directory('positronic_moveit_config'),
                            'config', 'planning_scene.yaml')
        with open(path, encoding='utf-8') as file:
            required = {obj['id'] for obj in yaml.safe_load(file)['objects']}
        client = cls.node.create_client(GetPlanningScene, '/get_planning_scene')
        assert client.wait_for_service(timeout_sec=timeout), 'no /get_planning_scene'
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            response = cls._spin_until_done(client.call_async(request), 5.0)
            if required <= {o.id for o in response.scene.world.collision_objects}:
                return
            cls._spin_for(0.5)
        raise AssertionError(f'planning scene not loaded after {timeout} s')

    # ---- tests ----

    def test_1_reachable_goal_ok(self):
        feedback = []
        send = self.go_to_pose.send_goal_async(
            make_goal(*NEAR_POSE), feedback_callback=feedback.append)
        goal_handle = self._spin_until_done(send, 10.0)
        self.assertTrue(goal_handle.accepted, 'goal rejected')

        result = self._spin_until_done(goal_handle.get_result_async(), 60.0)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(result.result.code, GoToPose.Result.OK)
        self.assertTrue(result.result.success)
        self.assertGreater(len(feedback), 0, 'no feedback received')

    def test_2_stop_mid_motion(self):
        self._spin_for(0.5)
        self.assertTrue(self.joints, 'no /joint_states received')
        start = dict(self.joints)

        send = self.go_to_pose.send_goal_async(make_goal(*FAR_POSE))
        goal_handle = self._spin_until_done(send, 10.0)
        self.assertTrue(goal_handle.accepted, 'goal rejected')
        result_future = goal_handle.get_result_async()

        # Wait for real motion: the feedback is sent before planning, too early to stop on
        end = time.monotonic() + 30.0
        while max_change(start, self.joints) < MOTION_THRESHOLD:
            self.assertFalse(result_future.done(), 'goal ended before the arm moved')
            self.assertLess(time.monotonic(), end, 'arm never started moving')
            rclpy.spin_once(self.node, timeout_sec=0.05)

        stop = self._spin_until_done(self.stop.call_async(StateTrigger.Request()), 5.0)
        self.assertTrue(stop.accepted, stop.message)

        # The node aborts the goal with code STOPPED
        result = self._spin_until_done(result_future, 10.0)
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.result.code, GoToPose.Result.STOPPED)

        # The arm halts: no joint changes over 1 s
        self._spin_for(0.2)
        halted = dict(self.joints)
        self._spin_for(1.0)
        self.assertLess(max_change(halted, self.joints), STILL_TOLERANCE,
                        'arm still moving after stop')


@pytest.mark.launch_test
def generate_test_description():
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('positronic_bringup'), 'launch',
                         'driver.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'backend': 'fake'
        }.items(),
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('positronic_moveit_config'), 'launch',
                         'move_group.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'rviz': 'false',
        }.items(),
    )

    mission_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('positronic_bringup'), 'launch',
                         'mission.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
        }.items(),
    )
    return LaunchDescription(
        [
            driver,
            move_group,
            mission_node,
            launch_testing.actions.ReadyToTest()
        ]
    )
