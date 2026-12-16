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

# AI-generated (Claude, Anthropic).
# Prompt:
#   #304: a launch test of the whole run on the fake arm: the Jetson's supervised.launch.py
#   (backend fake) and laptop.launch.py (no RViz). laptop.launch.py brings mission_node to active
#   by itself; the safety supervisor stays inactive until it is activated, as make activate does;
#   the supervisor's ~/stop (make stop) halts with the reason of the stop service and the
#   hardware confirming it, and the supervisor is inactive again; activating again resumes.

"""The run of #304 on the fake arm: laptop.launch.py, then activate, stop, activate."""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from positronic_interfaces.msg import Heartbeat, SafetyStatus
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

# move_group loads in about 5 s on a laptop (it printed its ready line after 4-6 s in the runs of
# #304), mission_node is active right after. 120 s: a loaded CI runner, with this test running
# next to the others of make test.
CHAIN_UP_S = 120.0
# A halt or a resume takes well under a second on the fake arm (#45's tests); 15 s of margin.
HALT_S = 15.0


class TestLaptopChain(unittest.TestCase):
    """One run, in order: the tests share the nodes, so each one starts where the last ended."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('laptop_chain_test')
        cls.status = None
        cls.heartbeats = 0
        cls.node.create_subscription(
            Heartbeat, '/mission/heartbeat', cls._on_heartbeat,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        cls.node.create_subscription(
            SafetyStatus, '/safety_supervisor/status', cls._on_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.mission_state = cls.node.create_client(GetState, '/mission_node/get_state')
        cls.supervisor_state = cls.node.create_client(GetState, '/safety_supervisor/get_state')
        cls.supervisor_change = cls.node.create_client(
            ChangeState, '/safety_supervisor/change_state')
        cls.stop = cls.node.create_client(Trigger, '/safety_supervisor/stop')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_status(cls, message):
        cls.status = message

    @classmethod
    def _on_heartbeat(cls, _message):
        cls.heartbeats += 1

    def _call(self, client, request, timeout=30.0):
        self.assertTrue(client.wait_for_service(timeout_sec=timeout), client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), f'no answer from {client.srv_name}')
        return future.result()

    def _state(self, client):
        return self._call(client, GetState.Request()).current_state.label

    def _wait_until(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.fail(f'{what} not within {timeout} s')

    def _activate_supervisor(self):
        """
        Activate the supervisor as make activate does; True once it accepts.

        Right after mission_node turns active the supervisor may not have its first heartbeat
        yet, and refuses ("No mission heartbeat"): a refusal changes nothing, so ask again, as a
        person would, for HALT_S at most.
        """
        self._wait_until(lambda: self.heartbeats > 0, HALT_S, 'a mission heartbeat')
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_ACTIVATE
        end = time.monotonic() + HALT_S
        while time.monotonic() < end:
            if self._call(self.supervisor_change, request).success:
                return True
            rclpy.spin_once(self.node, timeout_sec=0.5)
        return False

    def test_1_launch_activates_mission_node_and_not_the_supervisor(self):
        """laptop.launch.py brings mission_node to active; the supervisor stays inactive (#45)."""
        self.assertTrue(self.mission_state.wait_for_service(timeout_sec=CHAIN_UP_S))
        self._wait_until(lambda: self._state(self.mission_state) == 'active', CHAIN_UP_S,
                         'mission_node active')
        self.assertEqual(self._state(self.supervisor_state), 'inactive')
        self._wait_until(lambda: self.status is not None, HALT_S, 'a supervisor status')
        self.assertEqual(self.status.mode, SafetyStatus.MODE_STOPPED)

    def test_2_activate_lets_the_arm_move(self):
        """The supervisor's activate (make activate) succeeds: the mission heartbeat is there."""
        self.assertTrue(self._activate_supervisor())
        self._wait_until(lambda: self.status.mode == SafetyStatus.MODE_MONITORING, HALT_S,
                         'MODE_MONITORING')

    def test_3_stop_halts_with_its_reason(self):
        """~/stop (make stop) halts; the status (make status) says why and that it stopped."""
        response = self._call(self.stop, Trigger.Request())
        self.assertTrue(response.success)
        self._wait_until(lambda: self.status.mode == SafetyStatus.MODE_STOPPED, HALT_S,
                         'MODE_STOPPED')
        self.assertEqual(self.status.reason, SafetyStatus.REASON_STOP_SERVICE)
        self.assertTrue(self.status.hardware_stopped)
        self.assertEqual(self._state(self.supervisor_state), 'inactive')

    def test_4_activate_again_resumes(self):
        """After the halt the same activate resumes."""
        self.assertTrue(self._activate_supervisor())
        self._wait_until(lambda: self.status.mode == SafetyStatus.MODE_MONITORING, HALT_S,
                         'MODE_MONITORING after the halt')
        self.assertEqual(self.status.reason, SafetyStatus.REASON_NONE)


@pytest.mark.launch_test
def generate_test_description():
    """Return the Jetson's launch on the fake arm and the laptop launch without RViz."""
    jetson = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('positronic_bringup'), 'launch', 'supervised.launch.py')),
        launch_arguments={'backend': 'fake'}.items())
    laptop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('positronic_moveit_config'), 'launch',
            'laptop.launch.py')),
        launch_arguments={'rviz': 'false'}.items())
    return LaunchDescription([jetson, laptop, launch_testing.actions.ReadyToTest()])
