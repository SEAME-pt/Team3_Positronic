# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   CI coverage of positronic_moveit_config fell under 80 %: the ThermalPark node itself was
#   never built, only its helpers. Build the real node in rclpy and drive its callbacks
#   directly, nothing spun: a hot servo with /joint_states known publishes one park trajectory
#   (the publisher replaced by a recorder); without /joint_states nothing is published; a
#   status from another hardware or a cool one parks nothing; at the rest pose the arrival
#   check stops, and without a supervisor stop service it only warns; stop_after_park off
#   calls no service. Every service name is unique to this process.
#
# Follow-up prompt (review of the PR):
#   The node refuses a speed_rad_s outside (0, 0.26] and a warn_c at or above the driver cut.
#
# Follow-up prompt (second review):
#   With stop_after_park off, check that no service call is made, not how long _stop() takes.
#
# Follow-up prompt (run on the arm, 30 Nov 2026):
#   The node refuses a park_warn_c at or above a lowered cut (cut_c, from servo_temp_limit_c),
#   takes one under it, and with a stopped supervisor on /safety_supervisor/status sends
#   nothing for a hot servo.
#
# Follow-up prompt (#243):
#   One false reading published in three messages must not park: three hot messages with
#   the same temperature_reading over 2 s park nothing, and the next new hot reading, past
#   hot_for_s, parks once.
#
# Follow-up prompt (#261, park at 65 degC):
#   The defaults are warn_c 65, rearm_below_c 60, the driver cut 70 and speed_rad_s 0.17:
#   check them on a node built without parameters. The hot servo is at 65, the default warn_c;
#   a warn_c of 70, at the default cut, is refused, 69 is taken. rearm_below_c may not be under
#   the cut minus 10 degC, where the driver allows activation: 59 is refused with the default
#   cut. The stop comes only after the trajectory's end: the arrival test sets _end_s to now.
#   The speed cap is the lowest per-joint limit, 0.26 rad/s, over 1.5 (a one-point trajectory
#   peaks at 1.5 times the average): 0.174 is refused; the speed test's name says the lowest
#   per-joint limit, not the controller's.
#
# Follow-up prompt (#261 review, round 2):
#   speed_rad_s exactly at MAX_SPEED_RAD_S is taken, NaN and +-inf refused. A NaN, infinite or
#   negative arrive_margin_s or arrived_tolerance_rad (0 too) is refused; the defaults are taken.

"""
Drive the real ThermalPark node's callbacks, without spinning it.

Each test starts rclpy with its own parameters, builds the node, and calls its callbacks with
messages built here. The trajectory publisher is replaced by a recorder, so nothing moves.
"""

import importlib.util
import os
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from positronic_interfaces.msg import SafetyStatus
import pytest
import rclpy
from sensor_msgs.msg import JointState

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(PKG, 'scripts', 'thermal_park.py')
# No supervisor answers here: the stop is never found.
STOP_SERVICE = f'/thermal_park_test_{os.getpid()}/stop'


def _load_script():
    spec = importlib.util.spec_from_file_location('thermal_park_node_under_test', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MOD = _load_script()


@pytest.fixture
def make_node():
    """Return a factory: ThermalPark with the given parameters, torn down after the test."""
    nodes = []

    def make(**parameters):
        arguments = ['--ros-args', '-p', f'stop_service:={STOP_SERVICE}']
        for name, value in parameters.items():
            arguments += ['-p', f'{name}:={value}']
        rclpy.init(args=arguments)
        node = MOD.ThermalPark()
        sent = []
        node._publisher = SimpleNamespace(publish=sent.append)
        node.sent = sent
        nodes.append(node)
        return node

    yield make
    for node in nodes:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _status(hardware_id, temperatures, reading=None):
    status = DiagnosticStatus(hardware_id=hardware_id)
    status.values = [KeyValue(key=f'temperature_c/{joint}', value=str(celsius))
                     for joint, celsius in temperatures.items()]
    if reading is not None:
        status.values.append(KeyValue(key='temperature_reading', value=str(reading)))
    return DiagnosticArray(status=[status])


def _joints(positions):
    return JointState(name=list(MOD.ARM_JOINTS), position=[float(p) for p in positions])


def _hot():
    return {joint: 65 if joint == 'joint5_to_joint4' else 40 for joint in MOD.ARM_JOINTS}


def test_a_hot_servo_publishes_one_park_trajectory(make_node):
    node = make_node(hot_for_s=0.0)
    node._on_joint_states(_joints([0.0] * 6))
    node._on_diagnostics(_status('positronic_arm', _hot()))
    assert len(node.sent) == 1
    trajectory = node.sent[0]
    assert list(trajectory.joint_names) == MOD.ARM_JOINTS
    assert node._targets is not None
    # One park per hot spell.
    node._on_diagnostics(_status('positronic_arm', _hot()))
    assert len(node.sent) == 1


def test_one_reading_in_three_messages_does_not_park_two_new_ones_do(make_node):
    node = make_node(hot_for_s=1.0)
    clock = [0.0]
    node._now_s = lambda: clock[0]
    node._on_joint_states(_joints([0.0] * 6))
    for now_s in (0.0, 1.0, 2.0):
        clock[0] = now_s
        node._on_diagnostics(_status('positronic_arm', _hot(), reading=7))
    assert node.sent == []
    for now_s, reading in ((3.0, 8), (4.0, 9)):
        clock[0] = now_s
        node._on_diagnostics(_status('positronic_arm', _hot(), reading=reading))
    assert len(node.sent) == 1


def test_without_joint_states_nothing_is_published(make_node):
    node = make_node(hot_for_s=0.0)
    node._on_diagnostics(_status('positronic_arm', _hot()))
    assert node.sent == []
    assert node._targets is None


def test_another_hardware_or_a_cool_arm_parks_nothing(make_node):
    node = make_node(hot_for_s=0.0)
    node._on_joint_states(_joints([0.0] * 6))
    node._on_diagnostics(_status('someone_else', _hot()))
    node._on_diagnostics(_status('positronic_arm', {j: 40 for j in MOD.ARM_JOINTS}))
    assert node.sent == []


def test_at_the_rest_pose_it_stops_and_warns_without_a_supervisor(make_node):
    node = make_node()
    targets = list(MOD.REST_POSITIONS)
    node._on_joint_states(_joints(targets))
    node._targets = targets
    node._end_s = node._now_s()
    node._deadline_s = node._now_s() + 10.0
    node._check_arrival()
    assert node._targets is None


def test_stop_after_park_off_calls_no_service(make_node):
    node = make_node(stop_after_park='false')
    calls = []
    node._stop_client = SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda request: calls.append(request))
    node._stop()
    assert calls == []


@pytest.mark.parametrize('speed', ['0.0', '-0.1', '0.5', '0.174', 'nan', 'inf', '-inf'])
def test_a_speed_outside_the_lowest_per_joint_limit_is_refused(make_node, speed):
    with pytest.raises(ValueError, match='speed_rad_s must be in'):
        make_node(speed_rad_s=speed)


def test_a_speed_exactly_at_the_cap_is_taken(make_node):
    node = make_node(speed_rad_s=repr(MOD.MAX_SPEED_RAD_S))
    assert node._speed_rad_s == MOD.MAX_SPEED_RAD_S


@pytest.mark.parametrize('tolerance', ['nan', 'inf', '-0.1', '0.0'])
def test_a_tolerance_not_finite_or_not_above_0_is_refused(make_node, tolerance):
    with pytest.raises(ValueError, match='arrived_tolerance_rad must be finite and above 0'):
        make_node(arrived_tolerance_rad=tolerance)


@pytest.mark.parametrize('margin', ['nan', 'inf', '-1.0'])
def test_a_margin_not_finite_or_negative_is_refused(make_node, margin):
    with pytest.raises(ValueError, match='arrive_margin_s must be finite and 0 or more'):
        make_node(arrive_margin_s=margin)


def test_the_defaults_park_at_65_rearm_under_60_and_the_cut_is_70(make_node):
    node = make_node()
    assert node._watch.warn_c == 65
    assert node._watch.rearm_below_c == 60
    assert node._cut_c == 70
    assert node._speed_rad_s == pytest.approx(0.17)
    assert node._tolerance_rad == pytest.approx(0.07)
    assert node._margin_s == pytest.approx(5.0)


def test_a_warning_just_under_the_default_cut_is_taken(make_node):
    node = make_node(warn_c=69)
    assert node._watch.warn_c == 69


def test_a_rearm_under_the_cut_minus_10_is_refused(make_node):
    with pytest.raises(ValueError, match=r'rearm_below_c \(59 degC\) must not be under the cut'):
        make_node(rearm_below_c=59)


def test_a_warning_at_the_driver_cut_is_refused(make_node):
    with pytest.raises(ValueError, match=r'warn_c \(70 degC\) must be under the driver cut'):
        make_node(warn_c=70, rearm_below_c=60)


def test_a_warning_at_or_above_a_lowered_cut_is_refused(make_node):
    with pytest.raises(ValueError, match=r'warn_c \(65 degC\) must be under the driver cut'):
        make_node(cut_c='55')


def test_a_warning_under_a_lowered_cut_is_taken(make_node):
    node = make_node(cut_c='55', warn_c=48, rearm_below_c=46)
    assert node._cut_c == 55


def test_a_stopped_supervisor_gets_no_park(make_node):
    node = make_node(hot_for_s=0.0)
    node._on_joint_states(_joints([0.0] * 6))
    node._on_status(SafetyStatus(mode=SafetyStatus.MODE_STOPPED))
    node._on_diagnostics(_status('positronic_arm', _hot()))
    assert node.sent == []
    node._on_status(SafetyStatus(mode=SafetyStatus.MODE_MONITORING))
    node._on_diagnostics(_status('positronic_arm', _hot()))
    assert len(node.sent) == 1
