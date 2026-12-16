# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Write pytest tests for thermal_park.py without spinning a node: temperatures_from() reads
#   the driver's "temperature_c/<joint>" keys of the positronic_arm status and ignores other
#   statuses, other keys and values that are not whole numbers; HotWatch parks once a servo
#   has stayed at warn_c for hot_for_s, not for one hot reading alone, not when the reading in
#   between is cool or missing, once per hot spell, and again only after every servo went
#   under rearm_below_c; park_targets() keeps J1 and J6 at their current values and refuses
#   without them; and REST_POSITIONS match the "rest" group_state of positronic.srdf.
#
# Follow-up prompt (park without MoveIt):
#   The park no longer goes through move_group: one trajectory straight to arm_controller.
#   park_targets() needs all six joints; park_duration_s() is
#   the furthest joint's travel at the given speed, never under MIN_PARK_S; build_trajectory()
#   is one point with the six arm joints in the controller's order, zero velocities, reached
#   after the given time; arrived() is True only with every joint within the tolerance.
#   Test _check_arrival() on a stand-in for the node: at the rest pose it stops, before the
#   deadline away from it it waits, after the deadline it stops anyway.
#
# Follow-up prompt (CI):
#   On the real messages the trajectory test failed: rclpy gives float64[] fields as
#   array.array('d'), which never equals a list. Compare them as lists.
#
# Follow-up prompt (node moved to positronic_bringup):
#   The node and its tests now live in positronic_bringup, started by driver.launch.py. The
#   SRDF stays in positronic_moveit_config: read it from the sibling package, and skip the
#   pose check where that package is not in the tree.
#
# Follow-up prompt (review of the PR):
#   park_targets() refuses a NaN or infinite position, on a moved joint and on a kept one;
#   _park(), on a stand-in for the node, sends nothing without /joint_states or with a NaN in
#   them, and otherwise one trajectory, with the deadline at now + move time + margin. The
#   stand-in client now answers service_is_ready(), as _stop() no longer waits.
#
# Follow-up prompt (second review):
#   A park that could not be sent (no /joint_states, or a NaN in them) must not stay latched:
#   HotWatch.cancel() undoes it, and a hot second later, with /joint_states there, the arm
#   parks.
#
# Follow-up prompt (run on the arm, 30 Nov 2026):
#   With the supervisor not monitoring, arm_controller drops the trajectory. _park() must send
#   nothing and not latch, warn once until the supervisor monitors again, and park on the next
#   hot second once it does. can_move() is True without a supervisor (no status yet) and in
#   MONITORING only. driver_cut_from() reads servo_temp_limit_c: empty is 65, else the number.
#
# Follow-up prompt (supervisor stop after the park):
#   Test _stop() on a stand-in for the node: it calls the supervisor's stop when the service
#   is there, only warns when it is not, and does nothing with stop_after_park off.
#
# Follow-up prompt (#243):
#   One false reading published in three messages parked the arm: the clock counted
#   messages. With the reading number of /diagnostics a repeat changes nothing, also between
#   two hot readings, two new hot readings hot_for apart park, and a restarted driver's low
#   number is a new reading.
#   reading_from() reads the number of the driver's status only, None when absent or bad.
#
# Follow-up prompt (#208, idle park):
#   _park() now sends through _send_park(), shared with the idle park: give the stand-ins
#   _send_park and _park_idle_s.
#
# Follow-up prompt (#208, goals refused during the park):
#   _send_park() raises /thermal_park/parking and the end of the park lowers it: give the
#   stand-ins a _parking_publisher and check what it sent.
#
# Follow-up prompt (#208 review):
#   The flag goes up before the trajectory. With a stop on its way it comes down only in
#   _on_stopped; at once when no stop is made (_stop() returns False); and on a halt seen on
#   the supervisor's status after the park, in case the stop's answer never comes.
#
# Follow-up prompt (#261, new rest pose):
#   The park moves all six joints to the new rest pose: park_targets() is REST_POSITIONS
#   whatever the current pose, J1 and J6 included, and refuses a NaN or infinite position.
#   REST_POSITIONS lie inside the joint limits of mycobot_280_jn_gripper_camera.urdf. The
#   driver's default cut is 70 degC: driver_cut_from('') is 70, and DRIVER_CUT_C and
#   ACTIVATE_COOLDOWN_C match servo_temperature.hpp of positronic_hardware (skipped where that
#   package is not in the tree).
#   The stop comes only after the trajectory's end (_end_s) with every joint within the
#   tolerance: the stand-in gets an _end_s, the arrival tests run at or past it, and a new test
#   checks that the arm within the tolerance before the end gets no stop until the end.
#
# Follow-up prompt (#261 review, round 2):
#   Past _end_s and before the deadline, an arm out of the tolerance gets no stop, then the
#   normal stop once within it; a replaced park past _end_s is handled as before. A servo at 64
#   never parks; LOWEST_JOINT_LIMIT_RAD_S is the lowest arm max_velocity of joint_limits.yaml.
#   A new activate (a mode other than MONITORING, or none, then MONITORING) forgets a latched
#   park, a repeated MONITORING does not.

import importlib.util
import os
import re
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(PKG, 'scripts', 'thermal_park.py')
# The rest pose is also a group_state of the MoveIt config, for RViz: a sibling package in the
# repository, not built on the Jetson.
SRDF = os.path.join(
    os.path.dirname(PKG), 'positronic_moveit_config', 'config', 'positronic.srdf')
# The joint limits of the arm, and the driver's temperature constants: sibling packages too.
JOINT_LIMITS = os.path.join(
    os.path.dirname(PKG), 'positronic_moveit_config', 'config', 'joint_limits.yaml')
URDF = os.path.join(
    os.path.dirname(PKG), 'positronic_description', 'urdf', 'mycobot_280_jn_sim',
    'mycobot_280_jn_gripper_camera.urdf')
SERVO_TEMPERATURE_HPP = os.path.join(
    os.path.dirname(PKG), 'positronic_hardware', 'include', 'positronic_hardware',
    'servo_temperature.hpp')


def _load_script():
    spec = importlib.util.spec_from_file_location('thermal_park', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MOD = _load_script()


def _array(hardware_id, pairs):
    status = DiagnosticStatus(hardware_id=hardware_id)
    status.values = [KeyValue(key=k, value=v) for k, v in pairs]
    return DiagnosticArray(status=[status])


def _all_at(celsius):
    return {joint: celsius for joint in MOD.ARM_JOINTS}


def test_temperatures_from_reads_the_driver_status_only():
    message = _array('positronic_arm', [
        ('temperature_c/joint5_to_joint4', '58'),
        ('temperature_c/joint2_to_joint1', 'hot'),
        ('other', '99'),
    ])
    message.status.append(DiagnosticStatus(
        hardware_id='someone_else', values=[KeyValue(key='temperature_c/x', value='90')]))
    assert MOD.temperatures_from(message, 'positronic_arm') == {'joint5_to_joint4': 58}
    assert MOD.temperatures_from(message, 'missing') is None


def test_reading_from_reads_the_driver_status_only():
    message = _array('positronic_arm', [('temperature_reading', '41'), ('other', '7')])
    message.status.append(DiagnosticStatus(
        hardware_id='someone_else', values=[KeyValue(key='temperature_reading', value='9')]))
    assert MOD.reading_from(message, 'positronic_arm') == 41
    assert MOD.reading_from(message, 'someone_else') == 9
    assert MOD.reading_from(message, 'missing') is None
    assert MOD.reading_from(_array('positronic_arm', [('other', '7')]), 'positronic_arm') is None
    bad = _array('positronic_arm', [('temperature_reading', 'x')])
    assert MOD.reading_from(bad, 'positronic_arm') is None


def test_one_hot_reading_repeated_in_three_messages_does_not_park():
    # The 3 Dec 2026 bag: J2 read 74 degC once, at 41, and /diagnostics published it 3 times.
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(41), 'joint3_to_joint2': 74}
    assert watch.update(hot, 0.0, reading=7) is None
    assert watch.update(hot, 1.0, reading=7) is None
    assert watch.update(hot, 2.0, reading=7) is None


def test_a_repeat_between_two_hot_readings_keeps_the_clock():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint4_to_joint3': 63}
    assert watch.update(hot, 0.0, reading=7) is None
    assert watch.update(hot, 0.5, reading=7) is None
    assert watch.update(hot, 1.0, reading=8) == ('joint4_to_joint3', 63)


def test_two_new_hot_readings_park_exactly_at_hot_for():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint4_to_joint3': 63}
    assert watch.update(hot, 0.0, reading=7) is None
    assert watch.update(hot, 0.999, reading=8) is None
    assert watch.update(hot, 1.0, reading=9) == ('joint4_to_joint3', 63)


def test_a_restarted_driver_counts_from_one_again():
    # Only the same number as the message before is a repeat: a lower one is a new reading.
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint4_to_joint3': 63}
    assert watch.update(hot, 0.0, reading=900) is None
    assert watch.update(hot, 1.0, reading=1) == ('joint4_to_joint3', 63)


def test_one_hot_reading_alone_does_not_park():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint2_to_joint1': 98}
    assert watch.update(hot, 0.0) is None
    assert watch.update(_all_at(40), 1.0) is None
    assert watch.update(hot, 2.0) is None


def test_a_servo_hot_for_one_second_parks_once():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint5_to_joint4': 63}
    assert watch.update(hot, 0.0) is None
    assert watch.update(hot, 1.0) == ('joint5_to_joint4', 63)
    assert watch.update({**hot, 'joint5_to_joint4': 64}, 2.0) is None
    assert watch.update(hot, 3.0) is None


def test_a_missing_reading_stops_the_clock():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint4_to_joint3': 63}
    assert watch.update(hot, 0.0) is None
    assert watch.update({}, 1.0) is None
    assert watch.update(hot, 1.5) is None
    assert watch.update(hot, 2.5) == ('joint4_to_joint3', 63)


def test_parks_again_only_after_every_servo_cooled_under_rearm():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint5_to_joint4': 63}
    watch.update(hot, 0.0)
    assert watch.update(hot, 1.0) is not None
    assert watch.update({**_all_at(40), 'joint5_to_joint4': 61}, 2.0) is None
    watch.update(hot, 3.0)
    assert watch.update(hot, 4.0) is None
    assert watch.update(_all_at(59), 5.0) is None
    watch.update(hot, 6.0)
    assert watch.update(hot, 7.0) == ('joint5_to_joint4', 63)


def test_a_servo_at_64_never_parks_with_the_default_warning():
    watch = MOD.HotWatch(65, 1.0, 60)
    warm = {**_all_at(40), 'joint5_to_joint4': 64}
    assert all(watch.update(warm, float(t)) is None for t in range(10))


def test_rearm_above_warn_is_refused():
    with pytest.raises(ValueError, match='rearm_below_c must not be above warn_c'):
        MOD.HotWatch(63, 1.0, 64)


def _current(**overrides):
    current = {joint: 0.0 for joint in MOD.ARM_JOINTS}
    current.update(overrides)
    return current


def test_park_targets_move_all_six_joints_to_the_rest_pose():
    current = _current(joint2_to_joint1=-0.5, joint6output_to_joint6=0.25, joint3_to_joint2=1.0)
    assert MOD.park_targets(current) == MOD.REST_POSITIONS


@pytest.mark.parametrize('joint', ['joint2_to_joint1', 'joint4_to_joint3'])
@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_park_targets_refuse_a_position_that_is_not_finite(joint, bad):
    assert MOD.park_targets(_current(**{joint: bad})) is None


def test_park_targets_need_every_joint():
    current = _current()
    del current['joint4_to_joint3']
    assert MOD.park_targets(current) is None


def test_park_duration_is_the_furthest_joint_at_the_speed():
    current = _current()
    targets = [0.0, 0.0, -2.0, -0.5, 0.0, 0.0]
    assert MOD.park_duration_s(current, targets, 0.1) == pytest.approx(20.0)
    assert MOD.park_duration_s(current, [0.0] * 6, 0.1) == pytest.approx(MOD.MIN_PARK_S)


def test_build_trajectory_is_one_point_with_the_six_joints():
    targets = [0.1, 0.0, -2.3, -0.2, -0.4, 1.9]
    trajectory = MOD.build_trajectory(targets, 12.5)
    assert trajectory.joint_names == MOD.ARM_JOINTS
    (point,) = trajectory.points
    # float64[] fields are array.array('d') in rclpy, not lists.
    assert list(point.positions) == pytest.approx(targets)
    assert list(point.velocities) == [0.0] * 6
    assert point.time_from_start.sec == 12
    assert point.time_from_start.nanosec == 500_000_000


def test_arrived_needs_every_joint_within_the_tolerance():
    targets = [0.0, 0.0, -2.0, 0.0, 0.0, 0.0]
    assert MOD.arrived(_current(joint4_to_joint3=-1.95), targets, 0.07)
    assert not MOD.arrived(_current(joint4_to_joint3=-1.9), targets, 0.07)
    current = _current(joint4_to_joint3=-2.0)
    del current['joint6_to_joint5']
    assert not MOD.arrived(current, targets, 0.07)


@pytest.mark.skipif(not os.path.exists(SRDF), reason='positronic_moveit_config not here')
def test_rest_positions_match_the_srdf_rest_state():
    root = ET.parse(SRDF).getroot()
    (rest,) = [s for s in root.findall('group_state') if s.get('name') == 'rest']
    values = {j.get('name'): float(j.get('value')) for j in rest.findall('joint')}
    assert list(values) == MOD.ARM_JOINTS
    assert [values[j] for j in MOD.ARM_JOINTS] == pytest.approx(MOD.REST_POSITIONS)


@pytest.mark.skipif(not os.path.exists(URDF), reason='positronic_description not here')
def test_rest_positions_are_inside_the_urdf_limits():
    root = ET.parse(URDF).getroot()
    limits = {}
    for joint in root.findall('joint'):
        limit = joint.find('limit')
        if joint.get('name') in MOD.ARM_JOINTS and limit is not None:
            limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    assert list(limits) == MOD.ARM_JOINTS
    for joint, rest in zip(MOD.ARM_JOINTS, MOD.REST_POSITIONS):
        lower, upper = limits[joint]
        assert lower < rest < upper, joint


@pytest.mark.skipif(not os.path.exists(JOINT_LIMITS), reason='positronic_moveit_config not here')
def test_the_lowest_joint_limit_is_the_lowest_arm_max_velocity():
    with open(JOINT_LIMITS) as limits_file:
        limits = yaml.safe_load(limits_file)['joint_limits']
    lowest = min(limits[joint]['max_velocity'] for joint in MOD.ARM_JOINTS)
    assert MOD.LOWEST_JOINT_LIMIT_RAD_S == lowest


@pytest.mark.skipif(
    not os.path.exists(SERVO_TEMPERATURE_HPP), reason='positronic_hardware not here')
def test_driver_constants_match_servo_temperature_hpp():
    with open(SERVO_TEMPERATURE_HPP) as header:
        text = header.read()

    def constant(name):
        values = re.findall(r'constexpr int ' + name + r'\{\s*(\d+)\s*\}', text)
        assert len(values) == 1, f'expected one "constexpr int {name}{{n}}", found {values}'
        return int(values[0])
    assert MOD.DRIVER_CUT_C == constant('SERVO_TEMP_LIMIT_C')
    assert MOD.ACTIVATE_COOLDOWN_C == constant('ACTIVATE_COOLDOWN_C')


class _Client:

    def __init__(self, available):
        self.available = available
        self.calls = 0

    def service_is_ready(self):
        return self.available

    def call_async(self, request):
        self.calls += 1
        return SimpleNamespace(add_done_callback=lambda callback: None)


class _Logger:

    def __init__(self):
        self.warnings = []

    def warn(self, text):
        self.warnings.append(text)

    def info(self, text):
        pass

    def error(self, text):
        self.warnings.append(text)


def _node(available, enabled=True):
    logger = _Logger()
    return SimpleNamespace(
        _stop_after_park=enabled, _stop_client=_Client(available), _on_stopped=None,
        get_logger=lambda: logger, logger=logger)


def test_stop_calls_the_supervisor_when_it_is_there():
    node = _node(available=True)
    assert MOD.ThermalPark._stop(node) is True
    assert node._stop_client.calls == 1
    assert node.logger.warnings == []


def test_stop_only_warns_without_a_supervisor_or_when_off():
    node = _node(available=False)
    assert MOD.ThermalPark._stop(node) is False
    assert node._stop_client.calls == 0
    assert len(node.logger.warnings) == 1
    off = _node(available=True, enabled=False)
    assert MOD.ThermalPark._stop(off) is False
    assert off._stop_client.calls == 0


def _parking(joints, now_s, deadline_s, stop_goes_out=False, end_s=5.0):
    logger = _Logger()
    node = SimpleNamespace(
        _joints=joints, _targets=[0.0, 0.0, -2.0, 0.0, 0.0, 0.0], _tolerance_rad=0.07,
        _end_s=end_s, _deadline_s=deadline_s, _now_s=lambda: now_s, get_logger=lambda: logger,
        stops=[], _park_idle_s=None, _parking_publisher=_Publisher(), _parking_up=True,
        _park_replaced=False)

    def stop():
        node.stops.append(True)
        return stop_goes_out
    node._stop = stop
    node._end_parking = lambda: MOD.ThermalPark._end_parking(node)
    return node


def _flags(node):
    return [message.data for message in node._parking_publisher.sent]


def test_check_arrival_stops_at_the_rest_pose():
    node = _parking(_current(joint4_to_joint3=-2.0), now_s=5.0, deadline_s=10.0)
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == [True]
    assert node._targets is None
    assert node._end_s is None
    # No stop is made (no supervisor): the park is over, the mission takes goals again (#208).
    assert _flags(node) == [False]
    assert node._parking_up is False


def test_the_flag_stays_up_until_the_supervisor_has_stopped():
    node = _parking(
        _current(joint4_to_joint3=-2.0), now_s=5.0, deadline_s=10.0, stop_goes_out=True)
    MOD.ThermalPark._check_arrival(node)
    # The stop is on its way: lowered now, a mission goal could slip in before the halt.
    assert _flags(node) == []
    MOD.ThermalPark._on_stopped(node, SimpleNamespace(result=lambda: SimpleNamespace(
        message='Halt started.')))
    assert _flags(node) == [False]


def test_a_halt_without_the_stop_answer_lowers_the_flag():
    node = _parking(_current(), now_s=1.0, deadline_s=10.0)
    node._targets = None
    node._blocked_logged = False
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=STOPPED))
    assert _flags(node) == [False]
    # Not up any more: a later halt sends nothing.
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=STOPPED))
    assert _flags(node) == [False]


def test_a_halt_during_the_park_keeps_the_flag_up():
    node = _parking(_current(), now_s=1.0, deadline_s=10.0)
    node._blocked_logged = False
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=STOPPED))
    # The park still runs (its deadline ends it): the flag stays.
    assert _flags(node) == []


def test_within_the_tolerance_before_the_end_it_waits_for_the_end():
    node = _parking(_current(joint4_to_joint3=-1.95), now_s=4.9, deadline_s=10.0)
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == []
    assert node._targets is not None
    node._now_s = lambda: 5.0
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == [True]
    assert node._targets is None


def test_past_the_end_it_waits_for_the_tolerance_then_stops_as_parked():
    node = _parking(_current(joint4_to_joint3=-1.9), now_s=6.0, deadline_s=10.0)
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == []
    assert node._targets is not None
    node._joints = _current(joint4_to_joint3=-1.95)
    node._now_s = lambda: 7.0
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == [True]
    assert node._targets is None
    # The normal stop, not the error of a late park.
    assert node.get_logger().warnings == []


def test_a_replaced_park_past_the_end_stops_at_the_deadline_with_the_error():
    node = _parking(_current(), now_s=6.0, deadline_s=10.0)
    node._park_replaced = True
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == []
    node._now_s = lambda: 11.0
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == [True]
    (error,) = node.get_logger().warnings
    assert 'replaced the park' in error


def test_check_arrival_waits_then_stops_anyway_after_the_deadline():
    node = _parking(_current(), now_s=1.0, deadline_s=10.0)
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == []
    node._now_s = lambda: 11.0
    MOD.ThermalPark._check_arrival(node)
    assert node.stops == [True]
    assert node._targets is None
    assert _flags(node) == [False]


class _Publisher:

    def __init__(self):
        self.sent = []

    def publish(self, message):
        self.sent.append(message)


def _parker(joints):
    logger = _Logger()
    node = SimpleNamespace(
        _joints=joints, _speed_rad_s=0.17, _margin_s=5.0, _targets=None, _deadline_s=None,
        _now_s=lambda: 100.0, _publisher=_Publisher(), get_logger=lambda: logger,
        _watch=MOD.HotWatch(63, 1.0, 60), _supervisor_mode=None, _blocked_logged=False,
        _park_idle_s=None, _parking_publisher=_Publisher(), _parking_up=False)
    node._send_park = lambda: MOD.ThermalPark._send_park(node)
    return node


def test_park_without_joint_states_sends_nothing():
    node = _parker({})
    MOD.ThermalPark._park(node, 'joint5_to_joint4', 63)
    assert node._publisher.sent == []
    assert node._targets is None
    # No park went out: the mission node keeps taking goals.
    assert node._parking_publisher.sent == []


def test_park_with_a_nan_position_sends_nothing():
    node = _parker(_current(joint4_to_joint3=float('nan')))
    MOD.ThermalPark._park(node, 'joint5_to_joint4', 63)
    assert node._publisher.sent == []
    assert node._targets is None


def test_park_sends_one_trajectory_and_sets_the_deadline():
    node = _parker(_current())
    MOD.ThermalPark._park(node, 'joint5_to_joint4', 63)
    assert len(node._publisher.sent) == 1
    duration_s = MOD.park_duration_s(_current(), node._targets, 0.17)
    assert node._end_s == pytest.approx(100.0 + duration_s)
    assert node._deadline_s == pytest.approx(100.0 + duration_s + 5.0)
    # The hot park raises the parking flag too: the mission node refuses goals (#208).
    assert [message.data for message in node._parking_publisher.sent] == [True]


def test_the_flag_goes_up_before_the_trajectory():
    node = _parker(_current())
    order = []
    node._publisher = SimpleNamespace(publish=lambda message: order.append('trajectory'))
    node._parking_publisher = SimpleNamespace(publish=lambda message: order.append('flag'))
    MOD.ThermalPark._park(node, 'joint5_to_joint4', 63)
    # Flag first: no instant with the park out and the mission still taking goals.
    assert order == ['flag', 'trajectory']


def test_cancel_lets_the_next_hot_second_park_again():
    watch = MOD.HotWatch(63, 1.0, 60)
    hot = {**_all_at(40), 'joint5_to_joint4': 63}
    watch.update(hot, 0.0)
    assert watch.update(hot, 1.0) is not None
    watch.cancel()
    assert watch.update(hot, 2.0) is None
    assert watch.update(hot, 3.0) == ('joint5_to_joint4', 63)


def test_a_park_that_could_not_be_sent_is_tried_again():
    node = _parker({})
    hot = {**_all_at(40), 'joint5_to_joint4': 63}
    node._watch.update(hot, 0.0)
    joint, celsius = node._watch.update(hot, 1.0)
    MOD.ThermalPark._park(node, joint, celsius)
    assert node._publisher.sent == []
    # /joint_states arrive; the servo is still hot.
    node._joints = _current()
    assert node._watch.update(hot, 2.0) is None
    joint, celsius = node._watch.update(hot, 3.0)
    MOD.ThermalPark._park(node, joint, celsius)
    assert len(node._publisher.sent) == 1


STOPPED = 0
MONITORING = 2


def test_driver_cut_from_the_launch_argument():
    assert MOD.driver_cut_from('') == 70
    assert MOD.driver_cut_from('  ') == 70
    assert MOD.driver_cut_from('55') == 55
    assert MOD.driver_cut_from(55) == 55


def test_can_move_without_a_supervisor_or_while_it_monitors_only():
    assert MOD.can_move(None)
    assert MOD.can_move(MONITORING)
    for mode in (0, 1, 3):
        assert not MOD.can_move(mode)


def test_no_park_while_the_supervisor_is_not_monitoring():
    node = _parker(_current())
    node._supervisor_mode = STOPPED
    hot = {**_all_at(40), 'joint5_to_joint4': 63}
    node._watch.update(hot, 0.0)
    joint, celsius = node._watch.update(hot, 1.0)
    MOD.ThermalPark._park(node, joint, celsius)
    assert node._publisher.sent == []
    assert node._targets is None
    assert len(node.get_logger().warnings) == 1
    # Still stopped a hot second later: still nothing, and no second warning.
    node._watch.update(hot, 2.0)
    joint, celsius = node._watch.update(hot, 3.0)
    MOD.ThermalPark._park(node, joint, celsius)
    assert node._publisher.sent == []
    assert len(node.get_logger().warnings) == 1


def test_the_park_goes_out_once_the_supervisor_monitors():
    node = _parker(_current())
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=STOPPED))
    node._blocked_logged = True
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=MONITORING))
    assert node._blocked_logged is False
    hot = {**_all_at(40), 'joint5_to_joint4': 63}
    node._watch.update(hot, 0.0)
    joint, celsius = node._watch.update(hot, 1.0)
    MOD.ThermalPark._park(node, joint, celsius)
    assert len(node._publisher.sent) == 1


def _latched(node):
    hot = {**_all_at(40), 'joint5_to_joint4': 65}
    node._watch.update(hot, 0.0)
    assert node._watch.update(hot, 1.0) is not None
    return hot


def test_a_new_activate_forgets_a_latched_park():
    node = _parker(_current())
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=STOPPED))
    hot = _latched(node)
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=MONITORING))
    node._watch.update(hot, 2.0)
    assert node._watch.update(hot, 3.0) == ('joint5_to_joint4', 65)


def test_a_repeated_monitoring_keeps_the_latch():
    node = _parker(_current())
    node._supervisor_mode = MONITORING
    hot = _latched(node)
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=MONITORING))
    node._watch.update(hot, 2.0)
    assert node._watch.update(hot, 3.0) is None


def test_the_first_status_monitoring_forgets_a_latched_park():
    node = _parker(_current())
    hot = _latched(node)
    MOD.ThermalPark._on_status(node, SimpleNamespace(mode=MONITORING))
    node._watch.update(hot, 2.0)
    assert node._watch.update(hot, 3.0) == ('joint5_to_joint4', 65)
