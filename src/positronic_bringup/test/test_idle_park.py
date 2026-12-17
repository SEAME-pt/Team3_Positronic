# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #208: thermal_park.py parks the arm after idle_park_s without motion, through the same
#   park as the hot servo. Test IdleWatch and the real node's callbacks, nothing spun, the
#   node's clock replaced: the idle time starts, restarts on an arm_controller goal, on a
#   trajectory on its topic and on the mission in MOVING, does not run while the supervisor is
#   not monitoring, and is off with 0; a goal longer than idle_park_s is not interrupted; a
#   park without valid /joint_states logs once and is not tried again until the next motion;
#   a goal during the park does not end it; a negative, NaN or infinite idle_park_s is
#   refused, by IdleWatch and by the node.
# Follow-up prompt (#208, goals refused during the park):
#   /thermal_park/parking is latched, true from the park's send to its end (at the rest pose
#   or at the deadline), never raised by a park that could not go out.
# Follow-up prompt (#208 review):
#   A mission MOVING heartbeat older than HEARTBEAT_STALE_S no longer counts as motion, so a
#   mission that went away cannot block the idle park. A goal or a trajectory of someone else
#   during the park (not the park's own trajectory coming back) makes the deadline's error say
#   it replaced the park.
# Follow-up prompt (#261, stop at the end of the park):
#   The stop comes only once the trajectory's time is over (_end_s) and the arm is at the rest
#   pose: the tests that reach the rest pose run the check at _end_s, not one second after
#   the park went out.

"""Drive the idle park of the real ThermalPark node, without spinning it."""

import importlib.util
import math
import os
from types import SimpleNamespace

from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from positronic_interfaces.msg import Heartbeat, SafetyStatus
import pytest
import rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(PKG, 'scripts', 'thermal_park.py')
# No supervisor answers here: the stop is never found.
STOP_SERVICE = f'/idle_park_test_{os.getpid()}/stop'
IDLE_S = 60.0


def _load_script():
    spec = importlib.util.spec_from_file_location('idle_park_node_under_test', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MOD = _load_script()


class _Logger:

    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(('info', text))

    def warn(self, text):
        self.lines.append(('warn', text))

    def error(self, text):
        self.lines.append(('error', text))

    def errors(self):
        return [text for level, text in self.lines if level == 'error']


@pytest.fixture
def make_node():
    """Return a factory: ThermalPark with the given parameters and a clock set by the test."""
    nodes = []

    def make(**parameters):
        arguments = ['--ros-args', '-p', f'stop_service:={STOP_SERVICE}']
        for name, value in parameters.items():
            arguments += ['-p', f'{name}:={value}']
        rclpy.init(args=arguments)
        node = MOD.ThermalPark()
        nodes.append(node)
        node.sent = []
        node._publisher = SimpleNamespace(publish=node.sent.append)
        node.real_parking_publisher = node._parking_publisher
        node.parking = []
        node._parking_publisher = SimpleNamespace(
            publish=lambda message: node.parking.append(message.data))
        node.log = _Logger()
        node.get_logger = lambda: node.log
        node.clock_s = 0.0
        node._now_s = lambda: node.clock_s
        return node

    yield make
    for node in nodes:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _at(node, now_s):
    """Run the node's 0.2 s check at now_s."""
    node.clock_s = now_s
    node._check_arrival()


def _with_joints(node, positions=None):
    positions = [0.0] * 6 if positions is None else positions
    node._on_joint_states(JointState(name=list(MOD.ARM_JOINTS), position=positions))


def _goal(status):
    return GoalStatusArray(status_list=[GoalStatus(status=status)])


def _trajectory(length_s):
    point = JointTrajectoryPoint(positions=[0.0] * 6, time_from_start=Duration(sec=length_s))
    return JointTrajectory(joint_names=list(MOD.ARM_JOINTS), points=[point])


# IdleWatch alone.

def test_idle_time_starts_and_says_park_once():
    watch = MOD.IdleWatch(IDLE_S)
    assert watch.update(False, True, 0.0) is None
    assert watch.update(False, True, 59.9) is None
    assert watch.update(False, True, 60.0) == pytest.approx(60.0)
    # Once per idle spell.
    assert watch.update(False, True, 200.0) is None


def test_motion_restarts_the_idle_time_and_rearms_it():
    watch = MOD.IdleWatch(IDLE_S)
    watch.update(False, True, 0.0)
    watch.update(True, True, 50.0)
    assert watch.update(False, True, 51.0) is None
    assert watch.update(False, True, 110.0) is None
    assert watch.update(False, True, 111.0) is not None
    watch.update(True, True, 120.0)
    watch.update(False, True, 121.0)
    assert watch.update(False, True, 181.0) is not None


def test_idle_time_does_not_run_while_the_arm_cannot_move():
    watch = MOD.IdleWatch(IDLE_S)
    watch.update(False, True, 0.0)
    assert watch.update(False, False, 59.0) is None
    assert watch.update(False, False, 500.0) is None
    # Monitoring again: from 0.
    assert watch.update(False, True, 501.0) is None
    assert watch.update(False, True, 560.0) is None
    assert watch.update(False, True, 561.0) is not None


def test_zero_is_off():
    watch = MOD.IdleWatch(0)
    for now_s in (0.0, 1.0, 1e6):
        assert watch.update(False, True, now_s) is None


@pytest.mark.parametrize('bad', [-1.0, -1e-9, math.nan, math.inf, -math.inf])
def test_a_negative_or_non_finite_idle_time_is_refused(bad):
    with pytest.raises(ValueError):
        MOD.IdleWatch(bad)


def test_goals_active_counts_accepted_executing_canceling_only():
    for status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                   GoalStatus.STATUS_CANCELING):
        assert MOD.goals_active(_goal(status))
    for status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                   GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_UNKNOWN):
        assert not MOD.goals_active(_goal(status))
    assert not MOD.goals_active(GoalStatusArray())


def test_trajectory_length_is_the_last_point():
    assert MOD.trajectory_length_s(JointTrajectory()) == 0.0
    trajectory = _trajectory(3)
    trajectory.points[0].time_from_start.nanosec = 500_000_000
    assert MOD.trajectory_length_s(trajectory) == pytest.approx(3.5)


# The real node.

def test_the_node_parks_after_idle_park_s(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    _at(node, 59.8)
    assert node.sent == []
    _at(node, 60.0)
    assert len(node.sent) == 1
    assert list(node.sent[0].points[0].positions)[2] == pytest.approx(MOD.REST_POSITIONS[2])
    # At the rest pose: the stop, and the line the issue asks for.
    _with_joints(node, list(node._targets))
    _at(node, node._end_s)
    assert node._targets is None
    assert any('parked after 60 s without goals' in text for _, text in node.log.lines)
    # No second park without a motion.
    _at(node, 500.0)
    assert len(node.sent) == 1


def test_a_trajectory_on_the_topic_restarts_the_idle_time(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    node.clock_s = 50.0
    node._on_trajectory(_trajectory(5))
    _at(node, 50.2)
    _at(node, 55.0)
    # Idle from the end of the trajectory, the first check after 55 s.
    _at(node, 55.2)
    _at(node, 115.0)
    assert node.sent == []
    _at(node, 115.2)
    assert len(node.sent) == 1


def test_an_arm_controller_goal_longer_than_idle_park_s_is_not_interrupted(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    node._on_goal_status(_goal(GoalStatus.STATUS_EXECUTING))
    for now_s in (1.0, 60.0, 120.0, 300.0):
        _at(node, now_s)
    assert node.sent == []
    node._on_goal_status(_goal(GoalStatus.STATUS_SUCCEEDED))
    _at(node, 301.0)
    _at(node, 360.0)
    assert node.sent == []
    _at(node, 361.0)
    assert len(node.sent) == 1


def _heartbeats(node, state, start_s, end_s, period_s=0.2):
    """Heartbeats of `state` every period_s from start_s to end_s, the node checking each."""
    steps = int(round((end_s - start_s) / period_s))
    for step in range(steps + 1):
        node.clock_s = start_s + step * period_s
        node._on_heartbeat(Heartbeat(state=state))
        node._check_arrival()


def test_a_mission_goal_restarts_the_idle_time(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    # A mission goal of 100 s, heartbeats coming the whole time: no park.
    _heartbeats(node, Heartbeat.STATE_MOVING, 0.0, 100.0)
    assert node.sent == []
    node.clock_s = 100.2
    node._on_heartbeat(Heartbeat(state=Heartbeat.STATE_IDLE))
    _at(node, 100.2)
    _at(node, 160.0)
    assert node.sent == []
    _at(node, 161.0)
    assert len(node.sent) == 1


def test_a_mission_that_went_away_in_moving_does_not_block_the_park(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    # The last heartbeat says MOVING, then nothing (mission died or was cleaned up).
    node.clock_s = 0.0
    node._on_heartbeat(Heartbeat(state=Heartbeat.STATE_MOVING))
    _at(node, 0.0)
    _at(node, MOD.HEARTBEAT_STALE_S)
    # Stale from here on: the idle time starts at the next check.
    _at(node, MOD.HEARTBEAT_STALE_S + 0.2)
    _at(node, MOD.HEARTBEAT_STALE_S + 60.0)
    assert node.sent == []
    _at(node, MOD.HEARTBEAT_STALE_S + 61.0)
    assert len(node.sent) == 1


def test_no_idle_time_while_the_supervisor_is_stopped(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    node._on_status(SafetyStatus(mode=SafetyStatus.MODE_STOPPED))
    for now_s in (0.0, 60.0, 600.0):
        _at(node, now_s)
    assert node.sent == []
    node._on_status(SafetyStatus(mode=SafetyStatus.MODE_MONITORING))
    _at(node, 601.0)
    _at(node, 660.0)
    assert node.sent == []
    _at(node, 661.0)
    assert len(node.sent) == 1


def test_off_by_default(make_node):
    node = make_node()
    _with_joints(node)
    for now_s in (0.0, 60.0, 1e5):
        _at(node, now_s)
    assert node.sent == []


def test_a_park_that_cannot_be_sent_logs_once_and_waits_for_a_motion(make_node):
    node = make_node(idle_park_s=60)
    # No /joint_states yet.
    _at(node, 0.0)
    _at(node, 60.0)
    assert node.sent == []
    assert len(node.log.errors()) == 1
    # /joint_states arrive: still no park, no second error, until something moves the arm.
    _with_joints(node)
    for now_s in (61.0, 200.0, 1000.0):
        _at(node, now_s)
    assert node.sent == []
    assert len(node.log.errors()) == 1
    node._on_goal_status(_goal(GoalStatus.STATUS_EXECUTING))
    _at(node, 1001.0)
    node._on_goal_status(_goal(GoalStatus.STATUS_SUCCEEDED))
    _at(node, 1002.0)
    _at(node, 1062.0)
    assert len(node.sent) == 1


def test_a_goal_during_the_park_does_not_end_it(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    _at(node, 60.0)
    assert len(node.sent) == 1
    deadline_s = node._deadline_s
    # Someone sends a goal while the arm parks: the park keeps its deadline and stops anyway.
    node._on_goal_status(_goal(GoalStatus.STATUS_EXECUTING))
    node._on_trajectory(_trajectory(30))
    _at(node, 61.0)
    assert node._targets is not None
    assert node._deadline_s == deadline_s
    _at(node, deadline_s + 0.1)
    assert node._targets is None
    assert len(node.sent) == 1
    # The log says why the arm is not at rest (#208 review, Rui).
    assert any('replaced the park' in text for text in node.log.errors())


def _replaced_park(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    _at(node, 60.0)
    assert len(node.sent) == 1
    return node


def test_the_parks_own_trajectory_does_not_count_as_replacing_it(make_node):
    node = _replaced_park(make_node)
    # The park's trajectory comes back on the topic it was sent on.
    node._on_trajectory(node.sent[0])
    _at(node, node._deadline_s + 0.1)
    errors = node.log.errors()
    assert any('did not reach its rest pose in time' in text for text in errors)
    assert not any('replaced the park' in text for text in errors)


def test_a_trajectory_of_someone_else_replaces_the_park(make_node):
    node = _replaced_park(make_node)
    node._on_trajectory(_trajectory(5))
    _at(node, node._deadline_s + 0.1)
    assert any('replaced the park' in text for text in node.log.errors())


def test_an_arm_controller_goal_replaces_the_park(make_node):
    node = _replaced_park(make_node)
    node._on_goal_status(_goal(GoalStatus.STATUS_EXECUTING))
    _at(node, node._deadline_s + 0.1)
    assert any('replaced the park' in text for text in node.log.errors())


def test_the_next_park_starts_not_replaced(make_node):
    node = _replaced_park(make_node)
    node._on_trajectory(_trajectory(5))
    _at(node, node._deadline_s + 0.1)
    # A motion, then a new idle park: its own end says nothing about the old one.
    node._on_goal_status(_goal(GoalStatus.STATUS_SUCCEEDED))
    node._on_trajectory(_trajectory(1))
    start_s = node._deadline_s + 2.0
    _at(node, start_s)
    _at(node, start_s + 60.0)
    assert len(node.sent) == 2
    before = len(node.log.errors())
    _at(node, node._deadline_s + 0.1)
    assert not any('replaced the park' in text for text in node.log.errors()[before:])


def test_the_parking_flag_is_up_during_the_park_only(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    _at(node, 59.8)
    assert node.parking == []
    # The park goes out: the flag goes up, so the mission node refuses goals.
    _at(node, 60.0)
    assert node.parking == [True]
    _at(node, 61.0)
    assert node.parking == [True]
    # At the rest pose: the flag goes down with the stop.
    _with_joints(node, list(node._targets))
    _at(node, node._end_s)
    assert node.parking == [True, False]


def test_with_a_supervisor_the_flag_comes_down_after_the_halt(make_node):
    node = make_node(idle_park_s=60)
    done = []
    node._stop_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: SimpleNamespace(add_done_callback=done.append))
    _with_joints(node)
    _at(node, 0.0)
    _at(node, 60.0)
    _with_joints(node, list(node._targets))
    _at(node, node._end_s)
    # At the rest pose, the stop is on its way: still parking until the supervisor answers.
    assert node._targets is None
    assert node.parking == [True]
    done[0](SimpleNamespace(result=lambda: SimpleNamespace(message='Halt started.')))
    assert node.parking == [True, False]


def test_the_parking_flag_goes_down_at_the_deadline_too(make_node):
    node = make_node(idle_park_s=60)
    _with_joints(node)
    _at(node, 0.0)
    _at(node, 60.0)
    # The arm never gets there: the deadline ends the park, and the flag with it.
    _at(node, node._deadline_s + 0.1)
    assert node._targets is None
    assert node.parking == [True, False]


def test_no_parking_flag_when_the_park_cannot_go_out(make_node):
    node = make_node(idle_park_s=60)
    _at(node, 0.0)
    _at(node, 60.0)
    assert node.sent == []
    assert node.parking == []


def test_the_parking_flag_is_latched(make_node):
    # A mission node that starts during a park must learn it on subscribing.
    qos = make_node(idle_park_s=60).real_parking_publisher.qos_profile
    assert qos.durability == MOD.DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.reliability == MOD.ReliabilityPolicy.RELIABLE
    assert qos.depth == 1


@pytest.mark.parametrize('bad', ['-1.0', '.nan', '.inf'])
def test_the_node_refuses_a_negative_or_non_finite_idle_park_s(make_node, bad):
    with pytest.raises(ValueError):
        make_node(idle_park_s=bad)
