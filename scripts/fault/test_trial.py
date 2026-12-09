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
#   Unit tests for scripts/fault/trial.py (#52), no ROS and no arm. For each function the
#   normal case, the failure path and the edges: /joint_states with the joints in another
#   order, with the gripper, with one missing or a short array; a URDF with the real limits of
#   J1 and J5, a <limit> without upper, a joint of ros2_control without <limit>, no XML; the
#   move exactly at the upper limit, just past it, from NaN; NaN in speeds and positions; at
#   rest exactly at 0.02 rad/s; three samples at rest after a broken run, before the fault and
#   at it; the silence exactly at 0.5 s; each ending of a run; the NaN case held at both edges,
#   on the trials of 3 Dec 2026; the pids from a fake /proc.
# Then, after the agents' review of 4 Dec 2026: the speed of the move as a number; JOINTS in the
#   order of forward_position_controller; a joint backwards past the threshold; the rest the run
#   ends in (a slow turn, J1 going back, then the stop); a start under the lower limit; J1 past
#   the command at the NaN; a URDF with a fixed joint first; arrays of different lengths;
#   /proc/self with a comm.
# Then, after the runs on the arm of 4 Dec 2026: the routes drop_link.py needs back after the
#   cut, on the table of the laptop of that day: the same table, none, the default route alone,
#   another subnet.
# Then, after the bot's review of 4 Dec 2026 evening: the driver's "Command refused" after the
#   fault, exactly at it, before it, another line, no line.
# Then, for #236: the halt each case expects, with the driver killed wanting no confirmation
#   from the hardware: the halt as expected, the wrong reason with and without the hardware, a
#   confirmation where none can come, none where one must, both wrong.

"""Unit tests of trial.py."""

import math
import pathlib
from xml.etree import ElementTree

import pytest
import trial
from trial import Sample
import yaml

J1, J5 = trial.JOINTS[0], trial.JOINTS[4]
# The repository: this file is in scripts/fault/.
ROOT = pathlib.Path(__file__).resolve().parents[2]
# As in the real URDF, a joint that is not of the arm comes first.
URDF = f"""<robot name="mycobot">
  <joint name="world_to_g_base" type="fixed"/>
  <joint name="{J1}" type="revolute"><limit lower="-2.9321" upper="2.9321"/></joint>
  <joint name="{J5}" type="revolute"><limit lower="-2.7052" upper="2.7925"/></joint>
  <joint name="gripper_controller" type="revolute"><limit lower="-0.7" upper="0.15"/></joint>
  <joint name="{trial.JOINTS[1]}" type="revolute"><limit lower="-2.4434"/></joint>
  <ros2_control name="arm"><joint name="{J1}"><command_interface name="position"/></joint>
  </ros2_control>
</robot>"""
MOVING = [0.1, 0, 0, 0, 0, 0]
BACK = [-0.1, 0, 0, 0, 0, 0]
STILL = [0.0] * 6


def sample(at, velocities, j1=0.0):
    """Return a sample at `at` with these velocities and J1 at `j1` rad."""
    return Sample(at, at, [j1, 0, 0, 0, 0, 0], list(velocities))


def test_arm_values_in_the_order_of_joints():
    """Check joints in another order, with the gripper: the six arm values, in order."""
    names = list(reversed(trial.JOINTS)) + ['gripper_controller']
    values = [6.0, 5.0, 4.0, 3.0, 2.0, 1.0, 9.0]
    assert trial.arm_values(names, values) == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_arm_values_none_when_one_is_missing():
    """Check a missing joint, an array shorter than the names, and nothing at all."""
    assert trial.arm_values(trial.JOINTS[:5], [0.0] * 5) is None
    assert trial.arm_values(trial.JOINTS, [0.0] * 5) is None
    assert trial.arm_values([], []) is None


def test_arm_values_none_when_the_arrays_differ():
    """Check values shorter than the names with every arm joint there, and longer."""
    assert trial.arm_values(list(trial.JOINTS) + ['gripper_controller'], [0.0] * 6) is None
    assert trial.arm_values(trial.JOINTS, [0.0] * 7) is None


def test_joints_in_the_order_of_forward_position_controller():
    """Check JOINTS against the order bad_data.py's Float64MultiArray is read in."""
    config = ROOT / 'src/positronic_bringup/config/jetson_controllers.yaml'
    joints = yaml.safe_load(config.read_text())['forward_position_controller'][
        'ros__parameters']['joints']
    assert list(trial.JOINTS) == joints


def test_limits_from_urdf():
    """Check J1 and J5 (not symmetric), after a fixed joint; the gripper, a half limit out."""
    limits = trial.limits_from_urdf(URDF)
    assert limits == {J1: (-2.9321, 2.9321), J5: (-2.7052, 2.7925)}
    assert trial.limits_from_urdf(f'<robot><joint name="{J1}"/></robot>') == {}


def test_limits_from_no_xml():
    """Check that text that is not XML is the parser's error, not an empty set of limits."""
    with pytest.raises(ElementTree.ParseError):
        trial.limits_from_urdf('')


def test_move_fits_up_to_the_limit():
    """Check the move ending exactly at the upper limit, just past it, and from NaN."""
    upper = 1.0
    start = upper - math.radians(trial.MOVE_DEG)
    assert trial.move_fits(start, -1.0, upper)
    assert not trial.move_fits(start + 1e-9, -1.0, upper)
    assert not trial.move_fits(math.nan, -1.0, upper)
    assert not trial.move_fits(-math.inf, -1.0, upper)


def test_move_fits_from_the_lower_limit():
    """Check a start exactly at the lower limit, and one under it that the move brings back."""
    assert trial.move_fits(-1.0, -1.0, 1.0)
    assert not trial.move_fits(-1.0 - math.radians(10), -1.0, 1.0)


def test_out_and_back():
    """Check the two points: J1 out MOVE_DEG at MOVE_S, back at twice that; the pose kept."""
    pose = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    (out, out_s), (back, back_s) = trial.out_and_back(pose)
    assert out == pytest.approx([0.1 + math.radians(trial.MOVE_DEG), 0.2, 0.3, 0.4, 0.5, 0.6])
    assert (out_s, back_s) == (trial.MOVE_S, 2 * trial.MOVE_S)
    assert back == pose
    assert pose == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]


def test_out_and_back_at_5_deg_s():
    """Check J1's speed out and back from the points themselves: 5 deg/s, the slow move."""
    (out, out_s), (back, back_s) = trial.out_and_back([0.0] * 6)
    assert math.degrees(out[0]) / out_s == pytest.approx(5.0)
    assert math.degrees(out[0] - back[0]) / (back_s - out_s) == pytest.approx(5.0)


def test_speed_and_travel():
    """Check the fastest joint, a negative move, no move, and a NaN wherever it is."""
    assert trial.fastest_deg_s([0.0, -math.radians(3), math.radians(2)]) == pytest.approx(3.0)
    assert trial.travel_deg([0.0, 0.0], [math.radians(1), -math.radians(2)]) == pytest.approx(2)
    assert trial.travel_deg([0.5], [0.5]) == 0.0
    assert math.isnan(trial.fastest_deg_s([math.nan, 1.0]))
    assert math.isnan(trial.fastest_deg_s([1.0, math.nan]))
    assert math.isnan(trial.travel_deg([0.0, 0.0], [1.0, math.nan]))


def test_at_rest_is_under_the_threshold():
    """Check just under 0.02 rad/s either way, exactly at it either way, past it, NaN, inf."""
    assert trial.at_rest([0.0199, -0.0199, 0, 0, 0, 0])
    assert not trial.at_rest([0.02, 0, 0, 0, 0, 0])
    assert not trial.at_rest([0, -0.02, 0, 0, 0, 0])
    assert not trial.at_rest([-math.radians(5), 0, 0, 0, 0, 0])
    assert not trial.at_rest([math.nan, 0, 0, 0, 0, 0])
    assert not trial.at_rest([0, 0, 0, 0, 0, -math.inf])


def test_silent_from_the_last_message_or_the_fault():
    """Check exactly SILENT_S, just under it, and that the fault starts the count at most."""
    assert trial.silent(1.0, 0.0, 1.0 + trial.SILENT_S)
    assert not trial.silent(1.0, 0.0, 1.49)
    assert not trial.silent(0.0, 2.0, 2.49)
    assert trial.silent(0.0, 2.0, 2.5)


def test_outcome_at_rest():
    """Check a stop: the time is read from the first sample of the rest."""
    samples = [sample(1.0, MOVING), sample(1.1, STILL), sample(1.2, STILL), sample(1.3, STILL)]
    assert trial.outcome(samples, 1.0, 1.35) == ('at rest', samples[1])


def test_outcome_a_slow_turn_is_no_stop():
    """Check three slow samples at the turn of the move, then moving again: still moving."""
    samples = [sample(1.1, STILL), sample(1.2, STILL), sample(1.3, STILL), sample(1.4, MOVING)]
    assert trial.outcome(samples, 1.0, 1.45) == ('still moving', samples[-1])


def test_outcome_a_slow_turn_then_the_stop():
    """Check three slow samples at the turn, J1 going back, then the stop: the stop is timed."""
    samples = ([sample(at, STILL) for at in (1.1, 1.2, 1.3)]
               + [sample(at, BACK) for at in (1.4, 1.5)]
               + [sample(at, STILL) for at in (1.6, 1.7, 1.8)])
    assert trial.outcome(samples, 1.0, 1.85) == ('at rest', samples[5])


def test_outcome_rest_needs_three_after_the_fault():
    """Check two at rest at the end, and a rest from before the fault: timed from the fault."""
    samples = [sample(1.0, MOVING), sample(1.1, STILL), sample(1.2, STILL)]
    assert trial.outcome(samples, 1.0, 1.25) == ('still moving', samples[-1])
    samples = [sample(at, STILL) for at in (0.8, 0.9, 1.0, 1.1, 1.2)]
    assert trial.outcome(samples, 0.95, 1.25) == ('at rest', samples[2])  # 1.0, the first after
    assert trial.outcome(samples, 1.0, 1.25) == ('at rest', samples[2])  # one at the fault counts
    assert trial.outcome(samples, 1.15, 1.25) == ('still moving', samples[-1])


def test_outcome_at_rest_before_silent():
    """Check a stop seen before /joint_states stopped: 'at rest', not 'driver silent'."""
    samples = [sample(1.0, MOVING), sample(1.1, STILL), sample(1.2, STILL), sample(1.3, STILL)]
    assert trial.outcome(samples, 1.0, 1.3 + trial.SILENT_S) == ('at rest', samples[1])


def test_outcome_driver_silent():
    """Check /joint_states stopped after the fault, and before it."""
    after = [sample(0.9, MOVING), sample(1.1, MOVING)]
    assert trial.outcome(after, 1.0, 1.1 + trial.SILENT_S) == ('driver silent', after[-1])
    before = [sample(0.9, MOVING)]
    assert trial.outcome(before, 1.0, 1.0 + trial.SILENT_S) == ('driver silent', None)
    at = [sample(1.0, MOVING)]  # exactly at the fault: it counts as after
    assert trial.outcome(at, 1.0, 1.0 + trial.SILENT_S) == ('driver silent', at[0])


@pytest.mark.parametrize('end, at_fault', [(-0.88, -1.31), (-0.88, -1.49), (-0.96, -1.75)])
def test_held_on_the_nan_trials_of_3_dec(end, at_fault):
    """Check the three NaN trials of 3 Dec (docs/03_verification/estop/data/2026-12-03_nan)."""
    assert trial.held(end, at_fault)


def test_held_at_its_edges():
    """Check HELD_DEG past either end, just over it, and NaN."""
    assert trial.held(-1.0 - trial.HELD_DEG, -1.0)
    assert not trial.held(-1.0 - trial.HELD_DEG - 0.01, -1.0)
    assert trial.held(trial.HELD_DEG, -1.0)
    assert not trial.held(trial.HELD_DEG + 0.01, -1.0)
    assert not trial.held(math.nan, -1.0)


def test_held_when_j1_was_past_the_command():
    """Check J1 past the last good command at the NaN, and the margin as a number, 0.18 deg."""
    assert trial.held(0.5, 1.0)
    assert trial.held(1.0 + trial.HELD_DEG, 1.0)
    assert not trial.held(1.0 + trial.HELD_DEG + 0.01, 1.0)
    assert not trial.held(-trial.HELD_DEG - 0.01, 1.0)
    assert trial.held(0.18, -1.0)
    assert not trial.held(0.2, -1.0)


# The refusal of the limit trials of 3 Dec 2026, as common.py keeps a /rosout line.
DRIVER = 'controller_manager.hardware_component.system.positronic_arm'
REFUSAL = ("Command refused, arm halted: joint 'joint2_to_joint1' = 3.0194 rad (173.00 deg), "
           'above upper limit')


@pytest.mark.parametrize('lines, expected', [
    ([(10.03, 40, DRIVER, REFUSAL)], True),
    ([(10.0, 40, DRIVER, REFUSAL)], True),
    ([(9.99, 40, DRIVER, REFUSAL)], False),
    ([(10.03, 30, 'controller_manager', 'Not acceptable command interfaces combination')], False),
    ([], False),
])
def test_refused(lines, expected):
    """Check the refusal after the fault, exactly at it, before it, another line and none."""
    assert trial.refused(lines, 10.0) is expected


def test_pids_named(tmp_path):
    """Check a match, the cut at 15 characters, two matches, self, longer and shorter names."""
    for entry, name in (('12', 'mission_node'), ('34', 'ros2_control_no'), ('56', 'mission_node'),
                        ('self', 'mission_node'), ('90', 'mission_node_2'), ('91', 'mission')):
        (tmp_path / entry).mkdir()
        (tmp_path / entry / 'comm').write_text(name + '\n')
    (tmp_path / '78').mkdir()  # a process that ended: no comm
    assert sorted(trial.pids_named('mission_node', str(tmp_path))) == [12, 56]
    assert trial.pids_named('ros2_control_node', str(tmp_path)) == [34]
    assert trial.pids_named('move_group', str(tmp_path)) == []


# `ip -4 route show dev wlp2s0` on the laptop of the runs, 4 Dec 2026.
ROUTES = ('default via 10.20.0.1 proto dhcp src 10.20.130.167 metric 600 \n'
          '10.20.0.0/16 proto kernel scope link src 10.20.130.167 metric 600\n')


@pytest.mark.parametrize('now, missing', [
    (ROUTES, []),
    ('', ['10.20.0.0/16', 'default']),
    ('default via 10.20.0.1 proto dhcp src 10.20.130.167 metric 600\n', ['10.20.0.0/16']),
    ('192.168.1.0/24 proto kernel scope link src 192.168.1.20\n', ['10.20.0.0/16', 'default']),
])
def test_missing_routes(now, missing):
    """Check the routes back, none, the default route alone and another subnet."""
    assert trial.missing_routes(ROUTES, now) == missing


def test_missing_routes_with_none_before():
    """Check that nothing is missing when there was nothing: drop_link.py refuses that before."""
    assert trial.missing_routes('', ROUTES) == []


# Reasons of SafetyStatus.msg, as numbers: trial.py has no ROS.
HEARTBEAT_LOST, FAULT_DATA_LOST = 2, 4


@pytest.mark.parametrize('reason, want, stopped, want_stopped, problems', [
    (HEARTBEAT_LOST, HEARTBEAT_LOST, True, True, []),
    (FAULT_DATA_LOST, FAULT_DATA_LOST, False, False, []),
    (FAULT_DATA_LOST, HEARTBEAT_LOST, True, True, ['reason']),
    (HEARTBEAT_LOST, FAULT_DATA_LOST, False, False, ['reason']),
    (FAULT_DATA_LOST, FAULT_DATA_LOST, True, False, ['hardware']),
    (HEARTBEAT_LOST, HEARTBEAT_LOST, False, True, ['hardware']),
    (HEARTBEAT_LOST, FAULT_DATA_LOST, True, False, ['reason', 'hardware']),
    (FAULT_DATA_LOST, HEARTBEAT_LOST, False, True, ['reason', 'hardware']),
])
def test_halt_problems(reason, want, stopped, want_stopped, problems):
    """Check the halt as expected, with and without the hardware, and each way it differs."""
    assert trial.halt_problems(reason, want, stopped, want_stopped) == problems
