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
#   Unit tests for scripts/touch_by_hand/teach_check.py (#285), no arm, no pymycobot, no ROS.
#   valid_angles(): the rest pose; exactly at each lower and upper limit and just past them;
#   NaN and +-inf; -1, None, an empty list, 5 and 7 values, a string, True; a tuple.
#   LIMITS_RAD match the <limit> of the six arm joints in the real URDF, and REST_DEG matches
#   REST_POSITIONS of thermal_park.py. drop_deg() and largest_jump_deg(): the normal case, signs,
#   no sample, lengths that differ. reply_rate(): good and failed replies, a run of 0 s.
#   go_no_go(): activate exactly at 1 deg, just above it, a NaN, a way missing. SPEED_SEND <= 30.
# Follow-up prompt (step 3, the supervisor's activate):
#   arm_degrees(): the joints in another order and the gripper, a joint missing, fewer
#   positions than names, NaN and inf, radians to degrees. ActivateWatch: before is the last
#   pose of STOPPED, not one of RESUMING; samples only within watch_s, exactly at it and just
#   after; done just after watch_s; already active at the start; no mode yet; no pose before;
#   a halt or a stop during the watch, and one after it; NaN in a pose. log_row(): the header
#   once, one row per try, the largest by absolute value; ARM_JOINTS match the URDF.
"""Tests of teach_check.py: the checks and the numbers of the release-and-lock spike (#285)."""

import ast
import math
import pathlib
from xml.etree import ElementTree

import pytest
import teach_check as tc

# The repository: this file is in scripts/touch_by_hand/.
ROOT = pathlib.Path(__file__).resolve().parents[2]
URDF = (ROOT / 'src' / 'positronic_description' / 'urdf' / 'mycobot_280_jn_sim'
        / 'mycobot_280_jn_gripper_camera.urdf')
THERMAL_PARK = ROOT / 'src' / 'positronic_bringup' / 'scripts' / 'thermal_park.py'
ARM_JOINTS = tc.ARM_JOINTS
# Past a limit by this much: far above float rounding, far under any real reading step.
PAST_DEG = 0.01


def with_joint(joint, value):
    """Return the rest pose with `joint` (0 to 5) set to `value`."""
    angles = list(tc.REST_DEG)
    angles[joint] = value
    return angles


def test_valid_angles_takes_the_rest_pose():
    """Check the rest pose comes back as the same six floats, from a list or a tuple."""
    assert tc.valid_angles(tc.REST_DEG) == tc.REST_DEG
    assert tc.valid_angles(tuple(tc.REST_DEG)) == tc.REST_DEG
    assert all(isinstance(a, float) for a in tc.valid_angles([0, 0, 0, 0, 0, 0]))


@pytest.mark.parametrize('joint', range(6))
def test_valid_angles_takes_each_limit_exactly(joint):
    """Check a joint exactly at its lower and at its upper limit is inside."""
    lower, upper = tc.LIMITS_DEG[joint]
    assert tc.valid_angles(with_joint(joint, lower)) is not None
    assert tc.valid_angles(with_joint(joint, upper)) is not None


@pytest.mark.parametrize('joint', range(6))
def test_valid_angles_refuses_just_past_each_limit(joint):
    """Check a joint PAST_DEG under its lower or over its upper limit is refused."""
    lower, upper = tc.LIMITS_DEG[joint]
    assert tc.valid_angles(with_joint(joint, lower - PAST_DEG)) is None
    assert tc.valid_angles(with_joint(joint, upper + PAST_DEG)) is None


def test_valid_angles_j5_limits_are_not_symmetric():
    """Check J5 takes +157 deg but refuses -157 deg: its URDF limits are -155 and +160."""
    assert tc.valid_angles(with_joint(4, 157.0)) is not None
    assert tc.valid_angles(with_joint(4, -157.0)) is None


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_valid_angles_refuses_a_value_that_is_not_finite(value):
    """Check NaN, +inf and -inf on any joint are refused."""
    for joint in range(6):
        assert tc.valid_angles(with_joint(joint, value)) is None


@pytest.mark.parametrize('reply', [-1, None, [], [0.0] * 5, [0.0] * 7, 'angles', 0.0])
def test_valid_angles_refuses_a_failed_or_wrong_sized_reply(reply):
    """Check pymycobot's failures (-1, None, []) and replies without exactly six values."""
    assert tc.valid_angles(reply) is None


@pytest.mark.parametrize('value', ['1.0', None, True, [1.0]])
def test_valid_angles_refuses_a_value_that_is_not_a_number(value):
    """Check a string, None, a bool and a list in place of an angle are refused."""
    assert tc.valid_angles(with_joint(2, value)) is None


def test_limits_match_the_urdf():
    """Check LIMITS_RAD are the <limit> of the six arm joints of the real URDF, in order."""
    if not URDF.exists():
        pytest.skip(f'{URDF} not found')
    joints = {joint.get('name'): joint.find('limit')
              for joint in ElementTree.parse(URDF).getroot().iter('joint')}
    urdf = [(float(joints[name].get('lower')), float(joints[name].get('upper')))
            for name in ARM_JOINTS]
    assert tc.LIMITS_RAD == urdf
    for (lower, upper), (lower_deg, upper_deg) in zip(tc.LIMITS_RAD, tc.LIMITS_DEG):
        assert lower_deg == pytest.approx(math.degrees(lower))
        assert upper_deg == pytest.approx(math.degrees(upper))


def test_rest_matches_thermal_park():
    """Check REST_DEG is REST_POSITIONS of thermal_park.py, within the 0.01 deg written."""
    if not THERMAL_PARK.exists():
        pytest.skip(f'{THERMAL_PARK} not found')
    # Read the constant from the source: importing the node needs rclpy.
    rest_rad = next(ast.literal_eval(node.value)
                    for node in ast.parse(THERMAL_PARK.read_text()).body
                    if isinstance(node, ast.Assign)
                    and getattr(node.targets[0], 'id', None) == 'REST_POSITIONS')
    assert tc.REST_DEG == pytest.approx([math.degrees(a) for a in rest_rad], abs=0.01)
    assert tc.valid_angles(tc.REST_DEG) is not None


def test_speed_send_is_at_the_cap_or_under():
    """Check SPEED_SEND stays at 30 or less (ADR 0008)."""
    assert 0 < tc.SPEED_SEND <= 30


def test_drop_deg_is_signed_per_joint():
    """Check the drop is after minus before, joint by joint, with its sign."""
    before = [0.0, 1.0, -126.0, 0.0, 0.0, 0.0]
    after = [0.0, -2.5, -120.0, 0.0, 0.0, 0.0]
    assert tc.drop_deg(before, after) == [0.0, -3.5, 6.0, 0.0, 0.0, 0.0]
    assert tc.drop_deg(before, before) == [0.0] * 6


def test_drop_deg_refuses_lengths_that_differ():
    """Check a before and an after of different lengths is an error, not a short list."""
    with pytest.raises(ValueError):
        tc.drop_deg([0.0] * 6, [0.0] * 5)


def test_largest_jump_deg_keeps_the_largest_either_way():
    """Check each joint's largest move away from before, up or down, over every sample."""
    before = [10.0] * 6
    samples = [[10.5, 9.0, 10.0, 10.0, 10.0, 10.0],
               [8.8, 10.2, 10.0, 10.0, 10.0, 10.3]]
    assert tc.largest_jump_deg(before, samples) == pytest.approx(
        [1.2, 1.0, 0.0, 0.0, 0.0, 0.3])


def test_largest_jump_deg_without_a_sample_is_none():
    """Check a try with no reading after the lock has no jump, not a jump of 0."""
    assert tc.largest_jump_deg([0.0] * 6, []) is None


def test_largest_jump_deg_refuses_a_short_sample():
    """Check a sample of another length than before is an error."""
    with pytest.raises(ValueError):
        tc.largest_jump_deg([0.0] * 6, [[0.0] * 6, [0.0] * 5])


def test_reply_rate_counts_good_and_failed_replies():
    """Check valid replies per second and the failures: -1, None, [], out of the limits."""
    replies = [tc.REST_DEG, -1, tc.REST_DEG, None, [], with_joint(0, 200.0)]
    assert tc.reply_rate(replies, 2.0) == (1.0, 4)
    assert tc.reply_rate([], 1.0) == (0.0, 0)


@pytest.mark.parametrize('duration_s', [0.0, -1.0, math.nan])
def test_reply_rate_refuses_a_run_without_length(duration_s):
    """Check a run of 0 s, a negative one and NaN are errors, not a division."""
    with pytest.raises(ValueError):
        tc.reply_rate([tc.REST_DEG], duration_s)


def test_go_when_activate_jumps_exactly_one_degree():
    """Check go at exactly MAX_JUMP_DEG, with the ways that stayed under it."""
    verdict, within = tc.go_no_go(
        {'activate': 1.0, 'focus_all_servos': 2.0, 'send_angles': 0.4})
    assert verdict == 'go'
    assert within == ['activate', 'send_angles']


def test_no_go_when_activate_jumps_just_over_one_degree():
    """Check no-go just over MAX_JUMP_DEG, naming the other ways that stayed under it."""
    verdict, within = tc.go_no_go(
        {'activate': 1.01, 'focus_all_servos': 0.5, 'send_angles': 1.0})
    assert verdict == 'no-go'
    assert within == ['focus_all_servos', 'send_angles']


def test_no_go_when_activate_is_nan():
    """Check a NaN jump never counts as under MAX_JUMP_DEG."""
    verdict, within = tc.go_no_go(
        {'activate': math.nan, 'focus_all_servos': math.nan, 'send_angles': 3.0})
    assert verdict == 'no-go'
    assert within == []


def test_go_no_go_refuses_a_missing_way():
    """Check every way of WAYS must have a number."""
    with pytest.raises(ValueError):
        tc.go_no_go({'activate': 0.2, 'focus_all_servos': 0.2})


def test_arm_joints_are_the_urdf_arm_joints_in_order():
    """Check ARM_JOINTS are the six revolute joints of the arm in the real URDF, J1 to J6."""
    if not URDF.exists():
        pytest.skip(f'{URDF} not found')
    names = [joint.get('name') for joint in ElementTree.parse(URDF).getroot().iter('joint')
             if joint.get('name', '').startswith('joint')]
    assert list(tc.ARM_JOINTS) == names[:6]


def test_arm_degrees_by_name_in_degrees():
    """Check the six joints are taken by name, in J1 to J6 order, the gripper left out."""
    names = list(reversed(tc.ARM_JOINTS)) + ['gripper_controller']
    positions = [6 * 0.1, 5 * 0.1, 4 * 0.1, 3 * 0.1, 2 * 0.1, 1 * 0.1, 9.0]
    assert tc.arm_degrees(names, positions) == pytest.approx(
        [math.degrees(0.1 * j) for j in range(1, 7)])
    assert tc.arm_degrees(tc.ARM_JOINTS, [math.pi] * 6) == pytest.approx([180.0] * 6)


def test_arm_degrees_none_without_six_good_positions():
    """Check a joint missing, fewer positions than names, NaN and inf: None."""
    assert tc.arm_degrees(tc.ARM_JOINTS[:5], [0.0] * 5) is None
    assert tc.arm_degrees(tc.ARM_JOINTS, [0.0] * 5) is None
    assert tc.arm_degrees([], []) is None
    for value in (math.nan, math.inf, -math.inf):
        assert tc.arm_degrees(tc.ARM_JOINTS, [0.0, 0.0, value, 0.0, 0.0, 0.0]) is None


def pose(j2):
    """Return a pose at 0 deg with J2 at `j2`."""
    return [0.0, j2, 0.0, 0.0, 0.0, 0.0]


def test_watch_before_is_the_last_stopped_pose_not_resuming():
    """Check the jump is from the last STOPPED pose, and a RESUMING pose counts as after."""
    watch = tc.ActivateWatch(watch_s=3.0)
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_pose(pose(0.5), 1.0)
    watch.on_pose(pose(0.0), 2.0)
    watch.on_mode(tc.MODE_RESUMING, 10.0)
    watch.on_pose(pose(0.8), 10.1)  # the servos power on in RESUMING
    watch.on_mode(tc.MODE_MONITORING, 10.5)
    watch.on_pose(pose(0.3), 11.0)
    assert watch.before == pose(0.0)
    assert watch.jump() == pytest.approx(pose(0.8))
    assert not watch.halted


def test_watch_samples_only_within_watch_s():
    """Check a pose exactly at watch_s is a sample and one just after is not."""
    watch = tc.ActivateWatch(watch_s=3.0)
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_pose(pose(0.0), 1.0)
    watch.on_mode(tc.MODE_RESUMING, 10.0)
    watch.on_pose(pose(0.4), 13.0)
    watch.on_pose(pose(5.0), 13.01)
    assert watch.samples == [pose(0.4)]
    assert watch.jump() == pytest.approx(pose(0.4))


def test_watch_done_just_after_watch_s():
    """Check not done before the activate nor exactly at watch_s, done just after it."""
    watch = tc.ActivateWatch(watch_s=3.0)
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    assert not watch.done(100.0)
    watch.on_mode(tc.MODE_RESUMING, 10.0)
    assert not watch.done(13.0)
    assert watch.done(13.01)


def test_watch_already_active_is_done_without_a_jump():
    """Check a supervisor already past STOPPED at the start: done at once, no before, no jump."""
    for mode in (tc.MODE_RESUMING, tc.MODE_MONITORING, tc.MODE_HALTING):
        watch = tc.ActivateWatch()
        watch.on_mode(mode, 0.0)
        watch.on_pose(pose(0.0), 0.1)
        watch.on_mode(tc.MODE_STOPPED, 1.0)
        watch.on_pose(pose(0.0), 1.1)
        watch.on_mode(tc.MODE_RESUMING, 2.0)
        assert watch.started_active
        assert watch.done(0.0)
        assert watch.before is None
        assert watch.jump() is None


def test_watch_ignores_poses_before_the_first_mode():
    """Check a pose before any status is not a before: the mode was not known yet."""
    watch = tc.ActivateWatch()
    watch.on_pose(pose(0.0), 0.0)
    assert watch.before is None
    assert not watch.done(100.0)


def test_watch_without_a_pose_before_has_no_jump():
    """Check an activate with poses only after it: no before, no jump."""
    watch = tc.ActivateWatch()
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_mode(tc.MODE_RESUMING, 1.0)
    watch.on_pose(pose(0.5), 1.5)
    assert watch.jump() is None


def test_watch_without_a_pose_after_is_an_empty_jump():
    """Check an activate with no pose after it: no samples, so no jump."""
    watch = tc.ActivateWatch()
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_pose(pose(0.0), 0.5)
    watch.on_mode(tc.MODE_RESUMING, 1.0)
    assert watch.samples == []
    assert watch.jump() is None


@pytest.mark.parametrize('mode', [tc.MODE_STOPPED, tc.MODE_HALTING])
def test_watch_halted_during_the_watch(mode):
    """Check a stop or a halt after the activate marks the try as halted."""
    watch = tc.ActivateWatch()
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_pose(pose(0.0), 0.5)
    watch.on_mode(tc.MODE_RESUMING, 1.0)
    watch.on_mode(tc.MODE_MONITORING, 1.2)
    watch.on_mode(mode, 2.0)
    assert watch.halted


def test_watch_stays_stopped_before_the_activate():
    """Check STOPPED repeated before the activate is not a halt and keeps taking poses."""
    watch = tc.ActivateWatch()
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_mode(tc.MODE_STOPPED, 1.0)
    watch.on_pose(pose(0.2), 1.5)
    assert not watch.halted
    assert watch.before == pose(0.2)


def test_log_row_writes_the_header_once(tmp_path):
    """Check the header once, one row per try, the largest by absolute value."""
    path = tmp_path / 'log' / 'teach_by_hand.csv'
    tc.log_row('drop', 'damped', 1, tc.REST_DEG, pose(-2.5), path=str(path))
    tc.log_row('lock', tc.ACTIVATE, 2, tc.REST_DEG, pose(0.4), path=str(path))
    lines = path.read_text().splitlines()
    assert len(lines) == 3
    assert lines[0].startswith('time,command,variant,try,before_j1')
    assert lines[1].split(',')[1:4] == ['drop', 'damped', '1']
    assert lines[1].split(',')[-1] == '2.50'
    assert lines[2].split(',')[1:4] == ['lock', 'activate', '2']
    assert lines[2].split(',')[-1] == '0.40'

def test_watch_halt_after_the_watch_does_not_count():
    """Check a halt just after watch_s does not mark the try as halted."""
    watch = tc.ActivateWatch(watch_s=3.0)
    watch.on_mode(tc.MODE_STOPPED, 0.0)
    watch.on_pose(pose(0.0), 0.5)
    watch.on_mode(tc.MODE_RESUMING, 1.0)
    watch.on_mode(tc.MODE_HALTING, 4.01)
    assert not watch.halted
