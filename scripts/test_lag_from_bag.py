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
#   #261: unit tests for scripts/lag_from_bag.py, no ROS and no bag: messages built in the test
#   with the fields the script reads. The normal case (a joint behind, ahead, going the other
#   way; a move that aborts; the first move after an activate), the failure path (an empty bag,
#   a bag without the controller state, a tolerance file without a joint, a bag that cannot be
#   read in main) and the edges: the lag exactly at the tolerance and just past it, a reference
#   velocity of 0, NaN and +-inf, the pause that ends a move and the abort window exactly at
#   their limit, the feedback exactly at the movement threshold. No timing-dependent asserts.

import math
from types import SimpleNamespace

import lag_from_bag as lb
import pytest

N = len(lb.ARM_JOINTS)
J4, J5 = 3, 4


def state(ref, fb, vel, names=lb.ARM_JOINTS):
    """Return a controller state message with the fields the script reads."""
    return SimpleNamespace(
        joint_names=list(names),
        reference=SimpleNamespace(positions=list(ref), velocities=list(vel)),
        feedback=SimpleNamespace(positions=list(fb)))


def status(mode, stamp):
    """Return a supervisor status message."""
    sec = int(stamp)
    return SimpleNamespace(mode=mode, stamp=SimpleNamespace(sec=sec,
                                                            nanosec=round((stamp - sec) * 1e9)))


def sample(t, ref5=0.0, fb5=0.0, vel5=0.0):
    """Return a sample where only J5 is off 0."""
    ref = [0.0] * N
    fb = [0.0] * N
    vel = [0.0] * N
    ref[J5], fb[J5], vel[J5] = ref5, fb5, vel5
    return (t, ref, fb, vel)


def ramp(t0, steps, lag5=0.05):
    """Return J5 moving at 0.2 rad/s from t0, a sample every 0.1 s, lag5 rad behind, then still."""
    out = [sample(t0)]
    for k in range(1, steps + 1):
        ref = 0.02 * k
        out.append(sample(t0 + 0.1 * k, ref, ref - lag5, 0.2))
    end = out[-1][1][J5]
    for k in range(1, 15):
        out.append(sample(t0 + 0.1 * (steps + k), end, end, 0.0))
    return out


# lag()

def test_lag_positive_when_behind_in_both_directions():
    assert lb.lag(1.0, 0.9, 0.5) == pytest.approx(0.1)
    assert lb.lag(-1.0, -0.9, -0.5) == pytest.approx(0.1)


def test_lag_negative_when_ahead():
    assert lb.lag(1.0, 1.1, 0.5) == pytest.approx(-0.1)


def test_lag_none_at_rest_velocity():
    assert lb.lag(1.0, 0.5, 0.0) is None
    assert lb.lag(1.0, 0.5, -7e-16) is None  # the controller at rest, #232 bags
    assert lb.lag(1.0, 0.5, lb.VEL_EPS * 0.999) is None
    assert lb.lag(1.0, 0.5, lb.VEL_EPS) == pytest.approx(0.5)


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, None])
def test_lag_none_for_a_value_not_finite(bad):
    assert lb.lag(bad, 0.0, 1.0) is None
    assert lb.lag(0.0, bad, 1.0) is None
    assert lb.lag(0.0, 0.0, bad) is None


# load_tolerances() and check_topics()

def test_tolerances_of_the_repo_load():
    values = lb.load_tolerances()
    assert len(values) == N
    assert all(v > 0.0 for v in values)


def write_tolerances(path, joints, values=None):
    values = values or [0.087] * len(joints)
    lines = ['arm_controller:', '  ros__parameters:', '    constraints:']
    for name, value in zip(joints, values):
        lines += [f'      {name}:', f'        trajectory: {value}', '        goal: 0.07']
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def test_tolerances_in_joint_order(tmp_path):
    path = tmp_path / 'c.yaml'
    write_tolerances(path, list(reversed(lb.ARM_JOINTS)), [0.1 * (N - k) for k in range(N)])
    assert lb.load_tolerances(str(path)) == pytest.approx([0.1 * (k + 1) for k in range(N)])


def test_tolerances_missing_joint_raises(tmp_path):
    path = tmp_path / 'c.yaml'
    write_tolerances(path, lb.ARM_JOINTS[:-1])
    with pytest.raises(ValueError, match='joint6output_to_joint6'):
        lb.load_tolerances(str(path))


def test_tolerances_empty_file_raises(tmp_path):
    path = tmp_path / 'c.yaml'
    path.write_text('', encoding='utf-8')
    with pytest.raises(ValueError):
        lb.load_tolerances(str(path))


def test_bag_without_controller_state_raises():
    with pytest.raises(ValueError, match='controller_state'):
        lb.check_topics({'/joint_states': 'sensor_msgs/msg/JointState'}, 'bag')
    lb.check_topics({lb.STATE_TOPIC: 'control_msgs/msg/JointTrajectoryControllerState'}, 'bag')


# collect()

def test_collect_empty_bag():
    assert lb.collect([]) == ([], [], [])


def test_collect_puts_the_joints_in_order():
    names = list(reversed(lb.ARM_JOINTS))
    values = [float(k) for k in range(N)]
    msg = state(values, values, values, names)
    samples, _, _ = lb.collect([(lb.STATE_TOPIC, msg, 1.0)])
    assert samples[0][1] == list(reversed(values))
    assert samples[0][2] == list(reversed(values))
    assert samples[0][3] == list(reversed(values))


def test_collect_skips_a_state_without_every_joint():
    msg = state([0.0] * (N - 1), [0.0] * (N - 1), [], lb.ARM_JOINTS[:-1])
    assert lb.collect([(lb.STATE_TOPIC, msg, 1.0)])[0] == []


def test_collect_reference_without_velocities_raises():
    with pytest.raises(ValueError, match='velocities'):
        lb.collect([(lb.STATE_TOPIC, state([0.0] * N, [0.0] * N, []), 1.0)])


def test_collect_heartbeats_and_activations():
    records = [
        (lb.HEARTBEAT_TOPIC, SimpleNamespace(state=0), 1.0),
        (lb.STATUS_TOPIC, status(0, 0.5), 1.0),
        (lb.STATUS_TOPIC, status(lb.MODE_MONITORING, 2.0), 2.0),
        # the latched status read again: the same activate
        (lb.STATUS_TOPIC, status(lb.MODE_MONITORING, 2.0), 3.0),
        (lb.STATUS_TOPIC, status(lb.MODE_MONITORING, 9.0), 9.0),
    ]
    _, heartbeats, activations = lb.collect(records)
    assert heartbeats == [(1.0, 0)]
    assert activations == [pytest.approx(2.0), pytest.approx(9.0)]


# moves()

def test_no_moves_when_the_reference_is_still():
    assert lb.moves([sample(0.1 * k, vel5=7e-16) for k in range(20)]) == []
    assert lb.moves([]) == []


def test_one_move_ends_at_the_first_sample_at_rest():
    assert lb.moves(ramp(0.0, 10)) == [(0, 11)]


def test_a_bag_that_ends_during_a_move_ends_the_move_at_its_last_sample():
    assert lb.moves(ramp(0.0, 10)[:6]) == [(0, 5)]


def test_one_sample_at_rest_splits_two_moves():
    # run_goals.py sends the goal right after the start pose (#254: G05 -> S, then S -> G09)
    first = ramp(0.0, 5)[:7]
    second = ramp(0.6, 5)[1:]
    assert lb.moves(first + second) == [(0, 6), (6, 12)]


def test_a_jump_of_the_reference_at_rest_is_not_a_move():
    # the controller's hold after an abort or an activate: a new position, velocity 0
    samples = [sample(0.0), sample(0.1, 0.04), sample(0.2, 0.04)]
    assert lb.moves(samples) == []


# peaks() and the tolerance mark

def test_peak_lag_of_the_moving_joint_only():
    samples = ramp(0.0, 10, lag5=0.05)
    first, last = lb.moves(samples)[0]
    per_joint = lb.peaks(samples, first, last)
    assert per_joint[J5][0] == pytest.approx(0.05)
    assert per_joint[J5][1] == pytest.approx(0.05)
    assert per_joint[J4][0] is None  # never moves: no lag
    assert per_joint[J4][1] == 0.0


def test_peak_error_of_a_joint_ahead():
    samples = ramp(0.0, 10, lag5=-0.1)
    assert lb.peaks(samples, 0, 11)[J5] == (pytest.approx(-0.1), pytest.approx(0.1))


def test_peak_leaves_out_the_offset_at_rest():
    samples = ramp(0.0, 10, lag5=0.05)
    t, ref, fb, vel = samples[0]
    samples[0] = (t, ref, [0.1] * N, vel)  # 0.1 rad off before the move: not its error
    assert lb.peaks(samples, 0, 11)[J4] == (None, 0.0)


def test_peak_skips_nan_feedback():
    samples = ramp(0.0, 10, lag5=0.05)
    t, ref, fb, vel = samples[5]
    fb = list(fb)
    fb[J5] = math.nan
    samples[5] = (t, ref, fb, vel)
    per_joint = lb.peaks(samples, 0, 10)
    assert per_joint[J5][0] == pytest.approx(0.05)


def test_peak_none_when_every_sample_is_nan():
    samples = [sample(0.1 * k, 0.1 * k, math.nan, 1.0) for k in range(5)]
    assert lb.peaks(samples, 0, 4)[J5] == (None, None)


def test_mark_exactly_at_the_tolerance_and_just_past_it():
    tolerance = 0.087
    assert lb.degrees_or_dash(tolerance, tolerance, tolerance) == f'{math.degrees(0.087):.2f}'
    assert lb.degrees_or_dash(tolerance, tolerance + 1e-6, tolerance).endswith('*')
    assert lb.degrees_or_dash(None, None, tolerance) == '-'


def test_mark_uses_the_error_not_the_lag():
    # a joint ahead of its trajectory aborts too: the controller checks |error|
    assert lb.degrees_or_dash(-0.1, 0.1, 0.087).endswith('*')


# aborted()

MOVED = [(0.0, 0), (1.5, lb.STATE_MOVING)]


def test_aborted_when_the_mission_goes_to_error_during_the_move():
    assert lb.aborted(MOVED + [(1.8, lb.STATE_ERROR)], 1.0, 2.0, 9.0) == 'yes'


def test_aborted_by_the_goal_tolerance_after_goal_time():
    # goal_time 1.0 s after the end, then MoveIt and the mission: still this move
    assert lb.aborted(MOVED + [(3.5, lb.STATE_ERROR)], 1.0, 2.0, 9.0) == 'yes'


def test_error_exactly_when_the_next_move_starts_is_not_this_move():
    beats = MOVED + [(9.0, lb.STATE_ERROR)]
    assert lb.aborted(beats, 1.0, 2.0, 9.0) == 'no'
    assert lb.aborted(beats, 1.0, 2.0, 9.0 + 1e-6) == 'yes'


def test_not_aborted_when_the_mission_moved_and_went_back_to_idle():
    assert lb.aborted(MOVED + [(2.5, 0)], 1.0, 2.0, math.inf) == 'no'


def test_aborted_says_stop_after_a_halt():
    # a halt cancels the trajectory: the mission goes to STOPPED, not ERROR
    assert lb.aborted(MOVED + [(1.8, lb.STATE_STOPPED)], 1.0, 2.0, 9.0) == 'stop'


def test_aborted_unknown_without_heartbeat_or_already_in_error():
    assert lb.aborted([], 1.0, 2.0, 9.0) == '?'
    assert lb.aborted([(0.5, lb.STATE_ERROR), (1.5, lb.STATE_ERROR)], 1.0, 2.0, 9.0) == '?'


def test_aborted_unknown_for_a_move_the_mission_did_not_send():
    # the mission IDLE all along: the move came from RViz or another client
    assert lb.aborted([(0.0, 0), (1.5, 0), (2.5, 0)], 1.0, 2.0, 9.0) == '?'


# start_delay() and first_after()

def delayed_start(still_samples, threshold_rad):
    """J5's reference starts at t 1.0, its feedback stays for `still_samples`, then jumps."""
    samples = [sample(0.9)]
    for k in range(1, 12):
        ref = 0.02 * k
        fb = 0.0 if k <= still_samples else threshold_rad
        samples.append(sample(0.9 + 0.1 * k, ref, fb, 0.2))
    return samples


def test_start_delay_to_the_first_joint_that_moves():
    samples = delayed_start(4, math.radians(lb.MOVED_DEG) * 2)
    delay, joint = lb.start_delay(samples, 0, len(samples) - 1)
    assert delay == pytest.approx(0.4)
    assert joint == J5


def test_start_delay_names_the_joint_that_moved_most():
    samples = delayed_start(4, math.radians(lb.MOVED_DEG) * 3)
    t, ref, fb, vel = samples[5]
    samples[5] = (t, ref, [math.radians(lb.MOVED_DEG) * 1.5] * J5 + fb[J5:], vel)
    assert lb.start_delay(samples, 0, len(samples) - 1)[1] == J5


def test_feedback_exactly_at_the_threshold_has_not_moved():
    samples = delayed_start(4, math.radians(lb.MOVED_DEG))
    assert lb.start_delay(samples, 0, len(samples) - 1) is None
    samples = delayed_start(4, math.radians(lb.MOVED_DEG) * 1.001)
    assert lb.start_delay(samples, 0, len(samples) - 1)[0] == pytest.approx(0.4)


def test_start_delay_skips_a_nan_origin():
    samples = delayed_start(2, 0.1)
    t, ref, fb, vel = samples[0]
    fb = list(fb)
    fb[J5] = math.nan
    samples[0] = (t, ref, fb, vel)
    assert lb.start_delay(samples, 0, len(samples) - 1) is None


def test_first_move_after_each_activate():
    samples = ramp(0.0, 5) + ramp(5.0, 5)
    spans = lb.moves(samples)
    assert len(spans) == 2
    # two activates before the first move: only the second one has it
    assert lb.first_after([-2.0, -1.0], spans, samples) == [(-1.0, 0)]
    assert lb.first_after([-1.0, 3.0], spans, samples) == [(-1.0, 0), (3.0, 1)]
    assert lb.first_after([20.0], spans, samples) == []
    assert lb.first_after([], spans, samples) == []


# report() and main()

def test_report_of_an_empty_bag():
    assert lb.report([], [], [], [0.087] * N) == ['no moves: the reference never changes']


def test_report_of_an_aborted_move_over_the_tolerance():
    samples = ramp(10.0, 10, lag5=0.1)
    beats = [(9.0, 0), (10.5, lb.STATE_MOVING), (11.5, lb.STATE_ERROR)]
    lines = lb.report(samples, beats, [5.0], [0.087] * N)
    row = lines[2].split()
    assert row[0] == '0'
    assert row[-4:] == ['-/0', f'{math.degrees(0.1):.2f}*/11', '-/0', 'yes']
    # the feedback of ramp() leaves its start with the first change of the reference
    assert 'move 0: first joint moving after 0.00 s (J5)' in lines[-1]


def test_report_without_activate():
    lines = lb.report(ramp(0.0, 5), [], [], [0.087] * N)
    assert lines[2].split()[-1] == '?'
    assert 'no activate' in lines[-1]


def test_main_without_a_bag_prints_the_usage():
    assert lb.main([]) == 2
    assert lb.main(['--help']) == 0


def test_main_reports_a_bag_it_cannot_read(monkeypatch, capsys):
    def missing(path):
        raise ValueError(f'{path}: no {lb.STATE_TOPIC} in the bag')

    monkeypatch.setattr(lb, 'read_bag', missing)
    assert lb.main(['a', 'b']) == 1
    assert capsys.readouterr().err.count('error:') == 2


def test_main_prints_each_bag(monkeypatch, capsys):
    monkeypatch.setattr(lb, 'read_bag', lambda path: (ramp(0.0, 5), [], [1.0e9]))
    assert lb.main(['a']) == 0
    assert 'J5' in capsys.readouterr().out
