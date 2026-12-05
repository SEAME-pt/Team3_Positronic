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
#   Unit tests for tap_tracking.py (#127), no ROS and no arm, on the recorded excerpt in
#   data/: the second tracking fault of 3 Dec 2026 (J1 sent 20 deg in 2 s with
#   tracking_error_deg:=1). Normal case: the ramp, the lag, the turn from which it stays over
#   the limit, the 299.7 ms to the stop frame and the 36.9 ms to its ack. Failure path: a tap
#   with no stop, a stop with no ramp before it, a stop that gets no ack, a ramp whose status
#   frames are lost. Edges: the limit just under and just over the lag of the first turn, the
#   servo's steps at 0 deg, one step either side, and both ends, a negative target, NaN and
#   infinity as the limit.
#   Then, after the review of 3 Dec 2026: the limit is the constant LIMIT_DEG now, so the edges
#   move it and the argument tests go; report() takes what analyse() found; a lost status
#   frame keeps the last pose for the driver's 100 ms, not longer; a tap that cannot be read.
#   Then, after the changes of the evening of 3 Dec 2026: a stop before the J1
#   target changes is passed over and the turns start again after it; the ack is looked for
#   only up to the next stop; a last turn with no pose says its lag is not known; a binary
#   file cannot be read.
#   Then, after the agents' review of the same evening: a poll counts only when its
#   sync-write came within the echo timeout (none at all with a timeout of 0, the previous
#   pose bridged when the last sync-write is taken out); a ramp whose last sends hold their
#   target still ends at the stop; a lag over the limit only in the last turn has no next
#   send; the bridge pinned where the pose moves, and exactly at its edge; the wire's half
#   step around the limit; the report's lines.
"""Unit tests of tap_tracking.py."""

import os
import pathlib

import pytest
import tap_frames
import tap_tracking

DATA = os.path.join(os.path.dirname(__file__), 'data')
FAULT = os.path.join(DATA, 'tap_tracking_2026-12-03.csv')
TURN_3_DEC = os.path.join(DATA, 'tap_turn_2026-12-03.csv')
RAMP_STARTS_S = 15.634
STOP_S = 16.037


def rewrite(tmp_path, keep):
    """Write the rows of FAULT that `keep(seconds, side)` accepts and return the path."""
    path = tmp_path / 'tap.csv'
    rows = [row for row in pathlib.Path(FAULT).read_text().splitlines()
            if keep(float(row.split(',')[0]), row.split(',')[1])]
    path.write_text('\n'.join(rows) + '\n')
    return str(path)


def retarget(tmp_path, when, target):
    """Write FAULT with the J1 target of the sends at `when(seconds)` set to hex `target`."""
    rows = []
    for row in pathlib.Path(FAULT).read_text().splitlines():
        at, side, size, data = row.split(',')
        if side == 'DRV' and when(float(at)) and data.startswith('fefe0f22'):
            data = data[:8] + target + data[12:]
        rows.append(','.join((at, side, size, data)))
    path = tmp_path / 'tap.csv'
    path.write_text('\n'.join(rows) + '\n')
    return str(path)


def turn_lag(found, index):
    """Return the lag of one turn of what analyse() found."""
    _, target, pose = found['turns'][index]
    return target - pose


def test_the_fault_of_3_dec():
    """Check the ramp, the turn that crossed the limit, the stop and its ack."""
    found = tap_tracking.analyse(tap_frames.read_tap(FAULT))
    turns = found['turns']
    first = found['first_new']
    assert (turns[first - 1][1], turns[first][1]) == (6.24, 6.57)
    assert len(turns) - first == 12
    assert turns[-1][1] == 10.24
    # 6.24 deg until the servo starts, so the third target of the ramp is 1.00 deg ahead.
    assert turns[found['over']][1:] == (7.24, 6.24)
    assert found['at_limit']
    assert (found['stop'] - found['seen']) * 1000 == pytest.approx(299.7, abs=0.05)
    assert (found['stop'] - turns[found['over']][0]) * 1000 == pytest.approx(336.0, abs=0.05)
    assert (found['stop'] - turns[first][0]) * 1000 == pytest.approx(403.0, abs=0.05)
    assert (found['ack'] - found['stop']) * 1000 == pytest.approx(36.9, abs=0.05)
    lines = '\n'.join(tap_tracking.report(FAULT, found))
    assert '299.7 ms to the stop frame' in lines
    assert 'stop frame to the end of its ack: 36.9 ms' in lines
    assert 'at the limit within the 0.01 deg of the wire' in lines
    assert ('  J1 lag, the target of a send minus the pose of its poll: 2.03 deg at most, 2.03 '
            'in the ramp') in lines
    assert '403.0 ms after the first new target, 35.7 ms after the last send' in lines
    assert tap_tracking.main([FAULT]) == 0


def test_the_limit_either_side_of_the_first_lag(monkeypatch):
    """Check a limit just under the 1.00 deg lag (same turn, clear) and just over (next)."""
    tap = tap_frames.read_tap(FAULT)
    at_one = tap_tracking.analyse(tap)
    monkeypatch.setattr(tap_tracking, 'LIMIT_DEG', 0.99)
    under = tap_tracking.analyse(tap)
    assert under['over'] == at_one['over']
    assert not under['at_limit']
    monkeypatch.setattr(tap_tracking, 'LIMIT_DEG', 1.01)
    over = tap_tracking.analyse(tap)
    assert over['over'] == at_one['over'] + 1
    assert not over['at_limit']
    assert (over['stop'] - over['seen']) * 1000 == pytest.approx(268.1, abs=0.05)
    # A limit the lag never reached: the last turn is not over it.
    monkeypatch.setattr(tap_tracking, 'LIMIT_DEG', 8.0)
    never = tap_tracking.analyse(tap)
    assert never['over'] is None
    assert 'is not over 8 deg' in '\n'.join(tap_tracking.report(FAULT, never))


def test_the_limit_within_half_a_step_of_the_wire(monkeypatch):
    """Check a limit of 0.996 deg: the lag of 1.00 deg is over it, and at the limit."""
    monkeypatch.setattr(tap_tracking, 'LIMIT_DEG', 0.996)
    found = tap_tracking.analyse(tap_frames.read_tap(FAULT))
    assert turn_lag(found, found['over']) == pytest.approx(1.0)
    assert found['at_limit']


def test_a_tap_without_a_stop():
    """Check that a stream with no stop says so, with exit code 1."""
    assert tap_tracking.analyse(tap_frames.read_tap(TURN_3_DEC)) == 'no stop after a new J1 target'
    assert tap_tracking.main([TURN_3_DEC]) == 1


def test_an_empty_tap(tmp_path):
    """Check that a tap with no row has no stop."""
    empty = tmp_path / 'empty.csv'
    empty.write_text('')
    assert tap_tracking.analyse(tap_frames.read_tap(str(empty))) == 'no stop after a new J1 target'


def test_a_stop_without_a_ramp(tmp_path):
    """Check that a stop after sends of one target is passed over: no stop to time."""
    path = rewrite(tmp_path, lambda at, side: at < RAMP_STARTS_S - 0.01 or (
        at > STOP_S - 0.001 and side == 'DRV' and at < STOP_S + 0.001))
    found = tap_tracking.analyse(tap_frames.read_tap(path))
    assert found == 'no stop after a new J1 target'


def test_a_stop_before_the_ramp_ends_an_earlier_run(tmp_path):
    """Check a stop 100 ms before the ramp, with J1 held at 5.00 deg before it, 6.24 after."""
    early = RAMP_STARTS_S - 0.1
    path = pathlib.Path(retarget(tmp_path, lambda at: at < early, '01f4'))  # 5.00 deg
    rows = path.read_text().splitlines() + [f'{early:.6f},DRV,5,fefe0229fa']
    path.write_text('\n'.join(sorted(rows, key=lambda row: float(row.split(',')[0]))) + '\n')
    found = tap_tracking.analyse(tap_frames.read_tap(str(path)))
    turns, first = found['turns'], found['first_new']
    # The change from 5.00 to 6.24 across the early stop is not taken for the ramp.
    assert turns[0][0] > early
    assert turns[first][0] == pytest.approx(RAMP_STARTS_S, abs=0.0005)
    assert (turns[first - 1][1], turns[first][1]) == (6.24, 6.57)
    assert (found['stop'] - found['seen']) * 1000 == pytest.approx(299.7, abs=0.05)


def test_a_stop_after_the_ramp_has_ended(tmp_path):
    """Check a ramp whose last sends hold J1 at 9.58 deg: the stop still ends it."""
    path = retarget(tmp_path, lambda at: at > 15.96, '03be')
    found = tap_tracking.analyse(tap_frames.read_tap(path))
    assert found['stop'] == pytest.approx(STOP_S, abs=0.0005)
    assert [turn[1] for turn in found['turns'][-3:]] == [9.58] * 3


def test_a_poll_without_its_sync_write_in_time_gives_no_pose(tmp_path, monkeypatch):
    """Check the last sync-write taken out (the pose before it stands) and a timeout of 0."""
    path = rewrite(tmp_path, lambda at, side: at != 16.022187)  # the last turn's sync-write
    turns = tap_tracking.analyse(tap_frames.read_tap(path))['turns']
    assert turns[-1][2] == turns[-2][2] == 7.91  # not 8.34, its poll's
    monkeypatch.setattr(tap_frames, 'ECHO_TIMEOUT_S', 0.0)
    found = tap_tracking.analyse(tap_frames.read_tap(FAULT))
    assert {pose for _, _, pose in found['turns']} == {None}
    assert 'no J1 status frame in the ramp' in '\n'.join(tap_tracking.report(FAULT, found))


def test_a_lag_over_the_limit_only_in_the_last_turn(tmp_path, monkeypatch):
    """Check the last poll lost (10.24 - 7.91 deg) with a limit of 2.2: no next send."""
    path = rewrite(tmp_path, lambda at, side: side == 'DRV' or not 16.000907 <= at < STOP_S)
    monkeypatch.setattr(tap_tracking, 'LIMIT_DEG', 2.2)
    found = tap_tracking.analyse(tap_frames.read_tap(path))
    assert (found['over'], found['seen']) == (len(found['turns']) - 1, None)
    assert turn_lag(found, -1) == pytest.approx(2.33)
    assert 'the read() that saw it' not in '\n'.join(tap_tracking.report(path, found))


def test_a_stop_without_its_ack(tmp_path):
    """Check that a stop the arm never acknowledged is reported as such."""
    path = rewrite(tmp_path, lambda at, side: at < STOP_S or side == 'DRV')
    found = tap_tracking.analyse(tap_frames.read_tap(path))
    assert found['ack'] is None
    assert (found['stop'] - found['seen']) * 1000 == pytest.approx(299.7, abs=0.05)
    assert 'the stop got no ack' in '\n'.join(tap_tracking.report(path, found))


def test_the_ack_of_a_later_stop_is_not_this_ones(tmp_path):
    """Check a stop with no ack and a second stop acked later; without the second, it counts."""
    ack = '16.336000,ATOM,6,fefe032901fa\n'
    for second, expected in (('16.300000,DRV,5,fefe0229fa\n', None), ('', 16.336)):
        path = rewrite(tmp_path, lambda at, side: at < STOP_S or side == 'DRV')
        with open(path, 'a') as tap:
            tap.write(second + ack)
        found = tap_tracking.analyse(tap_frames.read_tap(path))
        assert found['stop'] == pytest.approx(STOP_S, abs=0.0005)
        assert found['ack'] == expected


def test_a_ramp_without_status_frames(tmp_path):
    """Check a ramp whose polls are lost: the last pose for 100 ms, then no lag to time."""
    path = rewrite(tmp_path, lambda at, side: at < RAMP_STARTS_S - 0.01 or side == 'DRV')
    found = tap_tracking.analyse(tap_frames.read_tap(path))
    ramp = [pose for _, _, pose in found['turns'][found['first_new']:]]
    assert ramp[:3] == [6.24] * 3  # the last frame, 10 ms before the ramp, stands 100 ms
    assert set(ramp[3:]) == {None}
    assert found['over'] is None
    assert found['seen'] is None
    assert 'no J1 pose for the last turn: its lag is not known' in '\n'.join(
        tap_tracking.report(path, found))
    # Lost from 200 ms before the ramp: no pose in it at all.
    path = rewrite(tmp_path, lambda at, side: at < RAMP_STARTS_S - 0.2 or side == 'DRV')
    found = tap_tracking.analyse(tap_frames.read_tap(path))
    assert 'no J1 status frame in the ramp' in '\n'.join(tap_tracking.report(path, found))


def test_angle_from_steps():
    """Check the driver's conversion: 2048 steps at 0 deg, truncated toward zero."""
    assert tap_tracking.angle_deg(2048) == 0.0
    assert tap_tracking.angle_deg(2047) == 0.08
    assert tap_tracking.angle_deg(2049) == -0.08
    assert tap_tracking.angle_deg(2053) == -0.43  # decode.cpp: -43, not -44
    assert tap_tracking.angle_deg(2011) == 3.25  # the rest pose of trial 1
    assert tap_tracking.angle_deg(0) == 180.0
    assert tap_tracking.angle_deg(4095) == -179.91


def test_target_of_a_send():
    """Check a positive and a negative J1 target of a send_angles frame."""
    assert tap_tracking.j1_target_deg(bytes.fromhex('fefe0f220270')) == 6.24
    assert tap_tracking.j1_target_deg(bytes.fromhex('fefe0f22ff9c')) == -1.0


def test_a_lost_status_frame_keeps_the_last_pose_for_100_ms(tmp_path):
    """Check four lost polls where J1 moves: 6.59 deg stands three turns, then None."""
    sends = tap_frames.read_tap(FAULT).times(tap_frames.SEND_ANGLES)
    full = [pose for _, _, pose in tap_tracking.turns_before_stop(tap_frames.read_tap(FAULT))[0]]
    assert full[13:19] == [6.59, 6.94, 7.29, 7.55, 7.91, 8.34]
    turns = tap_tracking.turns_before_stop(tap_frames.read_tap(rewrite(
        tmp_path, lambda at, side: side == 'DRV' or not sends[14] <= at < sends[18])))[0]
    assert [pose for _, _, pose in turns[13:19]] == [6.59, 6.59, 6.59, 6.59, None, 8.34]


def test_the_bridge_at_its_edge(tmp_path, monkeypatch):
    """Check a pose exactly BRIDGE_S old (kept) and 1 us older (None), the ramp's polls lost."""
    tap = tap_frames.read_tap(rewrite(
        tmp_path, lambda at, side: at < RAMP_STARTS_S - 0.01 or side == 'DRV'))
    sends = tap.times(tap_frames.SEND_ANGLES)
    age = sends[10] - tap.end_of(tap_frames.sync_write_at(tap, sends[6], sends[7]),
                                 tap_frames.SYNC_WRITE_SIZE)
    monkeypatch.setattr(tap_tracking, 'BRIDGE_S', age)
    assert tap_tracking.turns_before_stop(tap)[0][10][2] == 6.24
    monkeypatch.setattr(tap_tracking, 'BRIDGE_S', age - 1e-6)
    assert tap_tracking.turns_before_stop(tap)[0][10][2] is None


def test_a_tap_that_cannot_be_read(tmp_path, capsys):
    """Check that a missing file and a binary file give exit code 1 and say why."""
    binary = tmp_path / 'tap.bin'
    binary.write_bytes(b'\x00' * 200_000)  # one field longer than csv allows
    assert tap_tracking.main([str(tmp_path / 'missing.csv'), str(binary)]) == 1
    out = capsys.readouterr().out
    assert 'missing.csv: cannot read it' in out
    assert 'tap.bin: cannot read it: not a csv' in out
