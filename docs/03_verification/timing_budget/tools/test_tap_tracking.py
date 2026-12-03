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
"""Unit tests of tap_tracking.py."""

import os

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
    rows = [row for row in open(FAULT).read().splitlines()
            if keep(float(row.split(',')[0]), row.split(',')[1])]
    path.write_text('\n'.join(rows) + '\n')
    return str(path)


def test_the_fault_of_3_dec():
    """Check the ramp, the turn that crossed the limit, the stop and its ack."""
    found = tap_tracking.analyse(tap_frames.read_tap(FAULT), 1.0)
    turns = found['turns']
    first = found['first_new']
    assert (turns[first - 1][1], turns[first][1]) == (6.24, 6.57)
    assert found['last'] - first + 1 == 12
    assert turns[-1][1] == 10.24
    # 6.24 deg until the servo starts, so the third target of the ramp is 1.00 deg ahead.
    assert turns[found['over']][1:] == (7.24, 6.24)
    assert found['at_limit']
    assert (found['stop'] - found['seen']) * 1000 == pytest.approx(299.7, abs=0.05)
    assert (found['stop'] - turns[found['over']][0]) * 1000 == pytest.approx(336.0, abs=0.05)
    assert (found['stop'] - turns[first][0]) * 1000 == pytest.approx(403.0, abs=0.05)
    assert (found['ack'] - found['stop']) * 1000 == pytest.approx(36.9, abs=0.05)
    lines = '\n'.join(tap_tracking.report(FAULT, tap_frames.read_tap(FAULT), 1.0))
    assert '299.7 ms to the stop frame' in lines
    assert 'stop frame to the end of its ack: 36.9 ms' in lines
    assert 'at the limit within the 0.01 deg of the wire' in lines
    assert tap_tracking.main([FAULT]) == 0


def test_the_limit_either_side_of_the_first_lag():
    """Check a limit just under the 1.00 deg lag (same turn, clear) and just over (next)."""
    tap = tap_frames.read_tap(FAULT)
    at_one = tap_tracking.analyse(tap, 1.0)
    under = tap_tracking.analyse(tap, 0.99)
    assert under['over'] == at_one['over']
    assert not under['at_limit']
    over = tap_tracking.analyse(tap, 1.01)
    assert over['over'] == at_one['over'] + 1
    assert not over['at_limit']
    assert (over['stop'] - over['seen']) * 1000 == pytest.approx(268.1, abs=0.05)
    # A limit the lag never reached: the last turn is not over it.
    assert tap_tracking.analyse(tap, 8.0)['over'] is None
    assert 'is not over 8 deg' in '\n'.join(tap_tracking.report(FAULT, tap, 8.0))


def test_a_tap_without_a_stop():
    """Check that a stream with no stop says so, with exit code 1."""
    assert tap_tracking.analyse(tap_frames.read_tap(TURN_3_DEC), 1.0) == 'no stop after a send'
    assert tap_tracking.main([TURN_3_DEC]) == 1


def test_an_empty_tap(tmp_path):
    """Check that a tap with no row has no stop."""
    empty = tmp_path / 'empty.csv'
    empty.write_text('')
    assert tap_tracking.analyse(tap_frames.read_tap(str(empty)), 1.0) == 'no stop after a send'


def test_a_stop_without_a_ramp(tmp_path):
    """Check that a stop after sends of one target is not a tracking fault."""
    path = rewrite(tmp_path, lambda at, side: at < RAMP_STARTS_S - 0.01 or (
        at > STOP_S - 0.001 and side == 'DRV' and at < STOP_S + 0.001))
    found = tap_tracking.analyse(tap_frames.read_tap(path), 1.0)
    assert found == 'the J1 target never changed before the stop'


def test_a_stop_without_its_ack(tmp_path):
    """Check that a stop the arm never acknowledged is reported as such."""
    path = rewrite(tmp_path, lambda at, side: at < STOP_S or side == 'DRV')
    tap = tap_frames.read_tap(path)
    found = tap_tracking.analyse(tap, 1.0)
    assert found['ack'] is None
    assert (found['stop'] - found['seen']) * 1000 == pytest.approx(299.7, abs=0.05)
    assert 'the stop got no ack' in '\n'.join(tap_tracking.report(path, tap, 1.0))


def test_a_ramp_without_status_frames(tmp_path):
    """Check that a ramp whose polls are lost has no lag to time."""
    path = rewrite(tmp_path, lambda at, side: at < RAMP_STARTS_S - 0.01 or side == 'DRV')
    tap = tap_frames.read_tap(path)
    found = tap_tracking.analyse(tap, 1.0)
    assert found['over'] is None
    assert found['seen'] is None
    lines = '\n'.join(tap_tracking.report(path, tap, 1.0))
    assert 'no J1 status frame in the ramp' in lines
    assert 'is not over 1 deg' in lines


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


@pytest.mark.parametrize('value', ['nan', 'inf', '-inf', '0', '-1'])
def test_a_limit_that_is_not_an_angle_is_refused(value):
    """Check that NaN, infinity, zero and a negative limit stop the script."""
    with pytest.raises(SystemExit):
        tap_tracking.main([FAULT, '--limit-deg', value])
