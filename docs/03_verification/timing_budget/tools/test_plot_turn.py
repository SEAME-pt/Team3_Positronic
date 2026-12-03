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
#   Unit tests for plot_turn.py (#127), no ROS and no arm, on the recorded excerpts in data/.
#   Normal case: one second of the tap of 3 Dec 2026, 31 sends, one of them with a sync-write
#   at 44.0 ms, inside the echo timeout. Failure path: the excerpt of 24 Nov 2026 with the one
#   sync-write past the echo timeout (65.3 ms) and the second without sends after it, and a
#   send whose sync-write is taken out of the tap. Edges: an echo timeout exactly at the
#   sync-write time and just under it, a tap with no send, an empty tap, NaN and infinity as
#   arguments. The png is drawn only where matplotlib is installed.
"""Unit tests of plot_turn.py."""

import os

import plot_turn
import pytest
import tap_frames

DATA = os.path.join(os.path.dirname(__file__), 'data')
TURN_3_DEC = os.path.join(DATA, 'tap_turn_2026-12-03.csv')
TURN_24_NOV = os.path.join(DATA, 'tap_turn_2026-11-24.csv')
REST_3_DEC = os.path.join(DATA, 'tap_rest_2026-12-03.csv')
SYNC_WRITE_START = 'fffffe34832907'


def test_a_second_of_the_stream_of_3_dec():
    """Check the period, the ack and the sync-write of 31 sends with nothing between them."""
    tap = tap_frames.read_tap(TURN_3_DEC)
    intervals = plot_turn.send_intervals(tap)
    assert len(intervals) == 30
    assert all(plain for _, _, plain in intervals)
    periods = [ms for _, ms, _ in intervals]
    assert sum(periods) / len(periods) == pytest.approx(33.4, abs=0.05)
    assert max(periods) == pytest.approx(45.2, abs=0.05)
    replies = plot_turn.send_replies(tap, 60.0)
    assert len(replies['ack_ms']) == 31
    assert len(replies['sync_write_ms']) == 31
    assert max(replies['sync_write_ms']) == pytest.approx(44.0, abs=0.05)
    assert replies['none'] == []
    assert replies['late'] == []


def test_the_late_sync_write_of_24_nov():
    """Check the send whose sync-write came past the echo timeout, and the second without."""
    tap = tap_frames.read_tap(TURN_24_NOV)
    intervals = plot_turn.send_intervals(tap)
    assert len(intervals) == 8
    assert [round(ms) for _, ms, _ in intervals if ms >= plot_turn.STREAM_GAP_MS] == [1037]
    # The gripper read of then, with its get_angles, between two sends: about 72 ms.
    assert [round(ms, 1) for _, ms, plain in intervals
            if not plain and ms < plot_turn.STREAM_GAP_MS] == [72.7, 72.6]
    replies = plot_turn.send_replies(tap, 60.0)
    assert replies['none'] == []
    assert len(replies['late']) == 1
    assert replies['late'][0][1] == pytest.approx(65.3, abs=0.05)
    lines = '\n'.join(plot_turn.report(TURN_24_NOV, tap, 60.0))
    assert 'left out: 1 (1037 ms at 436.5 s)' in lines
    assert 'later than the echo timeout (60 ms): 1 (65.3 ms at 436.5 s)' in lines
    assert 'together 1 of 9' in lines


def test_the_echo_timeout_at_its_edge():
    """Check that a sync-write exactly at the echo timeout is on time, just past it late."""
    tap = tap_frames.read_tap(TURN_24_NOV)
    exact = max(plot_turn.send_replies(tap, 60.0)['sync_write_ms'])
    assert plot_turn.send_replies(tap, exact)['late'] == []
    assert len(plot_turn.send_replies(tap, exact - 0.001)['late']) == 1


def test_a_send_without_its_sync_write(tmp_path):
    """Check that a sync-write taken out of the tap is one send with no sync-write."""
    rows = open(TURN_3_DEC).read().splitlines()
    first = next(index for index, row in enumerate(rows) if SYNC_WRITE_START in row)
    assert rows[first].split(',')[3].startswith(SYNC_WRITE_START)
    path = tmp_path / 'tap.csv'
    path.write_text('\n'.join(rows[:first] + rows[first + 1:]) + '\n')
    tap = tap_frames.read_tap(str(path))
    replies = plot_turn.send_replies(tap, 60.0)
    assert len(replies['none']) == 1
    assert len(replies['sync_write_ms']) == 30
    assert 'no sync-write before the next send: 1' in '\n'.join(
        plot_turn.report('tap.csv', tap, 60.0))


def test_a_tap_without_two_sends(tmp_path, capsys):
    """Check that a tap at rest and an empty tap give exit code 1 and say why."""
    empty = tmp_path / 'empty.csv'
    empty.write_text('')
    assert plot_turn.main([REST_3_DEC, str(empty)]) == 1
    assert capsys.readouterr().out.count('fewer than two send_angles') == 2


@pytest.mark.parametrize('value', ['nan', 'inf', '-inf', '0'])
def test_arguments_that_are_not_a_time_are_refused(value):
    """Check NaN, infinity and zero as the echo timeout and as the period."""
    for option in ('--echo-timeout-ms', '--nominal-ms'):
        with pytest.raises(SystemExit):
            plot_turn.main([TURN_3_DEC, option, value])


def test_the_png_is_written(tmp_path, capsys):
    """Check that the plot of both excerpts is a png file."""
    pytest.importorskip('matplotlib')
    for name, path in (('one', TURN_3_DEC), ('two', TURN_24_NOV)):
        png = tmp_path / f'{name}.png'
        assert plot_turn.main([path, '--png', str(png), '--title', 'test']) == 0
        assert png.read_bytes().startswith(b'\x89PNG')
    assert 'plot:' in capsys.readouterr().out
