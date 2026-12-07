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
#   Then, after the review of 3 Dec 2026: the echo timeout and the period are constants of
#   plot_turn.py now, so the edge moves the constant and the argument tests go; add a tap that
#   cannot be read and a tap whose sends are all more than 200 ms apart (nothing to draw).
#   Then, after the changes of the evening of 3 Dec 2026: a png that cannot be
#   drawn gives exit code 1 after the numbers.
#   Then, after the agents' review of the same evening: a png of an unknown format; two sends
#   exactly 200 ms apart (0.25 and 0.45 s, exact in floats) are left out; a tap with one send;
#   a lost ack is not the next send's; the report's lines.
"""Unit tests of plot_turn.py."""

import os
import pathlib

import plot_turn
import pytest
import tap_frames

DATA = os.path.join(os.path.dirname(__file__), 'data')
TURN_3_DEC = os.path.join(DATA, 'tap_turn_2026-12-03.csv')
TURN_24_NOV = os.path.join(DATA, 'tap_turn_2026-11-24.csv')
REST_3_DEC = os.path.join(DATA, 'tap_rest_2026-12-03.csv')
SYNC_WRITE_START = 'fffffe34832907'
SEND = 'fefe0f2200980034020f0c6dfdce025e1efa'


def test_a_second_of_the_stream_of_3_dec():
    """Check the period, the ack and the sync-write of 31 sends with nothing between them."""
    tap = tap_frames.read_tap(TURN_3_DEC)
    intervals = plot_turn.send_intervals(tap)
    assert len(intervals) == 30
    assert all(plain for _, _, plain in intervals)
    periods = [ms for _, ms, _ in intervals]
    assert sum(periods) / len(periods) == pytest.approx(33.4, abs=0.05)
    assert max(periods) == pytest.approx(45.2, abs=0.05)
    replies = plot_turn.send_replies(tap)
    assert len(replies['ack_ms']) == 31
    assert len(replies['sync_write_ms']) == 31
    assert max(replies['sync_write_ms']) == pytest.approx(44.0, abs=0.05)
    assert replies['none'] == []
    assert replies['late'] == []
    lines = plot_turn.report(TURN_3_DEC, tap)
    assert lines[1] == '  sends: 31, from 426.2 to 427.2 s of the tap'
    assert lines[5] == ('  intervals over 40 ms: 1 with nothing between, '
                        '0 with another request between')


def test_the_late_sync_write_of_24_nov():
    """Check the send whose sync-write came past the echo timeout, and the second without."""
    tap = tap_frames.read_tap(TURN_24_NOV)
    intervals = plot_turn.send_intervals(tap)
    assert len(intervals) == 8
    assert [round(ms) for _, ms, _ in intervals if ms >= plot_turn.STREAM_GAP_MS] == [1037]
    # The gripper read of then, with its get_angles, between two sends: about 72 ms.
    assert [round(ms, 1) for _, ms, plain in intervals
            if not plain and ms < plot_turn.STREAM_GAP_MS] == [72.7, 72.6]
    replies = plot_turn.send_replies(tap)
    assert replies['none'] == []
    assert len(replies['late']) == 1
    assert replies['late'][0][1] == pytest.approx(65.3, abs=0.05)
    lines = '\n'.join(plot_turn.report(TURN_24_NOV, tap))
    assert 'left out: 1 (1037 ms at 436.5 s)' in lines
    assert 'later than the echo timeout (60 ms): 1 (65.3 ms at 436.5 s)' in lines
    assert 'together 1 of 9' in lines


def test_the_echo_timeout_at_its_edge(monkeypatch):
    """Check that a sync-write exactly at the echo timeout is on time, just past it late."""
    tap = tap_frames.read_tap(TURN_24_NOV)
    exact = max(plot_turn.send_replies(tap)['sync_write_ms'])
    monkeypatch.setattr(plot_turn, 'ECHO_TIMEOUT_MS', exact)
    assert plot_turn.send_replies(tap)['late'] == []
    monkeypatch.setattr(plot_turn, 'ECHO_TIMEOUT_MS', exact - 0.001)
    assert len(plot_turn.send_replies(tap)['late']) == 1


def test_a_send_without_its_sync_write(tmp_path):
    """Check that a sync-write taken out of the tap is one send with no sync-write."""
    rows = pathlib.Path(TURN_3_DEC).read_text().splitlines()
    first = next(index for index, row in enumerate(rows) if SYNC_WRITE_START in row)
    assert rows[first].split(',')[3].startswith(SYNC_WRITE_START)
    path = tmp_path / 'tap.csv'
    path.write_text('\n'.join(rows[:first] + rows[first + 1:]) + '\n')
    tap = tap_frames.read_tap(str(path))
    replies = plot_turn.send_replies(tap)
    assert len(replies['none']) == 1
    assert len(replies['sync_write_ms']) == 30
    lines = '\n'.join(plot_turn.report('tap.csv', tap))
    assert 'no sync-write before the next send: 1' in lines
    assert 'together 1 of 31' in lines


def test_a_tap_without_two_sends(tmp_path, capsys):
    """Check that a tap at rest and an empty tap give exit code 1 and say why."""
    empty = tmp_path / 'empty.csv'
    empty.write_text('')
    assert plot_turn.main([REST_3_DEC, str(empty)]) == 1
    assert capsys.readouterr().out.count('fewer than two send_angles') == 2


def test_a_tap_with_one_send(tmp_path, capsys):
    """Check that one send gives exit code 1 and says why."""
    path = tmp_path / 'tap.csv'
    path.write_text(f'1.0,DRV,18,{SEND}\n')
    assert plot_turn.main([str(path)]) == 1
    assert 'fewer than two send_angles' in capsys.readouterr().out


def test_a_send_without_its_ack(tmp_path):
    """Check that the first ack taken out of the tap is not taken from the next send."""
    rows = pathlib.Path(TURN_3_DEC).read_text().splitlines()
    first = next(index for index, row in enumerate(rows) if row.endswith(',fefe032201fa'))
    path = tmp_path / 'tap.csv'
    path.write_text('\n'.join(rows[:first] + rows[first + 1:]) + '\n')
    assert len(plot_turn.send_replies(tap_frames.read_tap(str(path)))['ack_ms']) == 30


def test_a_tap_that_cannot_be_read(tmp_path, capsys):
    """Check that a missing file gives exit code 1, says why, and the next tap is still read."""
    assert plot_turn.main([str(tmp_path / 'missing.csv'), TURN_3_DEC]) == 1
    out = capsys.readouterr().out
    assert 'missing.csv: cannot read it' in out
    assert 'sends: 31' in out


def test_sends_all_far_apart_draw_nothing(tmp_path, capsys):
    """Check two sends exactly 200 ms apart: left out of the stream, so no png is drawn."""
    path = tmp_path / 'tap.csv'
    path.write_text(f'0.25,DRV,18,{SEND}\n0.45,DRV,18,{SEND}\n')
    png = tmp_path / 'turn.png'
    assert plot_turn.main([str(path), '--png', str(png)]) == 0
    out = capsys.readouterr().out
    assert 'left out: 1 (200 ms at 0.2 s)' in out
    assert 'plot: no interval in a stream to draw' in out
    assert not png.exists()


def test_a_png_that_cannot_be_drawn(tmp_path, capsys):
    """Check a png in a folder that does not exist and one of an unknown format: code 1."""
    for png in (tmp_path / 'missing' / 'turn.png', tmp_path / 'turn.pgn'):
        assert plot_turn.main([TURN_3_DEC, TURN_24_NOV, '--png', str(png)]) == 1
        out = capsys.readouterr().out
        assert 'plot: not drawn' in out
        assert out.count('sends:') == 2  # the next tap is still read


def test_the_png_is_written(tmp_path, capsys):
    """Check that the plot of both excerpts is a png file."""
    pytest.importorskip('matplotlib')
    for name, path in (('one', TURN_3_DEC), ('two', TURN_24_NOV)):
        png = tmp_path / f'{name}.png'
        assert plot_turn.main([path, '--png', str(png), '--title', 'test']) == 0
        assert png.read_bytes().startswith(b'\x89PNG')
    assert 'plot:' in capsys.readouterr().out
