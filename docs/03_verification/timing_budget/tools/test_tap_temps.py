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
#   Unit tests for tap_temps.py (#127), no ROS and no arm, on the recorded excerpts in data/.
#   Normal case: one second of sends of 3 Dec 2026 (31 polls, each one a reading) and one
#   second of the inactive driver (two get_servo_temps requests 1 s apart, both answered).
#   Failure path: a status frame with a corrupt checksum, a send without its sync-write, a
#   request whose reply is taken out of the tap. Edges: a request exactly 200 ms after a send
#   and just past it, a reply just before the 100 ms wait ends and exactly at its end, no
#   reading and no request at all, the intervals of one time and of none.
"""Unit tests of tap_temps.py."""

import os

import pytest
import tap_frames
import tap_temps

DATA = os.path.join(os.path.dirname(__file__), 'data')
TURN_3_DEC = os.path.join(DATA, 'tap_turn_2026-12-03.csv')
TURN_24_NOV = os.path.join(DATA, 'tap_turn_2026-11-24.csv')
REST_3_DEC = os.path.join(DATA, 'tap_rest_2026-12-03.csv')
TEMPS_REPLY = bytes.fromhex('fefe08e52a2a23282825fa')  # as the arm sent it on 3 Dec


def tap_of(frames, replies=()):
    """Return a Tap with the driver's frames (seconds, command) and whole replies at times."""
    atom = b''.join(TEMPS_REPLY for _ in replies)
    times = [at for at in replies for _ in TEMPS_REPLY]
    return tap_frames.Tap([(at, command, b'') for at, command in frames], atom, times, 0.0, 9.0)


def rewrite(tmp_path, source, change):
    """Write the rows of `source` after `change(rows)` and return the new tap's path."""
    path = tmp_path / 'tap.csv'
    path.write_text('\n'.join(change(open(source).read().splitlines())) + '\n')
    return str(path)


def test_every_poll_of_the_stream_is_a_reading():
    """Check 31 sends of 3 Dec: 31 readings, one per turn, none broken."""
    tap = tap_frames.read_tap(TURN_3_DEC)
    readings, broken = tap_temps.poll_readings(tap)
    assert (len(readings), broken) == (31, 0)
    intervals = tap_temps.intervals_ms(readings, tap_temps.STREAM_GAP_MS)
    assert sum(intervals) / len(intervals) == pytest.approx(33.4, abs=0.05)
    # The Atom closes a turn on its own 10 ms tick: 20, 30 or 40 ms between two readings,
    # and 53.7 ms once here, after the sync-write that ended 44.0 ms after its send.
    assert min(intervals) == pytest.approx(19.7, abs=0.05)
    assert max(intervals) == pytest.approx(53.7, abs=0.05)
    assert tap_temps.requests(tap) == {
        'at_rest': [], 'while_sending': [], 'reply_ms': [], 'unanswered': 0}


def test_the_requests_of_the_inactive_driver():
    """Check two get_servo_temps requests of 3 Dec at rest: 1 s apart, both answered."""
    tap = tap_frames.read_tap(REST_3_DEC)
    asked = tap_temps.requests(tap)
    assert len(asked['at_rest']) == 2
    assert asked['while_sending'] == []
    assert asked['unanswered'] == 0
    assert tap_temps.intervals_ms(asked['at_rest']) == [pytest.approx(1011.0, abs=0.05)]
    assert [round(ms, 1) for ms in asked['reply_ms']] == [6.4, 6.7]
    assert tap_temps.poll_readings(tap) == ([], 0)
    assert tap_temps.main([REST_3_DEC]) == 0


def test_a_request_between_sends_far_apart_is_at_rest():
    """Check the request of 24 Nov in the second without sends: at rest, answered."""
    asked = tap_temps.requests(tap_frames.read_tap(TURN_24_NOV))
    assert (len(asked['at_rest']), len(asked['while_sending'])) == (1, 0)
    assert asked['reply_ms'] == [pytest.approx(7.1, abs=0.05)]


def test_a_corrupt_status_frame_is_no_reading(tmp_path):
    """Check that one bad checksum in a poll takes that poll out of the readings."""
    def corrupt(rows):
        index = next(i for i, row in enumerate(rows) if 'ffff0611' in row.split(',')[3][:-12])
        fields = rows[index].split(',')
        at = fields[3].index('ffff0611') + 10  # the first byte after the error byte
        fields[3] = fields[3][:at] + ('00' if fields[3][at:at + 2] != '00' else '01') \
            + fields[3][at + 2:]
        return rows[:index] + [','.join(fields)] + rows[index + 1:]

    tap = tap_frames.read_tap(rewrite(tmp_path, TURN_3_DEC, corrupt))
    readings, broken = tap_temps.poll_readings(tap)
    assert (len(readings), broken) == (30, 1)


def test_a_send_without_its_sync_write_is_no_reading(tmp_path):
    """Check that a turn the Atom never closed gives no reading."""
    def drop(rows):
        index = next(i for i, row in enumerate(rows) if 'fffffe34832907' in row)
        return rows[:index] + rows[index + 1:]

    tap = tap_frames.read_tap(rewrite(tmp_path, TURN_3_DEC, drop))
    readings, broken = tap_temps.poll_readings(tap)
    assert (len(readings), broken) == (30, 1)


def test_a_request_without_its_reply(tmp_path):
    """Check that a reply taken out of the tap is one unanswered request."""
    def drop(rows):
        index = next(i for i, row in enumerate(rows) if 'fefe08e5' in row)
        return rows[:index] + rows[index + 1:]

    asked = tap_temps.requests(tap_frames.read_tap(rewrite(tmp_path, REST_3_DEC, drop)))
    assert asked['unanswered'] == 1
    assert len(asked['reply_ms']) == 1
    assert len(asked['at_rest']) == 2


def test_at_rest_starts_past_200_ms_after_a_send():
    """Check a request exactly 200 ms after a send (while sending) and just past it."""
    send, temps = tap_frames.SEND_ANGLES, tap_frames.GET_SERVO_TEMPS
    asked = tap_temps.requests(tap_of([(1.0, send), (1.2, temps), (2.0, send), (2.2001, temps)]))
    assert asked['while_sending'] == [1.2]
    assert asked['at_rest'] == [2.2001]
    assert asked['unanswered'] == 2


def test_a_reply_counts_before_the_wait_ends():
    """Check a reply just before the 100 ms wait ends (counted) and one exactly at its end."""
    temps = tap_frames.GET_SERVO_TEMPS
    on_time = tap_temps.requests(tap_of([(1.0, temps)], replies=[1.0999]))
    assert on_time['unanswered'] == 0
    assert on_time['reply_ms'] == [pytest.approx(99.9)]
    late = tap_temps.requests(tap_of([(1.0, temps)], replies=[1.0 + tap_temps.REPLY_WAIT_S]))
    assert late['unanswered'] == 1
    # A reply that comes after the next request is the next request's.
    two = tap_temps.requests(tap_of([(1.0, temps), (1.05, temps)], replies=[1.06]))
    assert two['unanswered'] == 1
    assert two['reply_ms'] == [pytest.approx(10.0)]


def test_intervals():
    """Check the intervals of no time, of one, and the cut at the longest."""
    assert tap_temps.intervals_ms([]) == []
    assert tap_temps.intervals_ms([1.0]) == []
    assert tap_temps.intervals_ms([1.0, 1.03, 2.0]) == [pytest.approx(30.0), pytest.approx(970.0)]
    assert tap_temps.intervals_ms([1.0, 1.03, 2.0], 200.0) == [pytest.approx(30.0)]


def test_main(tmp_path, capsys):
    """Check the exit codes: 0 with a reading, 1 with nothing to time, 2 without a tap."""
    assert tap_temps.main([TURN_3_DEC]) == 0
    assert 'readings from a poll' in capsys.readouterr().out
    empty = tmp_path / 'empty.csv'
    empty.write_text('')
    assert tap_temps.main([str(empty)]) == 1
    assert tap_temps.main([]) == 2
