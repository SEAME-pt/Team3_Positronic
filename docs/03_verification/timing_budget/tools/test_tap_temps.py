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
#   Then, after the review of 3 Dec 2026: the readings come per stream of sends, so a poll lost
#   while sends go on is a long interval in its stream, and a pause in the sends starts a new
#   stream; 'unanswered' lists the requests; a tap that cannot be read gives exit code 1.
#   Then, after the changes of the evening of 3 Dec 2026: an interval at rest is taken
#   only between two requests with no send between them.
#   Then, after the agents' review of the same evening: a sync-write later than the echo
#   timeout is no reading, and one exactly at it is; sends exactly 200 ms apart (0.25 and 0.45
#   s, exact in floats) are two streams, as in plot_turn.py; a reply needs its fa, and one cut
#   by the end of the tap or ending exactly when the wait ends is no reply; a request while
#   sending starts no interval at rest; the counts of the report.
"""Unit tests of tap_temps.py."""

import os
import pathlib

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
    path.write_text('\n'.join(change(pathlib.Path(source).read_text().splitlines())) + '\n')
    return str(path)


def test_every_poll_of_the_stream_is_a_reading():
    """Check 31 sends of 3 Dec: 31 readings, one per turn, none broken."""
    tap = tap_frames.read_tap(TURN_3_DEC)
    streams, broken = tap_temps.poll_readings(tap)
    assert ([len(stream) for stream in streams], broken) == ([31], 0)
    intervals = tap_temps.intervals_ms(streams[0])
    assert sum(intervals) / len(intervals) == pytest.approx(33.4, abs=0.05)
    # The Atom closes a turn on its own 10 ms tick: 20, 30 or 40 ms between two readings,
    # and 53.7 ms once here, after the sync-write that ended 44.0 ms after its send.
    assert min(intervals) == pytest.approx(19.7, abs=0.05)
    assert max(intervals) == pytest.approx(53.7, abs=0.05)
    assert tap_temps.requests(tap) == {
        'at_rest': [], 'while_sending': [], 'rest_ms': [], 'reply_ms': [], 'unanswered': []}


def test_a_late_sync_write_is_no_reading(monkeypatch):
    """Check the sync-write of 24 Nov 65.3 ms after its send: no reading; at the timeout, one."""
    tap = tap_frames.read_tap(TURN_24_NOV)
    streams, broken = tap_temps.poll_readings(tap)
    assert (sum(map(len, streams)), broken) == (8, 1)
    sent, before = tap.times(tap_frames.SEND_ANGLES)[3:5]
    end = tap.end_of(tap_frames.sync_write_at(tap, sent, before), tap_frames.SYNC_WRITE_SIZE)
    monkeypatch.setattr(tap_frames, 'ECHO_TIMEOUT_S', end - sent)
    assert tap_temps.poll_readings(tap)[1] == 0


def test_sends_exactly_the_stream_gap_apart_are_two_streams(monkeypatch):
    """Check the longest interval of 3 Dec as the gap (two streams) and 1 ns over it (one)."""
    tap = tap_frames.read_tap(TURN_3_DEC)
    sends = tap.times(tap_frames.SEND_ANGLES)
    gap = max(two - one for one, two in zip(sends, sends[1:]))
    monkeypatch.setattr(tap_frames, 'STREAM_GAP_S', gap)
    assert len(tap_temps.poll_readings(tap)[0]) == 2
    monkeypatch.setattr(tap_frames, 'STREAM_GAP_S', gap + 1e-9)
    assert len(tap_temps.poll_readings(tap)[0]) == 1


def test_the_requests_of_the_inactive_driver():
    """Check two get_servo_temps requests of 3 Dec at rest: 1 s apart, both answered."""
    tap = tap_frames.read_tap(REST_3_DEC)
    asked = tap_temps.requests(tap)
    assert len(asked['at_rest']) == 2
    assert asked['while_sending'] == []
    assert asked['unanswered'] == []
    assert asked['rest_ms'] == [pytest.approx(1011.0, abs=0.05)]
    assert [round(ms, 1) for ms in asked['reply_ms']] == [6.4, 6.7]
    assert tap_temps.poll_readings(tap) == ([], 0)
    assert tap_temps.main([REST_3_DEC]) == 0


def test_a_send_between_two_requests_at_rest_is_no_interval(tmp_path):
    """Check the two requests of 3 Dec with a send halfway: both at rest, no interval."""
    first, second = tap_temps.requests(tap_frames.read_tap(REST_3_DEC))['at_rest']
    send = f'{(first + second) / 2:.6f},DRV,18,fefe0f2202700034020f08f5fdce02811efa'
    path = rewrite(tmp_path, REST_3_DEC, lambda rows: sorted(
        rows + [send], key=lambda row: float(row.split(',')[0])))
    asked = tap_temps.requests(tap_frames.read_tap(path))
    assert asked['at_rest'] == [first, second]
    assert asked['rest_ms'] == []


def test_a_request_between_sends_far_apart_is_at_rest():
    """Check the request of 24 Nov in the second without sends: at rest, answered."""
    tap = tap_frames.read_tap(TURN_24_NOV)
    asked = tap_temps.requests(tap)
    assert (len(asked['at_rest']), len(asked['while_sending'])) == (1, 0)
    assert asked['reply_ms'] == [pytest.approx(7.1, abs=0.05)]
    lines, found = tap_temps.report(TURN_24_NOV, tap)
    assert found
    assert lines[1].endswith(': 8, sends without one: 1')
    assert lines[3] == ('  get_servo_temps requests: 1, 1 at rest, 0 while sending, '
                        '0 with no reply in 100 ms')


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
    streams, broken = tap_temps.poll_readings(tap)
    assert (sum(map(len, streams)), broken) == (30, 1)


def test_a_send_without_its_sync_write_is_no_reading(tmp_path):
    """Check that a turn the Atom never closed gives no reading."""
    def drop(rows):
        index = next(i for i, row in enumerate(rows) if 'fffffe34832907' in row)
        return rows[:index] + rows[index + 1:]

    tap = tap_frames.read_tap(rewrite(tmp_path, TURN_3_DEC, drop))
    streams, broken = tap_temps.poll_readings(tap)
    assert (sum(map(len, streams)), broken) == (30, 1)


def test_a_request_without_its_reply(tmp_path):
    """Check that a reply taken out of the tap is one unanswered request."""
    def drop(rows):
        index = next(i for i, row in enumerate(rows) if 'fefe08e5' in row)
        return rows[:index] + rows[index + 1:]

    asked = tap_temps.requests(tap_frames.read_tap(rewrite(tmp_path, REST_3_DEC, drop)))
    assert len(asked['unanswered']) == 1
    assert len(asked['reply_ms']) == 1
    assert len(asked['at_rest']) == 2


def test_at_rest_starts_past_200_ms_after_a_send():
    """Check a request exactly 200 ms after a send (while sending) and just past it."""
    send, temps = tap_frames.SEND_ANGLES, tap_frames.GET_SERVO_TEMPS
    assert 0.45 - 0.25 == tap_frames.STREAM_GAP_S  # exact in floats, unlike 1.2 - 1.0
    asked = tap_temps.requests(tap_of([(0.25, send), (0.45, temps), (2.0, send), (2.2001, temps)]))
    assert asked['while_sending'] == [0.45]
    assert asked['at_rest'] == [2.2001]
    assert asked['unanswered'] == [0.45, 2.2001]


def test_a_request_while_sending_starts_no_interval_at_rest():
    """Check a request 100 ms after a send, then one at rest: no interval at rest."""
    send, temps = tap_frames.SEND_ANGLES, tap_frames.GET_SERVO_TEMPS
    asked = tap_temps.requests(tap_of([(1.0, send), (1.1, temps), (1.5, temps)]))
    assert (asked['while_sending'], asked['at_rest'], asked['rest_ms']) == ([1.1], [1.5], [])


def test_a_reply_counts_before_the_wait_ends():
    """Check a reply just before the 100 ms wait ends (counted) and one exactly at its end."""
    temps = tap_frames.GET_SERVO_TEMPS
    on_time = tap_temps.requests(tap_of([(1.0, temps)], replies=[1.0999]))
    assert on_time['unanswered'] == []
    assert on_time['reply_ms'] == [pytest.approx(99.9)]
    late = tap_temps.requests(tap_of([(1.0, temps)], replies=[1.0 + tap_temps.REPLY_WAIT_S]))
    assert late['unanswered'] == [1.0]
    # A reply that comes after the next request is the next request's.
    two = tap_temps.requests(tap_of([(1.0, temps), (1.05, temps)], replies=[1.06]))
    assert two['unanswered'] == [1.0]
    assert two['reply_ms'] == [pytest.approx(10.0)]


def test_a_reply_needs_its_fa_and_its_end_before_the_wait_ends():
    """Check a reply ending exactly as the wait ends, one without its fa, and one cut."""
    temps = [(1.0, tap_frames.GET_SERVO_TEMPS, b'')]
    at_the_end = tap_frames.Tap(temps, TEMPS_REPLY, [1.05] * 10 + [1.1], 0.0, 9.0)
    no_fa = tap_frames.Tap(temps, TEMPS_REPLY[:-1] + b'\x00', [1.05] * 11, 0.0, 9.0)
    cut = tap_frames.Tap(temps, TEMPS_REPLY[:7], [1.05] * 7, 0.0, 9.0)
    for tap in (at_the_end, no_fa, cut):
        assert tap_temps.requests(tap)['unanswered'] == [1.0]
    whole = tap_frames.Tap(temps, TEMPS_REPLY, [1.05] * 11, 0.0, 9.0)
    assert tap_temps.requests(whole)['reply_ms'] == [pytest.approx(50.0)]


def test_intervals():
    """Check the intervals of no time, of one, and of three."""
    assert tap_temps.intervals_ms([]) == []
    assert tap_temps.intervals_ms([1.0]) == []
    assert tap_temps.intervals_ms([1.0, 1.03, 2.0]) == [pytest.approx(30.0), pytest.approx(970.0)]


def test_polls_lost_while_sends_go_on_stay_in_the_stream(tmp_path):
    """Check seven turns without their sync-write: one stream, and the long interval counted."""
    def drop(rows):
        found = [i for i, row in enumerate(rows) if 'fffffe34832907' in row][10:17]
        return [row for i, row in enumerate(rows) if i not in found]

    streams, broken = tap_temps.poll_readings(tap_frames.read_tap(
        rewrite(tmp_path, TURN_3_DEC, drop)))
    assert ([len(stream) for stream in streams], broken) == ([24], 7)
    assert max(tap_temps.intervals_ms(streams[0])) > tap_frames.STREAM_GAP_S * 1000


def test_a_pause_in_the_sends_starts_a_new_stream(tmp_path):
    """Check sends 1 s apart halfway, between two turns: two streams, the pause in none."""
    def pause(rows):
        fields = [row.split(',') for row in rows]
        split = min(float(f[0]) for f in fields if f[1] == 'DRV' and float(f[0]) >= 426.7)
        return [','.join([f'{float(f[0]) + (1.0 if float(f[0]) >= split else 0):.6f}'] + f[1:])
                for f in fields]

    streams, broken = tap_temps.poll_readings(tap_frames.read_tap(
        rewrite(tmp_path, TURN_3_DEC, pause)))
    assert ([len(stream) for stream in streams], broken) == ([16, 15], 0)
    assert all(ms < tap_frames.STREAM_GAP_S * 1000
               for stream in streams for ms in tap_temps.intervals_ms(stream))


def test_main(tmp_path, capsys):
    """Check the exit codes: 0 with a reading, 1 with nothing or no file, 2 without a tap."""
    assert tap_temps.main([TURN_3_DEC]) == 0
    assert 'readings from a poll' in capsys.readouterr().out
    empty = tmp_path / 'empty.csv'
    empty.write_text('')
    assert tap_temps.main([str(empty)]) == 1
    assert tap_temps.main([str(tmp_path / 'missing.csv')]) == 1
    assert 'missing.csv: cannot read it' in capsys.readouterr().out
    with pytest.raises(SystemExit) as no_tap:
        tap_temps.main([])
    assert no_tap.value.code == 2
