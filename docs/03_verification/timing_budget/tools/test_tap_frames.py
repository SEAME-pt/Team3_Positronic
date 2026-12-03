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
#   Unit tests for tap_frames.py (#127), no ROS and no arm: on the recorded excerpts in data/
#   (taps of 24 Nov and 3 Dec 2026) and on rows built in the test. The reader: the recorded
#   excerpt, an empty file, a last row cut by Ctrl+C, a row with bad hex. The frame splitter:
#   two frames in one chunk, bytes before the first frame, a frame cut at the end, a length byte
#   larger than what is left. The sync-write rule: a good one, a bad checksum, one that comes
#   after the next send. The status frames: a bad checksum and a frame cut by the end of the
#   slice are left out. The percentile at its edges, the summary of nothing, and the argparse
#   type that refuses NaN, infinity, zero and negative numbers.
#   Then, after the review of 3 Dec 2026: the argparse type is gone; a driver frame not closed
#   by fa is skipped and so is a length byte that is too large, without hiding the frames
#   after them; a status frame needs the driver's plausible voltage (40 to 130) and
#   temperature (1 to 99), each tested at both edges; the summary ends with the sd.
#   Then, after the changes of the evening of 3 Dec 2026: a binary file raises
#   OSError, a row that is not utf-8 is skipped.
#   Then, after the agents' review of the same evening: a time that is not a number is
#   skipped; a status frame needs a position within one turn (4095 and 4096) and the last
#   good frame of a servo wins, also after a byte ff; a sync-write split over two chunks ends
#   at its last byte, and a cut one is no sync-write even when its last byte passes the
#   checksum; the frame splitter resyncs on a stray fe; the summary of two values.
"""Unit tests of tap_frames.py."""

import errno
import os

import pytest
import tap_frames

DATA = os.path.join(os.path.dirname(__file__), 'data')
TURN_3_DEC = os.path.join(DATA, 'tap_turn_2026-12-03.csv')
SEND = 'fefe0f2200980034020f0c6dfdce025e1efa'
SYNC_WRITE = ('fffffe348329070132f30700002c010232fa070000fe0103323b0800002c0104328f0600002c'
              '0105323f0800005b010632bb0700003501e5')
STATUS_1 = 'ffff011100f30700000000792a000000f307000056'
STATUS_2 = 'ffff021100fa0700000000792a000000fa07000047'
GET_ANGLES = 0x20


def status_1(voltage, celsius, position=0x07F3):
    """Return the status frame of servo 1 with these values, its checksum fixed."""
    frame = bytearray.fromhex(STATUS_1)
    frame[tap_frames.VOLTAGE_AT], frame[tap_frames.TEMPERATURE_AT] = voltage, celsius
    frame[tap_frames.POSITION_AT:tap_frames.POSITION_AT + 2] = position.to_bytes(2, 'little')
    frame[-1] = ~sum(frame[2:-1]) & 0xFF
    return frame.hex()


def write_tap(tmp_path, rows):
    """Write rows of (seconds, DRV or ATOM, hex) as a tap and return its path."""
    path = tmp_path / 'tap.csv'
    path.write_text(''.join(f'{at:.6f},{who},{len(data) // 2},{data}\n'
                            for at, who, data in rows))
    return str(path)


def test_reads_the_recorded_excerpt():
    """Check the frames, the bytes and the span of one second of the tap of 3 Dec."""
    tap = tap_frames.read_tap(TURN_3_DEC)
    assert len(tap.times(tap_frames.SEND_ANGLES)) == 31
    assert all(command == tap_frames.SEND_ANGLES for _, command, _ in tap.frames)
    assert all(len(frame) == 18 for _, _, frame in tap.frames)
    assert len(tap.atom) == len(tap.atom_times)
    assert tap.atom_times == sorted(tap.atom_times)
    assert tap.start == pytest.approx(426.192425)
    assert 427.0 < tap.end < 427.22


def test_an_empty_file_is_an_empty_tap(tmp_path):
    """Check that a tap with no row has no frame, no byte and a span of zero."""
    tap = tap_frames.read_tap(write_tap(tmp_path, []))
    assert tap.frames == []
    assert tap.atom == b''
    assert (tap.start, tap.end) == (0.0, 0.0)


def test_rows_that_are_not_whole_are_skipped(tmp_path):
    """Check a row cut by Ctrl+C, bad hex, a bad or endless time, an unknown side: skipped."""
    path = write_tap(tmp_path, [(1.0, 'DRV', SEND), (1.002, 'ATOM', 'fefe032201fa')])
    with open(path, 'a') as tap:
        tap.write('1.5,ATOM,20,ffff0111\n')  # 20 bytes announced, 4 written
        tap.write('1.6,ATOM,2,zzzz\n')
        tap.write('soon,DRV,5,fefe0220fa\n')
        for at in ('nan', 'inf', '-inf', '1e309'):
            tap.write(f'{at},ATOM,6,fefe032201fa\n')
        tap.write('1.7,ARM,5,fefe0220fa\n')
        tap.write('1.8,DRV,5')
    tap = tap_frames.read_tap(path)
    assert [(at, command) for at, command, _ in tap.frames] == [(1.0, tap_frames.SEND_ANGLES)]
    assert tap.atom == bytes.fromhex('fefe032201fa')
    assert tap.end == 1.002


def test_a_row_that_is_not_utf8_is_skipped(tmp_path):
    """Check that bytes that are not utf-8 skip their row and leave the others."""
    path = write_tap(tmp_path, [(1.0, 'DRV', SEND)])
    with open(path, 'ab') as tap:
        tap.write(b'1.1,ATOM,2,\xff\xfe\n1.2,ATOM,6,fefe032201fa\n')
    tap = tap_frames.read_tap(path)
    assert tap.atom == bytes.fromhex('fefe032201fa')
    assert tap.atom_times == [1.2] * 6


def test_a_binary_file_is_not_a_csv(tmp_path):
    """Check that a field longer than csv allows raises OSError, as a file not found does."""
    binary = tmp_path / 'tap.bin'
    binary.write_bytes(b'\x00' * 200_000)
    with pytest.raises(OSError) as raised:
        tap_frames.read_tap(str(binary))
    assert raised.value.errno == errno.EINVAL
    assert str(raised.value.strerror).startswith('not a csv')


def test_split_frames():
    """Check two frames in one chunk, bytes before the first, and a frame cut at the end."""
    data = bytes.fromhex('00ff' + 'fefe0220fa' + 'fefe02e5fa' + 'fefe0f2200')
    frames = tap_frames.split_frames(data, [float(index) for index in range(len(data))])
    assert [(at, command, frame.hex()) for at, command, frame in frames] == [
        (2.0, GET_ANGLES, 'fefe0220fa'),
        (7.0, tap_frames.GET_SERVO_TEMPS, 'fefe02e5fa'),
    ]
    assert tap_frames.split_frames(b'', []) == []
    # A length byte that asks for more than what is left: nothing, and no error.
    assert tap_frames.split_frames(bytes.fromhex('fefeff22'), [0.0] * 4) == []


def test_split_frames_goes_on_from_the_byte_after_fe():
    """Check fe fe inside a whole frame (one frame) and a stray fe before a header (found)."""
    def split(text):
        data = bytes.fromhex(text)
        return [frame.hex() for _, _, frame in tap_frames.split_frames(data, [0.0] * len(data))]

    assert split('fefe0622fefe0220fa') == ['fefe0622fefe0220fa']
    assert split('fefefe0220fa') == ['fefe0220fa']


def test_split_frames_skips_a_frame_not_closed_by_fa():
    """Check a frame whose last byte is not fa, and a length too large, hide no later frame."""
    data = bytes.fromhex('fefe0220fb' + 'fefe0220fa' + 'fefe0922' + 'fefe02e5fa')
    frames = tap_frames.split_frames(data, [float(index) for index in range(len(data))])
    assert [(at, frame.hex()) for at, _, frame in frames] == [
        (5.0, 'fefe0220fa'), (14.0, 'fefe02e5fa')]


def test_sync_write_needs_a_good_checksum_and_its_own_turn(tmp_path):
    """Check the sync-write of a send: found, not with a bad checksum, not after the next."""
    good = write_tap(tmp_path, [(1.0, 'DRV', SEND), (1.018, 'ATOM', SYNC_WRITE)])
    tap = tap_frames.read_tap(good)
    at = tap_frames.sync_write_at(tap, 1.0, float('inf'))
    assert at == 0
    assert tap.end_of(at, tap_frames.SYNC_WRITE_SIZE) == 1.018
    assert tap_frames.sync_write_at(tap, 1.0, 1.018) is None  # it starts at the next send
    assert tap_frames.sync_write_at(tap, 1.019, float('inf')) is None
    bad = write_tap(tmp_path, [(1.0, 'DRV', SEND), (1.018, 'ATOM', SYNC_WRITE[:-2] + 'e4')])
    assert tap_frames.sync_write_at(tap_frames.read_tap(bad), 1.0, float('inf')) is None
    cut = write_tap(tmp_path, [(1.0, 'DRV', SEND), (1.018, 'ATOM', SYNC_WRITE[:-4])])
    assert tap_frames.sync_write_at(tap_frames.read_tap(cut), 1.0, float('inf')) is None


def test_a_sync_write_split_over_two_chunks_or_cut(tmp_path):
    """Check that a sync-write ends at its last byte, and a cut one is none, sum or not."""
    split = write_tap(tmp_path, [(1.0, 'DRV', SEND), (1.018, 'ATOM', SYNC_WRITE[:-2]),
                                 (1.019, 'ATOM', SYNC_WRITE[-2:])])
    tap = tap_frames.read_tap(split)
    at = tap_frames.sync_write_at(tap, 1.0, float('inf'))
    assert tap.end_of(at, tap_frames.SYNC_WRITE_SIZE) == 1.019
    cut = bytearray.fromhex(SYNC_WRITE[:-4])
    cut[-1] = ~sum(cut[2:-1]) & 0xFF  # its last byte passes the checksum of what is there
    tap = tap_frames.read_tap(write_tap(tmp_path, [(1.0, 'DRV', SEND),
                                                   (1.018, 'ATOM', cut.hex())]))
    assert tap_frames.sync_write_at(tap, 1.0, float('inf')) is None


def test_status_frames_keep_only_whole_good_frames(tmp_path):
    """Check position and temperature, and that a bad or cut frame is left out."""
    bad_2 = STATUS_2[:-2] + '48'
    tap = tap_frames.read_tap(write_tap(tmp_path, [
        (1.0, 'ATOM', 'ffff01'), (1.001, 'ATOM', STATUS_1[6:]), (1.002, 'ATOM', bad_2)]))
    assert tap_frames.status_frames(tap, 0, len(tap.atom)) == {1: (1.001, 0x07f3, 0x2a)}
    assert tap_frames.status_frames(tap, 0, 20) == {}  # servo 1's frame ends at byte 21
    assert tap_frames.checksum_ok(bytes.fromhex(STATUS_2))
    assert not tap_frames.checksum_ok(bytes.fromhex(bad_2))


@pytest.mark.parametrize('voltage, celsius, kept', [
    (40, 42, True), (130, 42, True), (39, 42, False), (131, 42, False),
    (121, 1, True), (121, 99, True), (121, 0, False), (121, 100, False)])
def test_status_frames_need_a_plausible_voltage_and_temperature(
        tmp_path, voltage, celsius, kept):
    """Check the edges of the driver's frame_plausible(), on a frame with a good checksum."""
    frame = status_1(voltage, celsius)
    tap = tap_frames.read_tap(write_tap(tmp_path, [(1.0, 'ATOM', frame)]))
    assert tap_frames.checksum_ok(bytes.fromhex(frame))
    assert (1 in tap_frames.status_frames(tap, 0, len(tap.atom))) == kept


def test_the_last_good_frame_of_a_servo_wins(tmp_path):
    """Check two frames of servo 1, the second after a byte ff: the second one is kept."""
    tap = tap_frames.read_tap(write_tap(tmp_path, [
        (1.0, 'ATOM', status_1(121, 43)), (1.1, 'ATOM', 'ff' + STATUS_1)]))
    assert tap_frames.status_frames(tap, 0, len(tap.atom)) == {1: (1.1, 0x07f3, 42)}


@pytest.mark.parametrize('position, kept', [(0, True), (4095, True), (4096, False)])
def test_status_frames_need_a_position_within_one_turn(tmp_path, position, kept):
    """Check the edge of the driver's decode: 4095 steps is a position, 4096 is not."""
    tap = tap_frames.read_tap(write_tap(tmp_path, [(1.0, 'ATOM', status_1(121, 42, position))]))
    assert (1 in tap_frames.status_frames(tap, 0, len(tap.atom))) == kept


def test_percentile_is_the_nearest_rank_of_tap_turns():
    """Check the edges: one value, the ends, and the rank tap_turns.py takes."""
    assert tap_frames.percentile([7.0], 99) == 7.0
    assert tap_frames.percentile([3.0, 1.0, 2.0], 0) == 1.0
    assert tap_frames.percentile([3.0, 1.0, 2.0], 100) == 3.0
    values = [float(value) for value in range(1, 101)]
    assert tap_frames.percentile(values, 50) == 51.0  # round(0.5 * 99) = 50, the 51st value
    assert tap_frames.percentile(values, 99) == 99.0


def test_summary():
    """Check the line of an empty list, of one value (no sd) and of three."""
    assert tap_frames.summary([]) == 'none'
    assert tap_frames.summary([4.0]) == 'n=1 mean 4.0 p50 4.0 p99 4.0 min 4.0 max 4.0'
    assert tap_frames.summary([1.0, 3.0]).endswith(' max 3.0 sd 1.41')
    assert tap_frames.summary([1.0, 2.0, 6.0]) == (
        'n=3 mean 3.0 p50 2.0 p99 6.0 min 1.0 max 6.0 sd 2.65')
