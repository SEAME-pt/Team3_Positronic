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
#   #127: tap_temps.py, tap_tracking.py and plot_turn.py each read a tap of the serial link
#   written by proxy_tap.py ("seconds,DRV|ATOM,bytes,hex"). Put what they share in one module,
#   with no ROS import: read the csv (skip a row cut by Ctrl+C), split what the driver wrote
#   into frames with the time of each, keep the arm's bytes as one stream with the time of every
#   byte, find the Atom's sync-write after a send by the rule of write_sweep/tools/tap_turns.py
#   (good checksum, starts before the next send), decode the servo status frames of a poll
#   (checksum checked), and the nearest-rank percentile and one-line summary tap_turns.py uses,
#   so the numbers can be compared with the older ones.
"""Read a tap of the serial link written by proxy_tap.py (#127)."""

# TAP.csv has one row per chunk: "seconds,DRV|ATOM,bytes,hex". DRV is what the driver wrote to
# the arm, ATOM what the arm (its Atom board) sent back. The seconds count from the start of
# proxy_tap.py, on the Jetson's clock.

import argparse
import bisect
import csv
import dataclasses
import math
import statistics

HEADER = bytes.fromhex('fefe')
SEND_ANGLES = 0x22
GET_ANGLES = 0x20
STOP = 0x29
GET_SERVO_TEMPS = 0xE5
SYNC_WRITE = bytes.fromhex('fffffe34832907')
SYNC_WRITE_SIZE = 56  # the start (7), 6 servos x 8 bytes, the checksum (1)
STATUS_SIZE = 21  # ff ff, id, 0x11, error, 15 bytes of registers from 56, the checksum
STATUS_LENGTH = 0x11
POSITION_AT = 5  # offset of the position (2 bytes, low first) in a status frame
TEMPERATURE_AT = 12  # offset of the temperature, degC
ARM_SERVOS = (1, 2, 3, 4, 5, 6)


@dataclasses.dataclass
class Tap:
    """One tap: the driver's frames, and the arm's bytes with the time of each."""

    frames: list  # (seconds, command byte, frame) of everything the driver wrote, in order
    atom: bytes
    atom_times: list
    start: float  # seconds of the first and of the last row
    end: float

    def times(self, command):
        """Return the seconds of every frame of the driver with this command byte."""
        return [at for at, byte, _ in self.frames if byte == command]

    def atom_between(self, after, before):
        """Return the offsets in `atom` of the bytes that came from `after` to `before`."""
        return (bisect.bisect_left(self.atom_times, after),
                bisect.bisect_left(self.atom_times, before))


def split_frames(data, times):
    """
    Return (seconds, command byte, frame) of every frame in the driver's bytes.

    A frame is fe fe, a length, the command, the data and fa: the length counts what follows
    it. Bytes that do not start a frame, and a frame cut at the end, are skipped.
    """
    frames = []
    start = data.find(HEADER)
    while 0 <= start and start + 3 < len(data):
        size = 3 + data[start + 2]
        if start + size > len(data):
            break
        frames.append((times[start], data[start + 3], data[start:start + size]))
        start = data.find(HEADER, start + size)
    return frames


def read_tap(path):
    """Return the Tap of a csv written by proxy_tap.py. A row that is not whole is skipped."""
    driver = bytearray()
    driver_times = []
    atom = bytearray()
    atom_times = []
    seen = []
    with open(path, newline='', encoding='utf-8') as tap:
        for row in csv.reader(tap):
            if len(row) != 4 or row[1] not in ('DRV', 'ATOM'):
                continue
            try:
                at = float(row[0])
                data = bytes.fromhex(row[3])
                count = int(row[2])
            except ValueError:
                continue
            if len(data) != count:
                continue  # the last row, cut by Ctrl+C on proxy_tap.py
            seen.append(at)
            if row[1] == 'ATOM':
                atom += data
                atom_times += [at] * len(data)
            else:
                driver += data
                driver_times += [at] * len(data)
    start, end = (seen[0], seen[-1]) if seen else (0.0, 0.0)
    return Tap(split_frames(bytes(driver), driver_times), bytes(atom), atom_times, start, end)


def find_all(data, pattern, start=0, stop=None):
    """Return every offset of `pattern` in `data[start:stop]`."""
    stop = len(data) if stop is None else stop
    found = []
    at = data.find(pattern, start, stop)
    while at >= 0:
        found.append(at)
        at = data.find(pattern, at + 1, stop)
    return found


def checksum_ok(frame):
    """Return whether a servo-bus frame ends with ~sum of its bytes from the id on."""
    return (~sum(frame[2:-1])) & 0xFF == frame[-1]


def sync_write_at(tap, after, before):
    """
    Return the offset in `atom` of the first good sync-write from `after` to `before`, or None.

    The rule of tap_turns.py: `after` is a send_angles and `before` the next one, so a
    sync-write that comes after the next send is not counted for this one.
    """
    start, stop = tap.atom_between(after, before)
    for at in find_all(tap.atom, SYNC_WRITE, start, stop):
        if at + SYNC_WRITE_SIZE <= len(tap.atom) and checksum_ok(
                tap.atom[at:at + SYNC_WRITE_SIZE]):
            return at
    return None


def sync_write_end(tap, after, before):
    """Return the seconds of the last byte of the sync-write of `sync_write_at`, or None."""
    at = sync_write_at(tap, after, before)
    return None if at is None else tap.atom_times[at + SYNC_WRITE_SIZE - 1]


def status_frames(tap, start, stop):
    """
    Return {servo id: (seconds, position in steps, degC)} of the good status frames.

    Only the frames that lie whole in `atom[start:stop]` (offsets) and pass the checksum; the
    first one of each servo. The seconds are those of the frame's last byte.
    """
    found = {}
    for at in find_all(tap.atom, b'\xff\xff', start, stop):
        frame = tap.atom[at:min(at + STATUS_SIZE, stop)]
        if len(frame) < STATUS_SIZE or frame[3] != STATUS_LENGTH or frame[2] in found:
            continue
        if checksum_ok(frame):
            position = frame[POSITION_AT] | frame[POSITION_AT + 1] << 8
            found[frame[2]] = (tap.atom_times[at + STATUS_SIZE - 1], position,
                               frame[TEMPERATURE_AT])
    return found


def positive_number(text):
    """Return `text` as a float, for argparse: finite and above zero, or an error."""
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError(f'{text!r} is not a finite number above zero')
    return value


def percentile(values, percent):
    """Return the percentile of non-empty `values`, the nearest rank, as tap_turns.py."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(round(percent / 100 * (len(ordered) - 1))))]


def summary(values):
    """Return one line for a list of ms values: n, mean, p50, p99, min and max."""
    if not values:
        return 'none'
    return (f'n={len(values)} mean {statistics.fmean(values):.1f} '
            f'p50 {percentile(values, 50):.1f} p99 {percentile(values, 99):.1f} '
            f'min {min(values):.1f} max {max(values):.1f}')
