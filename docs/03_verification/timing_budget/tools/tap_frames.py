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
"""Read a tap of the serial link written by proxy_tap.py (#127)."""

# TAP.csv has one row per chunk: "seconds,DRV|ATOM,bytes,hex". DRV is what the driver wrote to
# the arm, ATOM what the arm (its Atom board) sent back. The seconds count from the start of
# proxy_tap.py, on the Jetson's clock. The sync-write rule, the stream gap, the percentile and
# the summary line are those of write_sweep/tools/tap_turns.py, so the numbers compare with the
# older ones.

import bisect
import csv
import dataclasses
import errno
import math
import statistics

HEADER = bytes.fromhex('fefe')
FOOTER = 0xFA
SEND_ANGLES = 0x22
STOP = 0x29
GET_SERVO_TEMPS = 0xE5
SYNC_WRITE = bytes.fromhex('fffffe34832907')
SYNC_WRITE_SIZE = 56  # the start (7), 6 servos x 8 bytes, the checksum (1)
STATUS_SIZE = 21  # ff ff, id, 0x11, error, 15 bytes of registers from 56, the checksum
STATUS_LENGTH = 0x11
POSITION_AT = 5  # offset of the position (2 bytes, low first) in a status frame
MAX_POSITION = 4095  # one turn: the driver's decode rejects a frame past it
VOLTAGE_AT = 11  # offset of the voltage, in 0.1 V
TEMPERATURE_AT = 12  # offset of the temperature, degC
PLAUSIBLE_VOLTAGE = range(40, 131)  # the driver's frame_plausible(): 4.0 to 13.0 V
PLAUSIBLE_CELSIUS = range(1, 100)  # and its plausible_celsius(): 1 to 99 degC
ARM_SERVOS = (1, 2, 3, 4, 5, 6)
STREAM_GAP_S = 0.2  # two sends this far apart or further are not one stream of sends
ECHO_TIMEOUT_S = 0.06  # the driver's echo_timeout_ms: a later sync-write, it waits no more


@dataclasses.dataclass
class Tap:
    """One tap: the driver's frames, and the arm's bytes with the time of each."""

    frames: list[tuple[float, int, bytes]]  # (seconds, command byte, frame), in order
    atom: bytes
    atom_times: list[float]
    start: float  # seconds of the first and of the last row
    end: float

    def times(self, command):
        """Return the seconds of every frame of the driver with this command byte."""
        return [at for at, byte, _ in self.frames if byte == command]

    def atom_between(self, after, before):
        """Return the offsets in `atom` of the bytes that came from `after` to `before`."""
        return (bisect.bisect_left(self.atom_times, after),
                bisect.bisect_left(self.atom_times, before))

    def end_of(self, at, size):
        """Return the seconds of the last byte of the `size` bytes at offset `at` in `atom`."""
        return self.atom_times[at + size - 1]


def split_frames(data, times):
    """
    Return (seconds, command byte, frame) of every frame in the driver's bytes.

    A frame is fe fe, a length, the command, the data and fa: the length counts what follows
    it. Bytes that do not start a frame are skipped, and so is a frame cut at the end or not
    closed by fa: the search goes on from the byte after its fe fe.
    """
    frames = []
    start = data.find(HEADER)
    while 0 <= start < len(data) - 3:
        end = start + 3 + data[start + 2]
        if end <= len(data) and data[end - 1] == FOOTER:
            frames.append((times[start], data[start + 3], data[start:end]))
            start = data.find(HEADER, end)
        else:
            start = data.find(HEADER, start + 1)
    return frames


def read_tap(path):
    """
    Return the Tap of a csv written by proxy_tap.py. A row that is not whole is skipped.

    Raise OSError when the file cannot be opened or is not a csv. Bytes that are not utf-8
    do not raise: their row is skipped as any other row that is not whole.
    """
    driver = bytearray()
    driver_times: list[float] = []
    atom = bytearray()
    atom_times: list[float] = []
    seen = []
    try:
        with open(path, newline='', encoding='utf-8', errors='replace') as tap:
            for row in csv.reader(tap):
                if len(row) != 4 or row[1] not in ('DRV', 'ATOM'):
                    continue
                try:
                    at = float(row[0])
                    data = bytes.fromhex(row[3])
                    count = int(row[2])
                except ValueError:
                    continue
                if len(data) != count or not math.isfinite(at):
                    continue  # the last row, cut by Ctrl+C on proxy_tap.py, or no real time
                seen.append(at)
                if row[1] == 'ATOM':
                    atom += data
                    atom_times += [at] * len(data)
                else:
                    driver += data
                    driver_times += [at] * len(data)
    except csv.Error as error:  # a binary file: a "field" longer than csv allows
        raise OSError(errno.EINVAL, f'not a csv ({error})') from error
    start, end = (seen[0], seen[-1]) if seen else (0.0, 0.0)
    return Tap(split_frames(bytes(driver), driver_times), bytes(atom), atom_times, start, end)


def find_all(data, pattern, start, stop):
    """Yield every offset of `pattern` in `data[start:stop]`."""
    at = data.find(pattern, start, stop)
    while at >= 0:
        yield at
        at = data.find(pattern, at + 1, stop)


def checksum_ok(frame):
    """Return whether a servo-bus frame ends with ~sum of its bytes from the id on."""
    return (~sum(frame[2:-1])) & 0xFF == frame[-1]


def sync_write_at(tap, after, before):
    """
    Return the offset in `atom` of the first good sync-write from `after` to `before`, or None.

    `after` is a send_angles and `before` the next one, so a sync-write that comes after the
    next send is not counted for this one.
    """
    start, stop = tap.atom_between(after, before)
    for at in find_all(tap.atom, SYNC_WRITE, start, stop):
        if at + SYNC_WRITE_SIZE <= len(tap.atom) and checksum_ok(
                tap.atom[at:at + SYNC_WRITE_SIZE]):
            return at
    return None


def status_frames(tap, start, stop):
    """
    Return {servo id: (seconds, position in steps, degC)} of the good status frames.

    Only the frames that lie whole in `atom[start:stop]` (offsets), pass the checksum, have a
    position within one turn and pass the driver's frame_plausible() (voltage and temperature
    in range). As in the driver's publish_poll_frames(), the last good frame of a servo wins.
    The seconds are those of the frame's last byte. The driver also drops a frame whose
    position jumps more than 0.52 rad from its last pose; that check needs its pose and is not
    made here.
    """
    found = {}
    for at in find_all(tap.atom, b'\xff\xff', start, stop):
        frame = tap.atom[at:min(at + STATUS_SIZE, stop)]
        if len(frame) < STATUS_SIZE or frame[3] != STATUS_LENGTH:
            continue
        position = frame[POSITION_AT] | frame[POSITION_AT + 1] << 8
        if (checksum_ok(frame) and position <= MAX_POSITION
                and frame[VOLTAGE_AT] in PLAUSIBLE_VOLTAGE
                and frame[TEMPERATURE_AT] in PLAUSIBLE_CELSIUS):
            found[frame[2]] = (tap.end_of(at, STATUS_SIZE), position, frame[TEMPERATURE_AT])
    return found


def percentile(values, percent):
    """Return the percentile of non-empty `values`, the nearest rank."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, round(percent / 100 * (len(ordered) - 1)))]


def summary(values):
    """Return one line for a list of ms values: n, mean, p50, p99, min, max and sd."""
    if not values:
        return 'none'
    line = (f'n={len(values)} mean {statistics.fmean(values):.1f} '
            f'p50 {percentile(values, 50):.1f} p99 {percentile(values, 99):.1f} '
            f'min {min(values):.1f} max {max(values):.1f}')
    return f'{line} sd {statistics.stdev(values):.2f}' if len(values) > 1 else line
