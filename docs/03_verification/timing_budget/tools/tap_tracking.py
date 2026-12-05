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
"""The tracking fault on the wire, from a tap of the serial link (#127)."""

# On a laptop, no ROS:
#
#   python3 tap_tracking.py TAP.csv [TAP2.csv ...]
#
# The driver's check (tracking_check.hpp): at every read() it compares the last target on the
# wire with the pose, and latches fault 2 once a joint has been further than
# tracking_error_deg for tracking_error_ms. On the wire, one turn is a send_angles and the
# Atom's poll after it, whose status frame of servo 1 (ff ff 01 11 ...) carries J1's position.
# The lag of a turn is the target of its send minus that position. The driver sees it at its
# next read(), which comes with the next send, one control period later.
# Exit code 0, or 1 when a tap cannot be read or has no stop after a ramp. A stop that comes
# before the J1 target has changed (the end of an earlier run) is passed over.

import argparse
import math
import sys

import tap_frames

STOP_ACK = bytes.fromhex('fefe032901fa')
J1_SERVO = 1
LIMIT_DEG = 1.0  # tracking_error_deg of the runs of 3 Dec 2026
WIRE_DEG = 0.01  # the resolution of a target on the wire
BRIDGE_S = 0.1  # the driver's POLL_BRIDGE_AGE: a missing frame keeps the last pose this long


def angle_deg(steps):
    """Return J1's angle for a servo position, as the driver: truncated to 0.01 deg."""
    centidegrees = abs(2048 - steps) * 36000 // 4096
    return (centidegrees if steps <= 2048 else -centidegrees) / 100


def j1_target_deg(frame):
    """Return the J1 target of a send_angles frame, in degrees."""
    return int.from_bytes(frame[4:6], 'big', signed=True) / 100


def turns_before_stop(tap):
    """
    Return (turns, stop seconds) for the first stop after a new J1 target, or ([], None).

    A turn is (send seconds, J1 target in deg, J1 pose in deg). As in the driver, the pose is
    from the last good status frame of servo 1 before this send's sync-write, and only when
    that sync-write came within the echo timeout. Without one, the last pose stands for
    BRIDGE_S, then None; a pose is as old as the end of its turn's sync-write (the send's time
    when there is none). A turn with None is not known, not under the limit: analyse() ends
    the turns over the limit there.
    A stop before the J1 target has changed ends an earlier run: the turns start again.
    """
    turns: list[tuple[float, float, float | None]] = []
    last: tuple[float, float | None] = (-math.inf, None)  # the last frame of servo 1: s, deg
    ramped = False  # a send had another J1 target than the send before it
    for index, (at, command, frame) in enumerate(tap.frames):
        if command == tap_frames.STOP:
            if ramped:
                return turns, at
            turns = []  # the end of an earlier run: its turns are not this one's
        if command != tap_frames.SEND_ANGLES:
            continue
        before = tap.frames[index + 1][0] if index + 1 < len(tap.frames) else math.inf
        sync_write = tap_frames.sync_write_at(tap, at, before)
        now = at if sync_write is None else tap.end_of(sync_write, tap_frames.SYNC_WRITE_SIZE)
        if sync_write is not None and now - at <= tap_frames.ECHO_TIMEOUT_S:
            start = tap.atom_between(at, before)[0]
            status = tap_frames.status_frames(tap, start, sync_write).get(J1_SERVO)
            if status is not None:
                last = (now, angle_deg(status[1]))
        pose = last[1] if now - last[0] <= BRIDGE_S else None
        target = j1_target_deg(frame)
        ramped = ramped or bool(turns) and target != turns[-1][1]
        turns.append((at, target, pose))
    return [], None


def analyse(tap):
    """
    Return the timing of the first stop after a ramp, as a dict, or the reason there is none.

    Keys: 'turns', 'first_new' (index of the first turn with a new J1 target), 'stop' and
    'ack' (seconds, 'ack' None without one before the next stop frame, whose ack is not this
    stop's), 'over' (index of the turn from which the lag stays over LIMIT_DEG until the stop,
    None when the last turn is not over), 'at_limit' (True when that turn's lag is within
    WIRE_DEG / 2 of the limit) and 'seen' (seconds of the send after it, None when it is the
    last turn).
    """
    turns, stop = turns_before_stop(tap)
    if stop is None:
        return 'no stop after a new J1 target'
    first_new = next(index for index in range(1, len(turns))
                     if turns[index][1] != turns[index - 1][1])
    over = None
    for index in reversed(range(len(turns))):
        _, target, pose = turns[index]
        if pose is None or abs(target - pose) < LIMIT_DEG - WIRE_DEG / 2:
            break
        over = index
    next_stop = next((at for at in tap.times(tap_frames.STOP) if at > stop), math.inf)
    ack_at = tap.atom.find(STOP_ACK, *tap.atom_between(stop, next_stop))
    result = {
        'turns': turns, 'first_new': first_new, 'stop': stop,
        'ack': None if ack_at < 0 else tap.end_of(ack_at, len(STOP_ACK)),
        'over': over, 'at_limit': False, 'seen': None,
    }
    if over is not None:
        lag = abs(turns[over][1] - turns[over][2])
        result['at_limit'] = lag <= LIMIT_DEG + WIRE_DEG / 2
        if over + 1 < len(turns):
            result['seen'] = turns[over + 1][0]
    return result


def report(path, found):
    """Return the lines printed for one tap, from what analyse() found."""
    if isinstance(found, str):
        return [f'{path}: {found}']
    turns, first, stop = found['turns'], found['first_new'], found['stop']
    lags = [abs(target - pose) for _, target, pose in turns if pose is not None]
    ramp = [abs(target - pose) for _, target, pose in turns[first:] if pose is not None]
    lines = [
        path,
        f'  ramp: first new J1 target at {turns[first][0]:.3f} s ({turns[first - 1][1]:.2f} -> '
        f'{turns[first][1]:.2f} deg), {len(turns) - first} sends, the last at '
        f'{turns[-1][0]:.3f} s ({turns[-1][1]:.2f} deg)',
        f'  J1 lag, the target of a send minus the pose of its poll: {max(lags):.2f} deg at '
        f'most, {max(ramp):.2f} in the ramp' if ramp else '  no J1 status frame in the ramp',
        f'  stop frame at {stop:.3f} s: {(stop - turns[first][0]) * 1000:.1f} ms after the '
        f'first new target, {(stop - turns[-1][0]) * 1000:.1f} ms after the last send',
    ]
    if found['over'] is None:
        lines.append('  no J1 pose for the last turn: its lag is not known'
                     if turns[-1][2] is None else
                     f'  the lag of the last turn is not over {LIMIT_DEG:g} deg')
    else:
        at, target, pose = turns[found['over']]
        note = (f' (at the limit within the {WIRE_DEG:g} deg of the wire: the clock may have '
                f'started one turn later)') if found['at_limit'] else ''
        lines.append(f'  lag over {LIMIT_DEG:g} deg from the turn of the send at {at:.3f} s on: '
                     f'{target - pose:+.2f} deg{note}')
        lines.append(f'  that send to the stop frame: {(stop - at) * 1000:.1f} ms')
        if found['seen'] is not None:
            lines.append(f'  the read() that saw it comes with the next send, at '
                         f'{found["seen"]:.3f} s: {(stop - found["seen"]) * 1000:.1f} ms to '
                         f'the stop frame')
    lines.append('  the stop got no ack' if found['ack'] is None else
                 f'  stop frame to the end of its ack: {(found["ack"] - stop) * 1000:.1f} ms')
    return lines


def main(argv=None):
    """Print the timing of the first stop after a ramp in every tap given."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('taps', nargs='+', help='csv files written by proxy_tap.py')
    status = 0
    for path in parser.parse_args(argv).taps:
        try:
            found = analyse(tap_frames.read_tap(path))
        except OSError as error:
            found = f'cannot read it: {error.strerror}'
        print('\n'.join(report(path, found)))
        if isinstance(found, str):
            status = 1
    return status


if __name__ == '__main__':
    sys.exit(main())
