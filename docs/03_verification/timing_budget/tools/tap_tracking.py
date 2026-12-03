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
#   #127, the safety row "tracking fault": on 3 Dec 2026 the driver ran with
#   tracking_error_deg:=1 and J1 was sent 20 deg in 2 s, so its normal lag raised fault 2, three
#   times, with the serial link tapped. Write a script that reads such a tap and prints, for
#   the first stop after a stream of sends: the ramp (first new J1 target, last send), the J1
#   lag of every turn (the target of the send minus the pose in the status frame of its poll,
#   converted as the driver does, 2048 steps at 0 deg and truncated to 0.01 deg), the turn from
#   which the lag stays over the limit until the stop, the send after it (the driver's read()
#   that first saw that lag comes with it), the time from each of the two sends to the stop
#   frame and from the stop frame to the end of its ack. Say when the first turn over the
#   limit is within the 0.01 deg of the wire of the limit. Pure functions, unit-tested on a
#   recorded excerpt.
"""The tracking fault on the wire, from a tap of the serial link (#127)."""

# On a laptop, no ROS:
#
#   python3 tap_tracking.py TAP.csv [TAP2.csv ...] [--limit-deg 1.0]
#
# The driver's check (tracking_check.hpp): at every read() it compares the last target on the
# wire with the pose, and latches fault 2 once a joint has been further than
# tracking_error_deg for tracking_error_ms. On the wire, one turn is a send_angles and the
# Atom's poll after it, whose status frame of servo 1 (ff ff 01 11 ...) carries J1's position.
# The lag of a turn is the target of its send minus that position. The driver sees it at its
# next read(), which comes with the next send, one control period later.
# Exit code 0, or 1 when a tap has no stop after a ramp.

import argparse
import sys

import tap_frames

STOP_ACK = bytes.fromhex('fefe032901fa')
J1_SERVO = 1
WIRE_DEG = 0.01  # the resolution of a target on the wire


def angle_deg(steps):
    """Return J1's angle for a servo position, as the driver: truncated to 0.01 deg."""
    centidegrees = abs(2048 - steps) * 36000 // 4096
    return (centidegrees if steps <= 2048 else -centidegrees) / 100


def j1_target_deg(frame):
    """Return the J1 target of a send_angles frame, in degrees."""
    return int.from_bytes(frame[4:6], 'big', signed=True) / 100


def turns_before_stop(tap):
    """
    Return (turns, stop seconds) for the first stop that follows a send, or ([], None).

    A turn is (send seconds, J1 target in deg, J1 pose in deg): the pose is from the first
    good status frame of servo 1 between this send and the next frame of the driver, None when
    there is none.
    """
    turns = []
    for index, (at, command, frame) in enumerate(tap.frames):
        if command == tap_frames.STOP and turns:
            return turns, at
        if command != tap_frames.SEND_ANGLES:
            continue
        before = tap.frames[index + 1][0] if index + 1 < len(tap.frames) else float('inf')
        start, stop = tap.atom_between(at, before)
        status = tap_frames.status_frames(tap, start, stop).get(J1_SERVO)
        turns.append((at, j1_target_deg(frame), None if status is None else angle_deg(status[1])))
    return [], None


def analyse(tap, limit_deg):
    """
    Return the timing of the first stop after a ramp, as a dict, or the reason there is none.

    Keys: 'first_new' and 'last' (indexes in 'turns'), 'stop' and 'ack' (seconds, 'ack' None
    without one), 'over' (index of the turn from which the lag stays over the limit until
    the stop, None when the last turn is not over), 'at_limit' (True when that turn's lag is
    within WIRE_DEG / 2 of the limit) and 'seen' (seconds of the send after it, None when it
    is the last turn).
    """
    turns, stop = turns_before_stop(tap)
    if stop is None:
        return 'no stop after a send'
    first_new = next((index for index in range(1, len(turns))
                      if turns[index][1] != turns[index - 1][1]), None)
    if first_new is None:
        return 'the J1 target never changed before the stop'
    over = None
    for index in range(len(turns) - 1, -1, -1):
        target, pose = turns[index][1], turns[index][2]
        if pose is None or abs(target - pose) < limit_deg - WIRE_DEG / 2:
            break
        over = index
    ack_at = tap.atom.find(STOP_ACK, tap.atom_between(stop, float('inf'))[0])
    result = {
        'turns': turns, 'first_new': first_new, 'last': len(turns) - 1, 'stop': stop,
        'ack': None if ack_at < 0 else tap.atom_times[ack_at + len(STOP_ACK) - 1],
        'over': over, 'at_limit': False, 'seen': None,
    }
    if over is not None:
        lag = abs(turns[over][1] - turns[over][2])
        result['at_limit'] = lag <= limit_deg + WIRE_DEG / 2
        if over + 1 < len(turns):
            result['seen'] = turns[over + 1][0]
    return result


def report(path, tap, limit_deg):
    """Return the lines printed for one tap."""
    found = analyse(tap, limit_deg)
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
        lines.append(f'  the lag of the last turn is not over {limit_deg:g} deg')
    else:
        at, target, pose = turns[found['over']]
        note = (f' (at the limit within the {WIRE_DEG:g} deg of the wire: the clock may have '
                f'started one turn later)') if found['at_limit'] else ''
        lines.append(f'  lag over {limit_deg:g} deg from the turn of the send at {at:.3f} s on: '
                     f'{target - pose:+.2f} deg{note}')
        lines.append(f'  that send to the stop frame: {(stop - at) * 1000:.1f} ms')
        if found['seen'] is not None:
            lines.append(f'  the read() that saw it comes with the next send, at '
                         f'{found["seen"]:.3f} s: {(stop - found["seen"]) * 1000:.1f} ms to '
                         f'the stop frame')
    if found['ack'] is None:
        lines.append('  the stop got no ack')
    else:
        lines.append(f'  stop frame to the end of its ack: {(found["ack"] - stop) * 1000:.1f} ms')
    return lines


def main(argv=None):
    """Print the timing of the first stop after a ramp in every tap given."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('taps', nargs='+', help='csv files written by proxy_tap.py')
    parser.add_argument('--limit-deg', type=tap_frames.positive_number, default=1.0,
                        help='tracking_error_deg of the run (default 1.0, as on 3 Dec 2026)')
    args = parser.parse_args(argv)
    status = 0
    for path in args.taps:
        tap = tap_frames.read_tap(path)
        print('\n'.join(report(path, tap, args.limit_deg)))
        if isinstance(analyse(tap, args.limit_deg), str):
            status = 1
    return status


if __name__ == '__main__':
    sys.exit(main())
