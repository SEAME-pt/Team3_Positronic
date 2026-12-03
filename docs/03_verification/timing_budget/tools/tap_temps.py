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
#   #127, the row "temperature reading" of the timing budget: how often does the driver get
#   the servo temperatures? Write a script that reads a tap of proxy_tap.py and times the two
#   sources. While sends go out, a poll whose six status frames all pass the checksum is one
#   reading, taken when the sync-write closes the turn: the interval between two readings, and
#   the sends whose poll was not whole. When no send goes out the driver asks get_servo_temps:
#   the interval between two requests at rest, the time from each request to the end of its
#   reply, and the requests with no reply. Pure functions, unit-tested on recorded excerpts.
"""How often the driver gets the servo temperatures, from a tap of the serial link (#127)."""

# On a laptop, no ROS:
#
#   python3 tap_temps.py TAP.csv [TAP2.csv ...]
#
# Two sources of temperature (driver README, "Servo over-temperature"):
# - While sends go out, the Atom polls its servos after each send_angles and every servo
#   answers with a status frame (ff ff <id> 11 ...) that carries its temperature. A poll whose
#   six frames all pass the checksum is one reading, taken when the sync-write closes the turn.
# - When no send goes out, the driver asks get_servo_temps (fe fe 02 e5 fa) and the Atom
#   answers fe fe 08 e5, six bytes, fa.
# Exit code 0, or 1 when a tap has neither a reading from a poll nor a request.

import sys

import tap_frames

TEMPS_REPLY = bytes.fromhex('fefe08e5')
TEMPS_REPLY_SIZE = 11
REST_GAP_S = 0.2  # a request is "at rest" when no send went out in the 200 ms before it
STREAM_GAP_MS = 200.0  # two readings further apart are not one stream of sends
REPLY_WAIT_S = 0.1  # twice the driver's REPLY_TIMEOUT: a reply counts when it ends before this


def poll_readings(tap):
    """
    Return (seconds of every reading from a poll, sends whose poll was not a reading).

    A send gives a reading when its sync-write came before the next send and the six arm
    servos each sent a status frame with a good checksum between the send and that
    sync-write's end. The reading's time is the end of the sync-write.
    """
    sends = tap.times(tap_frames.SEND_ANGLES)
    readings = []
    broken = 0
    for index, sent in enumerate(sends):
        before = sends[index + 1] if index + 1 < len(sends) else float('inf')
        sync_write = tap_frames.sync_write_at(tap, sent, before)
        if sync_write is None:
            broken += 1
            continue
        frames = tap_frames.status_frames(tap, tap.atom_between(sent, before)[0], sync_write)
        if all(servo in frames for servo in tap_frames.ARM_SERVOS):
            readings.append(tap.atom_times[sync_write + tap_frames.SYNC_WRITE_SIZE - 1])
        else:
            broken += 1
    return readings, broken


def requests(tap):
    """
    Return what the tap says about get_servo_temps, as a dict.

    'at_rest' and 'while_sending' are the seconds of the requests, 'reply_ms' the time from a
    request to the end of its reply, 'unanswered' the requests with no reply in REPLY_WAIT_S.
    """
    sends = tap.times(tap_frames.SEND_ANGLES)
    asked = tap.times(tap_frames.GET_SERVO_TEMPS)
    result = {'at_rest': [], 'while_sending': [], 'reply_ms': [], 'unanswered': 0}
    next_send = 0
    for index, at in enumerate(asked):
        while next_send < len(sends) and sends[next_send] <= at:
            next_send += 1
        resting = next_send == 0 or at - sends[next_send - 1] > REST_GAP_S
        result['at_rest' if resting else 'while_sending'].append(at)
        before = min(at + REPLY_WAIT_S,
                     asked[index + 1] if index + 1 < len(asked) else float('inf'))
        start, stop = tap.atom_between(at, before)
        reply = tap.atom.find(TEMPS_REPLY, start, stop)
        if reply < 0 or reply + TEMPS_REPLY_SIZE > len(tap.atom) or (
                tap.atom_times[reply + TEMPS_REPLY_SIZE - 1] >= before):
            result['unanswered'] += 1
        else:
            result['reply_ms'].append(
                (tap.atom_times[reply + TEMPS_REPLY_SIZE - 1] - at) * 1000)
    return result


def intervals_ms(times, longest_ms=float('inf')):
    """Return the intervals between consecutive times, in ms, the ones under `longest_ms`."""
    return [(two - one) * 1000 for one, two in zip(times, times[1:])
            if (two - one) * 1000 < longest_ms]


def report(path, tap):
    """Return the lines printed for one tap."""
    readings, broken = poll_readings(tap)
    asked = requests(tap)
    total = len(asked['at_rest']) + len(asked['while_sending'])
    return [
        f'{path}: {tap.end - tap.start:.0f} s, {len(tap.times(tap_frames.SEND_ANGLES))} sends',
        f'  readings from a poll (six good status frames, at the sync-write end): '
        f'{len(readings)}, sends without one: {broken}',
        f'  interval between two readings from a poll ms: '
        f'{tap_frames.summary(intervals_ms(readings, STREAM_GAP_MS))}',
        f'  get_servo_temps requests: {total}, {len(asked["at_rest"])} at rest, '
        f'{len(asked["while_sending"])} while sending, {asked["unanswered"]} with no reply in '
        f'{REPLY_WAIT_S * 1000:.0f} ms',
        f'  interval between two requests at rest     ms: '
        f'{tap_frames.summary(intervals_ms(asked["at_rest"]))}',
        f'  request to the end of its reply           ms: '
        f'{tap_frames.summary(asked["reply_ms"])}',
    ]


def main(argv=None):
    """Print the temperature timing of every tap given."""
    paths = sys.argv[1:] if argv is None else argv
    if not paths:
        print(__doc__)
        return 2
    status = 0
    for path in paths:
        tap = tap_frames.read_tap(path)
        print('\n'.join(report(path, tap)))
        if not poll_readings(tap)[0] and not tap.times(tap_frames.GET_SERVO_TEMPS):
            status = 1
    return status


if __name__ == '__main__':
    sys.exit(main())
