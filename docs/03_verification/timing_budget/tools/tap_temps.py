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
# Reviewed, and some parts updated by hand.
# Prompt:
#   #127: from a tap of proxy_tap.py, how often the driver gets the servo temperatures: from
#   the poll while sends go out, and from get_servo_temps at rest.
"""How often the driver gets the servo temperatures, from a tap of the serial link (#127)."""

# On a laptop, no ROS:
#
#   python3 tap_temps.py TAP.csv [TAP2.csv ...]
#
# Two sources of temperature (driver README, "Servo over-temperature"):
# - While sends go out, the Atom polls its servos after each send_angles and every servo
#   answers with a status frame (ff ff <id> 11 ...) that carries its temperature. A poll whose
#   six frames are all good is one reading, taken when the sync-write closes the turn.
# - When no send goes out, the driver asks get_servo_temps (fe fe 02 e5 fa) and the Atom
#   answers fe fe 08 e5, six bytes, fa.
# Exit code 0, or 1 when a tap cannot be read or has neither a reading nor a request.

import argparse
import bisect
import math
import sys

import tap_frames

TEMPS_REPLY = bytes.fromhex('fefe08e5')
TEMPS_REPLY_SIZE = 11
REPLY_WAIT_S = 0.1  # twice the driver's REPLY_TIMEOUT: a reply counts when it ends before this


def poll_readings(tap):
    """
    Return (the readings from a poll of each stream of sends, sends whose poll was not one).

    A send gives a reading when its sync-write came before the next send and within the
    driver's echo timeout (later, the driver has stopped waiting and publishes nothing), and
    the six arm servos each sent a good status frame between the send and that sync-write's
    end. The reading's time is the end of the sync-write. A new stream starts after a gap of
    STREAM_GAP_S or more between two sends.
    """
    sends = tap.times(tap_frames.SEND_ANGLES)
    streams: list[list[float]] = []
    broken = 0
    for previous, sent, before in zip([-math.inf] + sends, sends, sends[1:] + [math.inf]):
        if sent - previous >= tap_frames.STREAM_GAP_S:
            streams.append([])
        sync_write = tap_frames.sync_write_at(tap, sent, before)
        if sync_write is None:
            broken += 1
            continue
        end = tap.end_of(sync_write, tap_frames.SYNC_WRITE_SIZE)
        frames = tap_frames.status_frames(tap, tap.atom_between(sent, before)[0], sync_write)
        if end - sent <= tap_frames.ECHO_TIMEOUT_S and all(
                servo in frames for servo in tap_frames.ARM_SERVOS):
            streams[-1].append(end)
        else:
            broken += 1
    return streams, broken


def reply_end(tap, start, stop):
    """
    Return the seconds of the end of the first temperatures reply in `atom[start:stop]`.

    None without one. The reply has no checksum: as in the driver, it counts only with its fa.
    """
    for at in tap_frames.find_all(tap.atom, TEMPS_REPLY, start, stop):
        last = at + TEMPS_REPLY_SIZE - 1
        if last < len(tap.atom) and tap.atom[last] == tap_frames.FOOTER:
            return tap.atom_times[last]
    return None


def requests(tap):
    """
    Return what the tap says about get_servo_temps: lists of seconds or ms, by key.

    'at_rest' and 'while_sending' are the seconds of the requests (at rest: no send in the
    STREAM_GAP_S before), 'rest_ms' the intervals between two requests at rest with no send
    between them (a stream of sends between two rests is not an interval), 'reply_ms' the
    time from a request to the end of its reply, and 'unanswered' the seconds of the requests
    with no reply in REPLY_WAIT_S.
    """
    sends = tap.times(tap_frames.SEND_ANGLES)
    asked = tap.times(tap_frames.GET_SERVO_TEMPS)
    result: dict[str, list[float]] = {
        'at_rest': [], 'while_sending': [], 'rest_ms': [], 'reply_ms': [], 'unanswered': []}
    rest = (-math.inf, -1)  # the last request at rest: its seconds, the sends up to it
    for at, next_at in zip(asked, asked[1:] + [math.inf]):
        count = bisect.bisect_right(sends, at)  # the sends up to this request
        resting = count == 0 or at - sends[count - 1] > tap_frames.STREAM_GAP_S
        result['at_rest' if resting else 'while_sending'].append(at)
        if resting:
            if count == rest[1]:
                result['rest_ms'].append((at - rest[0]) * 1000)
            rest = (at, count)
        before = min(at + REPLY_WAIT_S, next_at)
        end = reply_end(tap, *tap.atom_between(at, before))
        if end is None or end >= before:
            result['unanswered'].append(at)
        else:
            result['reply_ms'].append((end - at) * 1000)
    return result


def intervals_ms(times):
    """Return the intervals between consecutive times, in ms."""
    return [(two - one) * 1000 for one, two in zip(times, times[1:])]


def report(path, tap):
    """Return the lines printed for one tap, and whether it had a reading or a request."""
    streams, broken = poll_readings(tap)
    asked = requests(tap)
    rest = asked['at_rest']
    lines = [
        f'{path}: {tap.end - tap.start:.0f} s, {len(tap.times(tap_frames.SEND_ANGLES))} sends',
        f'  readings from a poll (six good status frames, at the sync-write end): '
        f'{sum(map(len, streams))}, sends without one: {broken}',
        f'  interval between two readings from a poll ms: '
        f'{tap_frames.summary([ms for stream in streams for ms in intervals_ms(stream)])}',
        f'  get_servo_temps requests: {len(rest) + len(asked["while_sending"])}, {len(rest)} '
        f'at rest, {len(asked["while_sending"])} while sending, {len(asked["unanswered"])} with '
        f'no reply in {REPLY_WAIT_S * 1000:.0f} ms',
        f'  interval between two requests at rest     ms: '
        f'{tap_frames.summary(asked["rest_ms"])}',
        f'  request to the end of its reply           ms: '
        f'{tap_frames.summary(asked["reply_ms"])}',
    ]
    return lines, bool(any(streams) or rest or asked['while_sending'])


def main(argv=None):
    """Print the temperature timing of every tap given."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('taps', nargs='+', help='csv files written by proxy_tap.py')
    status = 0
    for path in parser.parse_args(argv).taps:
        try:
            tap = tap_frames.read_tap(path)
        except OSError as error:
            print(f'{path}: cannot read it: {error.strerror}')
            status = 1
            continue
        lines, found = report(path, tap)
        print('\n'.join(lines))
        if not found:
            status = 1
    return status


if __name__ == '__main__':
    sys.exit(main())
