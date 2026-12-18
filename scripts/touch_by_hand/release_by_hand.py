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

# AI-generated (Claude, Anthropic). Parts written by hand.
# Prompt:
#   #285: one try per run of releasing the servos, moving the arm by hand and locking again,
#   with pymycobot and the driver stopped. drop: release at rest (damped or not), measure the
#   drop of J2 and J3, put back at rest by hand and lock. lock: release, move by hand, back to
#   rest, lock with focus_all_servos or send_angles (speed 30, only to the angles just read and
#   checked by valid_angles), measure the largest jump per joint. rate: how often get_angles
#   answers with the servos released. Wait for Enter before every release and every lock, log
#   each try to a CSV, close the port on every way out and warn when the servos may be released.
"""
Release the servos, move the arm by hand and lock again: one try per run (#285).

    python3 scripts/touch_by_hand/release_by_hand.py drop --damped --try 1
    python3 scripts/touch_by_hand/release_by_hand.py drop --undamped --try 1
    python3 scripts/touch_by_hand/release_by_hand.py lock --way focus_all_servos --try 1
    python3 scripts/touch_by_hand/release_by_hand.py lock --way send_angles --try 1
    python3 scripts/touch_by_hand/release_by_hand.py rate --seconds 10

Run it on the Jetson, in `make nano-shell`, from /ws, with the driver stopped: only one process
can hold the serial port. The arm starts at rest, locked. Two people: one with two hands on the
links (never on the camera, its mount or the gripper), one at the plug. The script waits for
Enter before every release and every lock, and every try ends with the arm locked at rest.
Each try is one row in log/teach_by_hand.csv (drop and lock, written by teach_check.log_row)
or log/teach_by_hand_rate.csv.
"""

import argparse
from datetime import datetime
import sys
from time import monotonic, sleep

from pymycobot import MyCobot280

from teach_check import (append_csv, drop_deg, largest_jump_deg, log_row, reply_rate,
                         SPEED_SEND, valid_angles)

PORT = '/dev/ttyTHS1'
BAUD = '1000000'
DROP_WAIT_S = 3
LOCK_WATCH_S = 2
READ_PERIOD_S = 0.05
TRIES = 3
LOG_RATE = 'log/teach_by_hand_rate.csv'


def read_angles(mc):
    """Return one valid get_angles reply, or None after TRIES requests."""
    for _ in range(TRIES):
        angles = valid_angles(mc.get_angles())
        if angles is not None:
            return angles
        sleep(READ_PERIOD_S)
    return None


def read_for(mc, seconds):
    """Return every valid reply over `seconds`, in order."""
    samples = []
    deadline = monotonic() + seconds
    while monotonic() < deadline:
        angles = read_angles(mc)
        if angles is not None:
            samples.append(angles)
        sleep(READ_PERIOD_S)
    return samples


def ask_confirmation(text):
    """Print `text` and wait for Enter: the operator confirms each step on the arm."""
    input(f'{text} [Enter] ')


def drop(mc, damped, try_n):
    """Release at rest, measure how far each joint drops, put back by hand and lock."""
    variant = 'damped' if damped else 'undamped'
    before = read_angles(mc)
    if before is None:
        raise SystemExit('no valid pose: nothing released')
    ask_confirmation(f'Try {try_n}, drop {variant}. Arm at rest? Two hands on the links, '
                     'someone at the plug. Enter releases the servos')
    if damped:
        mc.release_all_servos()
    else:
        mc.release_all_servos(1)
    ask_confirmation('Released. Hands under the arm, not holding it. Enter measures')
    samples = read_for(mc, DROP_WAIT_S)
    if samples:
        moved = drop_deg(before, samples[-1])
        print(f'drop: J2 {moved[1]:+.2f} deg, J3 {moved[2]:+.2f} deg')
        log_row('drop', variant, try_n, before, moved)
    else:
        print(f'no valid reading in {DROP_WAIT_S} s: no drop for this try')
    ask_confirmation('Put the arm back at rest by hand and hold it. Enter locks the servos')
    mc.focus_all_servos()
    print('locked')


def lock(mc, way, try_n):
    """Release at rest, move by hand, back to rest, lock with `way`, measure the jump."""
    if way not in ('focus_all_servos', 'send_angles'):
        raise ValueError(f'no way of locking called {way}')
    if read_angles(mc) is None:
        raise SystemExit('no valid pose: nothing released')
    ask_confirmation(f'Try {try_n}, lock with {way}. Arm at rest? Two hands on the links, '
                     'someone at the plug. Enter releases the servos')
    mc.release_all_servos()
    ask_confirmation('Released. Move the arm by hand, then back to rest and hold it there. '
                     'Enter locks the servos')
    before = read_angles(mc)
    if before is None:
        # Nothing to measure from, but the try still ends locked: focus_all_servos needs no pose.
        ask_confirmation('No valid pose: nothing measured. Hold the arm at rest. Enter locks '
                         'the servos')
        mc.focus_all_servos()
        raise SystemExit('no valid pose: focus_all_servos sent, no jump for this try. '
                         'Check that the arm holds before letting go')
    if way == 'focus_all_servos':
        mc.focus_all_servos()
    else:
        # Only the angles just read, checked by valid_angles(), at 30 or less (ADR 0008).
        mc.send_angles(before, SPEED_SEND)
    samples = read_for(mc, LOCK_WATCH_S)
    jump = largest_jump_deg(before, samples)
    if jump is None:
        print(f'locked, but no valid reading in {LOCK_WATCH_S} s: no jump for this try')
        return
    print('jump, deg: ' + ', '.join(f'J{j} {v:.2f}' for j, v in enumerate(jump, start=1))
          + f'; largest {max(jump):.2f}')
    log_row('lock', way, try_n, before, jump)


def rate(mc, seconds, try_n):
    """Release at rest, count the get_angles replies for `seconds`, back to rest and lock."""
    if read_angles(mc) is None:
        raise SystemExit('no valid pose: nothing released')
    ask_confirmation(f'Try {try_n}, rate over {seconds:g} s. Arm at rest? Two hands on the '
                     'links, someone at the plug. Enter releases the servos')
    mc.release_all_servos()
    ask_confirmation('Released. Hold the arm at rest. Enter starts the count')
    replies = []
    t0 = monotonic()
    while monotonic() - t0 < seconds:
        replies.append(mc.get_angles())  # raw: the failures are counted too
    duration_s = monotonic() - t0
    hz, failed = reply_rate(replies, duration_s)
    print(f'{len(replies)} requests in {duration_s:.2f} s: {hz:.1f} valid replies/s, '
          f'{failed} failed')
    append_csv(LOG_RATE, ['time', 'try', 'seconds', 'requests', 'valid_per_s', 'failed'],
               [datetime.now().isoformat(timespec='seconds'), try_n, f'{duration_s:.2f}',
                len(replies), f'{hz:.2f}', failed])
    ask_confirmation('Put the arm back at rest by hand and hold it. Enter locks the servos')
    mc.focus_all_servos()
    print('locked')


def positive(text):
    """Return `text` as a float above 0, for argparse."""
    value = float(text)
    if not value > 0:
        raise argparse.ArgumentTypeError(f'must be more than 0, not {text}')
    return value


def parse(argv):
    """Return the command line: one sub-command and its try number."""
    parser = argparse.ArgumentParser(
        description='Release the servos, move the arm by hand and lock again (#285).')
    commands = parser.add_subparsers(dest='command', required=True)
    drop_cmd = commands.add_parser('drop', help='release at rest, measure the drop of J2, J3')
    damping = drop_cmd.add_mutually_exclusive_group(required=True)
    damping.add_argument('--damped', dest='damped', action='store_true',
                         help='release_all_servos()')
    damping.add_argument('--undamped', dest='damped', action='store_false',
                         help='release_all_servos(1)')
    lock_cmd = commands.add_parser('lock', help='release, move by hand, lock, measure the jump')
    lock_cmd.add_argument('--way', required=True, choices=('focus_all_servos', 'send_angles'))
    rate_cmd = commands.add_parser('rate', help='get_angles replies per second, released')
    rate_cmd.add_argument('--seconds', type=positive, default=10.0)
    for command in (drop_cmd, lock_cmd, rate_cmd):
        command.add_argument('--try', dest='try_n', type=int, default=1,
                             help='the number of this try, for the log (default 1)')
    return parser.parse_args(argv)


def main(argv):
    """Run one try of the sub-command; close the port on every way out."""
    args = parse(argv)
    mc = MyCobot280(PORT, BAUD)
    sleep(0.5)
    try:
        if args.command == 'drop':
            drop(mc, args.damped, args.try_n)
        elif args.command == 'lock':
            lock(mc, args.way, args.try_n)
        else:
            rate(mc, args.seconds, args.try_n)
    except (KeyboardInterrupt, Exception):
        # Ctrl+C or an error: the try may have ended between a release and a lock. Not SystemExit:
        # each one in this file comes before the release or after focus_all_servos.
        print('stopped before the end of the try: the servos may be released, hold the arm')
        raise
    finally:
        mc.close()
        print('serial port closed')


if __name__ == '__main__':
    main(sys.argv[1:])
