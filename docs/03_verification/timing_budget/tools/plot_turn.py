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
#   #127 asks for the period and the jitter of the serial turn, plotted, from the tap of
#   24 Nov 2026 (#182, 18097 sends), with the time from the send to the sync-write and how
#   often a send gets no sync-write (echo_timeout 60 ms). Write the script: read a tap of
#   proxy_tap.py, take the interval between two send_angles as the period of the turn (sends
#   less than 200 ms apart, as tap_turns.py), tell the intervals with another request of the
#   driver between the two sends (get_angles, a gripper read, the temperatures) from the ones
#   with nothing between, print n, mean, p50, p99, min and max of each, the time from the send to
#   its ack and to the end of the sync-write, and the sends whose sync-write never came or came
#   past the echo timeout. Draw the period against time and its histogram into a png with
#   matplotlib, imported only when the png is asked, so the numbers are unit-tested without it.
"""Period and jitter of the serial turn from a tap of the serial link, with the plot (#127)."""

# On a laptop, no ROS:
#
#   python3 plot_turn.py TAP.csv --png turn.png --title 'Serial turn, 3 Dec 2026'
#
# One turn of the serial thread starts with a send_angles (fe fe 0f 22 ...). The Atom
# acknowledges it (fe fe 03 22 01 fa), polls its servos and passes the targets on with one
# sync-write, the last frame of the turn. The period of the turn is the time from one send to
# the next. Exit code 0, or 1 when a tap has fewer than two sends.

import argparse
import statistics
import sys

import tap_frames

SEND_ACK = bytes.fromhex('fefe032201fa')
STREAM_GAP_MS = 200.0  # two sends further apart are not one stream (tap_turns.py)
SLOW_MS = 40.0  # an interval longer than this is counted (tap_turns.py --slow-ms)
PLAIN_COLOR = '#257de0'
REQUEST_COLOR = '#f47230'
INK = '#191919'
GRID = '#d9d9d9'


def send_intervals(tap):
    """
    Return [(seconds, ms, plain)] for every send but the last: the time to the next send.

    `plain` is True when the driver wrote nothing else between the two sends.
    """
    sends = [index for index, frame in enumerate(tap.frames)
             if frame[1] == tap_frames.SEND_ANGLES]
    return [(tap.frames[one][0], (tap.frames[two][0] - tap.frames[one][0]) * 1000,
             two == one + 1)
            for one, two in zip(sends, sends[1:])]


def send_replies(tap, echo_timeout_ms):
    """
    Return what the arm answered to the sends, as a dict.

    'ack_ms' and 'sync_write_ms' are the times from each send to the end of its ack and of
    its sync-write, 'none' the seconds of the sends with no sync-write before the next send,
    'late' the (seconds, ms) of the ones whose sync-write ended past `echo_timeout_ms`.
    """
    sends = tap.times(tap_frames.SEND_ANGLES)
    replies = {'ack_ms': [], 'sync_write_ms': [], 'none': [], 'late': []}
    for index, sent in enumerate(sends):
        before = sends[index + 1] if index + 1 < len(sends) else float('inf')
        start, stop = tap.atom_between(sent, before)
        ack = tap.atom.find(SEND_ACK, start, stop)
        if ack >= 0:
            replies['ack_ms'].append((tap.atom_times[ack + len(SEND_ACK) - 1] - sent) * 1000)
        end = tap_frames.sync_write_end(tap, sent, before)
        if end is None:
            replies['none'].append(sent)
            continue
        replies['sync_write_ms'].append((end - sent) * 1000)
        if (end - sent) * 1000 > echo_timeout_ms:
            replies['late'].append((sent, (end - sent) * 1000))
    return replies


def line(values):
    """Return the summary of a list of ms values, with the standard deviation."""
    if len(values) < 2:
        return tap_frames.summary(values)
    return f'{tap_frames.summary(values)} sd {statistics.stdev(values):.2f}'


def report(path, tap, echo_timeout_ms):
    """Return the lines printed for one tap."""
    intervals = send_intervals(tap)
    stream = [item for item in intervals if item[1] < STREAM_GAP_MS]
    gaps = [item for item in intervals if item[1] >= STREAM_GAP_MS]
    plain = [ms for _, ms, alone in stream if alone]
    other = [ms for _, ms, alone in stream if not alone]
    replies = send_replies(tap, echo_timeout_ms)
    sends = len(intervals) + 1
    lost = len(replies['none']) + len(replies['late'])
    lines = [
        path,
        f'  sends: {sends}, from {intervals[0][0]:.1f} to '
        f'{tap.times(tap_frames.SEND_ANGLES)[-1]:.1f} s of the tap',
        f'  period, every interval in the stream  ms: {line([ms for _, ms, _ in stream])}',
        f'  period, nothing between the two sends ms: {line(plain)}',
        f'  period, another request between them  ms: {line(other)}',
        f'  intervals over {SLOW_MS:g} ms: {sum(1 for ms in plain if ms > SLOW_MS)} with nothing '
        f'between, {sum(1 for ms in other if ms > SLOW_MS)} with another request between',
        f'  intervals of {STREAM_GAP_MS:g} ms or more, left out: {len(gaps)}'
        + ''.join(f' ({ms:.0f} ms at {at:.1f} s)' for at, ms, _ in gaps[:5]),
        f'  send to the end of its ack        ms: {tap_frames.summary(replies["ack_ms"])}',
        f'  send to the end of the sync-write ms: '
        f'{tap_frames.summary(replies["sync_write_ms"])}',
        f'  sends with no sync-write before the next send: {len(replies["none"])}; with one '
        f'later than the echo timeout ({echo_timeout_ms:g} ms): {len(replies["late"])}'
        + ''.join(f' ({ms:.1f} ms at {at:.1f} s)' for at, ms in replies['late'][:5])
        + f'; together {lost} of {sends} ({100 * lost / sends:.3f} %)',
    ]
    return lines


def plot(tap, title, nominal_ms, path):
    """Draw the period against time and its histogram into the png at `path`."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    stream = [item for item in send_intervals(tap) if item[1] < STREAM_GAP_MS]
    groups = (
        ('nothing between the two sends', PLAIN_COLOR, [i for i in stream if i[2]]),
        ('another request between them (get_angles, gripper, temperatures)', REQUEST_COLOR,
         [i for i in stream if not i[2]]),
    )
    groups = [group for group in groups if group[2]]
    figure, (over_time, histogram) = plt.subplots(
        2, 1, figsize=(10, 7.5), gridspec_kw={'height_ratios': (3, 2)})
    top = max(ms for _, ms, _ in stream)
    bins = [0.5 * step for step in range(int(2 * top) + 3)]
    for label, color, items in groups:
        over_time.plot([at for at, _, _ in items], [ms for _, ms, _ in items], '.',
                       markersize=2.5, color=color, label=f'{label}: {len(items)} intervals')
    histogram.hist([[ms for _, ms, _ in items] for _, _, items in groups], bins=bins,
                   color=[color for _, color, _ in groups], stacked=True)
    for axes in (over_time, histogram):
        axes.spines[['top', 'right']].set_visible(False)
        axes.tick_params(colors=INK)
        axes.grid(True, color=GRID, linewidth=0.6)
        axes.set_axisbelow(True)
        axes.set_xlim(left=0)
    over_time.axhline(nominal_ms, color=INK, linewidth=0.8, linestyle='--',
                      label=f'{nominal_ms:.1f} ms, one control period')
    over_time.set_xlabel('time in the tap (s)', color=INK)
    over_time.set_ylabel('send to next send (ms)', color=INK)
    over_time.set_ylim(0, top * 1.08)
    over_time.legend(loc='lower left', bbox_to_anchor=(0, 1.0), fontsize=8, markerscale=4,
                     frameon=False)
    figure.suptitle(title, color=INK, x=0.07, ha='left', fontsize=11)
    histogram.axvline(nominal_ms, color=INK, linewidth=0.8, linestyle='--')
    histogram.set_yscale('log')
    histogram.set_xlim(0, top * 1.08)
    histogram.set_xlabel('send to next send (ms), bins of 0.5 ms', color=INK)
    histogram.set_ylabel('intervals (log scale)', color=INK)
    figure.tight_layout()
    figure.savefig(path, dpi=130)
    plt.close(figure)


def main(argv=None):
    """Print the numbers of every tap and draw the png of the first one when asked."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('taps', nargs='+', help='csv files written by proxy_tap.py')
    parser.add_argument('--png', help='draw the first tap into this file (needs matplotlib)')
    parser.add_argument('--title', default='Serial turn: send to next send')
    parser.add_argument('--echo-timeout-ms', type=tap_frames.positive_number, default=60.0,
                        help='echo_timeout_ms of the driver (default 60)')
    parser.add_argument('--nominal-ms', type=tap_frames.positive_number, default=1000.0 / 30,
                        help='the control period, drawn as a line (default 33.3)')
    args = parser.parse_args(argv)
    status = 0
    for index, path in enumerate(args.taps):
        tap = tap_frames.read_tap(path)
        if len(tap.times(tap_frames.SEND_ANGLES)) < 2:
            print(f'{path}: fewer than two send_angles, no turn to time')
            status = 1
            continue
        print('\n'.join(report(path, tap, args.echo_timeout_ms)))
        if args.png and index == 0:
            plot(tap, args.title, args.nominal_ms, args.png)
            print(f'  plot: {args.png}')
    return status


if __name__ == '__main__':
    sys.exit(main())
