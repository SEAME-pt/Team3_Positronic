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

"""Halts and the largest gaps of each #259 trial, from the bag of record_session.py."""

# In the dev container, with the workspace sourced (it reads SafetyStatus):
#
#     python3 halts_and_gaps.py bags/<session> bags/259_jetson.csv bags/259_laptop.csv
#
# The CSV files are the rows of run_commands.py. One line per trial (the window and which
# trials count: README):
#
#   mode      the supervisor's mode when the trial started
#   halt      the reason of every halt (into HALTING, or MONITORING straight to STOPPED) in
#             the window, or '-'
#   dyn_ms    largest gap between two /dynamic_joint_states messages, by the time the bag
#             received them: what the supervisor's fault watchdog sees (200 ms)
#   hb_ms     largest gap between two /mission/heartbeat messages, as received (300 ms). The
#             supervisor also ignores heartbeats while another node publishes there (#209):
#             a HEARTBEAT_LOST halt with a small hb_ms is that, its log says so
#
# A gap counts for a window when it overlaps it. A stream that stops counts until the end of
# the bag. Then the same for every gap while MONITORING and outside every window: the
# comparison without a command, from the same session. The bag is recorded on the Jetson and
# the laptop rows use the laptop's clock: valid only with NTP active on both (timedatectl), the
# windows move by the offset.

import csv
import math
import os
import sys

import run_commands

DYNAMIC = '/dynamic_joint_states'
STATUS = '/safety_supervisor/status'
HEARTBEAT = '/mission/heartbeat'
NS_PER_S = 1_000_000_000
# SafetyStatus.msg.
MODE_STOPPED = 0
MODE_MONITORING = 2
MODE_HALTING = 3
MODES = {0: 'STOPPED', 1: 'RESUMING', 2: 'MONITORING', 3: 'HALTING'}
REASONS = {
    0: 'NONE', 1: 'STOP_SERVICE', 2: 'HEARTBEAT_LOST', 3: 'DRIVER_FAULT',
    4: 'FAULT_DATA_LOST', 5: 'DEACTIVATED', 6: 'RESUME_FAILED',
}
# Halts a person asks for, not the command: not counted as a trial's halt.
ASKED = {'STOP_SERVICE', 'DEACTIVATED'}


def read_trials(lines):
    """
    Return the trials of run_commands.py rows: dicts with start_ns and end_ns added.

    Raises ValueError on a missing column, a time that is not a finite number, or an end
    before its start.
    """
    reader = csv.DictReader(lines)
    missing = set(run_commands.COLUMNS) - set(reader.fieldnames or ())
    if missing:
        raise ValueError(f'missing columns: {", ".join(sorted(missing))}')
    trials = []
    for line, row in enumerate(reader, start=2):
        try:
            start, end = float(row['start_s']), float(row['end_s'])
        except (TypeError, ValueError):
            start = end = math.nan
        if not (math.isfinite(start) and math.isfinite(end)) or end < start:
            raise ValueError(f'line {line}: start {row["start_s"]}, end {row["end_s"]}')
        trials.append(dict(row, start_ns=round(start * NS_PER_S), end_ns=round(end * NS_PER_S)))
    return sorted(trials, key=lambda trial: trial['start_ns'])


# After the command ends. On Fast DDS the pauses came up to 4.1 s after the command started
# (pauses.md, #124), and the end comes after the start, so 5 s covers them.
AFTER_S = 5.0


def gaps(times, bag_end):
    """Return (from, to) of each gap of a stream, the last one up to the end of the bag."""
    points = list(times)
    if points and bag_end > points[-1]:
        points.append(bag_end)
    return list(zip(points, points[1:]))


def overlaps(gap, span):
    """Return True when the gap (from, to) and the span (start, end) share some time."""
    return gap[0] < span[1] and gap[1] > span[0]


def largest_ms(spans):
    """Return the longest of (from, to) spans in ms, or None for none."""
    return max(((to - since) / 1e6 for since, to in spans), default=None)


def mode_at(statuses, t_ns):
    """Return the mode of the last status received at or before t_ns, or None before any."""
    mode = None
    for received, status_mode, _ in statuses:
        if received > t_ns:
            break
        mode = status_mode
    return mode


def halts(statuses):
    """Return (received, reason name) of every halt, a lost HALTING included."""
    found, before = [], None
    for received, mode, reason in statuses:
        # The status keeps only its last message: STOPPED straight after MONITORING is a halt
        # whose HALTING the bag did not get.
        lost = mode == MODE_STOPPED and before == MODE_MONITORING
        if (mode == MODE_HALTING and before != MODE_HALTING) or lost:
            found.append((received, REASONS.get(reason, str(reason))))
        before = mode
    return found


def analyse(trials, bag):
    """
    Return (one dict per trial, the comparison outside every window).

    `trials` come from read_trials(). `bag` has 'dynamic' [received], 'heartbeat' [received],
    'status' [(received, mode, reason)], each in the order received, and 'end', the last
    reception in the bag. Times in ns.
    """
    dynamic = gaps(bag['dynamic'], bag['end'])
    heartbeat = gaps(bag['heartbeat'], bag['end'])
    stops = halts(bag['status'])
    # The command, then AFTER_S after it.
    windows = [(trial['start_ns'], trial['end_ns'] + round(AFTER_S * NS_PER_S))
               for trial in trials]

    rows = []
    for trial, span in zip(trials, windows):
        mode = mode_at(bag['status'], trial['start_ns'])
        rows.append({
            'machine': trial['machine'], 'trial': trial['trial'], 'command': trial['command'],
            'exit_code': trial['exit_code'], 'mode': MODES.get(mode, str(mode)),
            # A failed command reached nobody, and a window the bag does not cover was not seen.
            'counts': (mode == MODE_MONITORING and trial['exit_code'] == '0'
                       and span[1] <= bag['end']),
            'halts': [reason for at, reason in stops if span[0] <= at <= span[1]],
            'dyn_ms': largest_ms(gap for gap in dynamic if overlaps(gap, span)),
            'hb_ms': largest_ms(gap for gap in heartbeat if overlaps(gap, span)),
        })

    def outside(gap):
        return (not any(overlaps(gap, span) for span in windows)
                and mode_at(bag['status'], gap[0]) == MODE_MONITORING)

    # Only gaps between two messages: the open one at the end is the session ending.
    baseline = {
        'dyn_ms': largest_ms(gap for gap in dynamic[:len(bag['dynamic']) - 1] if outside(gap)),
        'hb_ms': largest_ms(gap for gap in heartbeat[:len(bag['heartbeat']) - 1]
                            if outside(gap)),
        'halts': [reason for at, reason in stops
                  if not any(span[0] <= at <= span[1] for span in windows)],
    }
    return rows, baseline


def ms(value):
    """Return a gap for the table: one decimal, or '-' for none."""
    return '-' if value is None else f'{value:.1f}'


def report(rows, baseline):
    """Return the report's lines: one per trial, then the totals."""
    lines = [f'{"machine":<16} {"trial":>5} {"command":<38} {"exit":>7} {"mode":<10} '
             f'{"dyn_ms":>8} {"hb_ms":>8}  halt']
    for row in rows:
        lines.append(
            f'{row["machine"]:<16} {row["trial"]:>5} {row["command"]:<38} '
            f'{row["exit_code"]:>7} {row["mode"]:<10} {ms(row["dyn_ms"]):>8} '
            f'{ms(row["hb_ms"]):>8}  {",".join(row["halts"]) or "-"}')
    counted = [row for row in rows if row['counts']]
    halted = [row for row in counted if set(row['halts']) - ASKED]
    lines.append('')
    lines.append(f'trials counted: {len(counted)} of {len(rows)}, with a halt: {len(halted)}')
    for row in halted:
        lines.append(f'  halt: {row["machine"]} trial {row["trial"]} {row["command"]}: '
                     f'{",".join(row["halts"])}')
    # Left out of the count and of the halts outside the trials.
    for row in rows:
        if not row['counts'] and set(row['halts']) - ASKED:
            lines.append(f'  halt in a trial not counted: {row["machine"]} trial {row["trial"]} '
                         f'{row["command"]}: {",".join(row["halts"])}')
    lines.append(f'largest gap in those trials: {DYNAMIC} '
                 f'{ms(largest(row["dyn_ms"] for row in counted))} ms, '
                 f'{HEARTBEAT} {ms(largest(row["hb_ms"] for row in counted))} ms')
    lines.append(f'MONITORING outside the trials: {DYNAMIC} {ms(baseline["dyn_ms"])} ms, '
                 f'{HEARTBEAT} {ms(baseline["hb_ms"])} ms; '
                 f'halts outside the trials: {",".join(baseline["halts"]) or "none"}')
    return lines


def largest(values):
    """Return the largest value that is not None, or None."""
    return max((value for value in values if value is not None), default=None)


def read_bag(folder):
    """Return the bag of a session folder (or a bag folder) as analyse() takes it."""
    # Imported here so the functions above are unit-tested without ROS 2.
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message

    path = os.path.join(folder, 'bag') if os.path.isdir(os.path.join(folder, 'bag')) else folder
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    for topic in (DYNAMIC, STATUS):
        if topic not in types:
            raise ValueError(f'{path}: no {topic} in the bag')
    status_type = get_message(types[STATUS])
    bag = {'dynamic': [], 'heartbeat': [], 'status': [], 'end': 0}
    while reader.has_next():
        topic, data, received = reader.read_next()
        bag['end'] = max(bag['end'], received)
        if topic == DYNAMIC:
            bag['dynamic'].append(received)
        elif topic == HEARTBEAT:
            bag['heartbeat'].append(received)
        elif topic == STATUS:
            status = deserialize_message(data, status_type)
            bag['status'].append((received, status.mode, status.reason))
    return bag


def main(argv=None):
    """Read the bag and the rows, print the report."""
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) < 2:
        print(__doc__.strip(), file=sys.stderr)
        print('usage: halts_and_gaps.py <session or bag folder> <rows.csv> [<rows.csv> ...]',
              file=sys.stderr)
        return 2
    try:
        trials = []
        for path in argv[1:]:
            with open(path, newline='', encoding='utf-8') as lines:
                trials += read_trials(lines)
        if not trials:
            raise ValueError('no trial in the CSV files')
        bag = read_bag(argv[0])
    except (OSError, RuntimeError, ValueError) as error:
        print(f'halts_and_gaps: {error}', file=sys.stderr)
        return 2
    print('\n'.join(report(*analyse(trials, bag))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
