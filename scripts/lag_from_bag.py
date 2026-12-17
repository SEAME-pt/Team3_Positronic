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
#   #261: write scripts/lag_from_bag.py, a command-line tool (not a ROS node) that reads one or
#   more rosbag2 bags recorded by record_session.py and prints how far each arm joint lagged its
#   trajectory in every move. Read /arm_controller/controller_state (control_msgs
#   JointTrajectoryControllerState), /mission/heartbeat and /safety_supervisor/status
#   (positronic_interfaces) with rosbag2_py; refuse a bag without the controller state.
#   - Lag = (reference - feedback) * sign(reference velocity), per joint in the order of
#     ARM_JOINTS; positive means behind. No lag when |reference velocity| < 1e-6 rad/s (at rest
#     the controller reports about 7e-16, not 0) or when a value is not finite.
#   - A move is a stretch where any joint's reference velocity is 1e-6 rad/s or more; it ends at
#     the first sample where none is, or at the end of the bag.
#   - Per move and joint: the peak lag and the travel of the reference, in degrees, '-' for a
#     joint that did not move, and * when |reference - feedback| went over (not equal to) the
#     joint's trajectory tolerance in src/positronic_bringup/config/jetson_controllers.yaml.
#   - Per move, aborted: 'yes' if the heartbeat goes to ERROR from the move's start until the
#     next move starts (a goal tolerance abort comes goal_time after the end), 'stop' if it goes
#     to STOPPED, 'no' if it was MOVING and did neither, '?' if it was never MOVING or was in
#     ERROR already.
#   - For the first move after each activate (status mode MONITORING, at its stamp): the time
#     from the first change of the reference to the first sample where a joint's feedback is
#     more than 0.3 deg from where it was, and the joint that moved most.
#   Keep the parts that compute (lag, moves, peaks, aborted, start delay, the report lines) apart
#   from the bag reading, so they can be unit-tested without ROS. Print an error to stderr and go
#   on with the next bag; exit 1 if a bag failed, 2 without arguments; --help prints the module
#   docstring.

"""
Lag of each joint per move, and the start delay after an activate, from a session bag (#261).

    python3 scripts/lag_from_bag.py bags/<date>_<time>_issue-261/bag [more bags]

Reads /arm_controller/controller_state, /mission/heartbeat and /safety_supervisor/status, the
topics of record_session.py. Needs ROS 2 sourced, and positronic_interfaces for the last two.

Lag = (reference - feedback) * sign(reference velocity): positive means the joint is behind its
trajectory. A sample where |reference velocity| < VEL_EPS has no lag. A move is a stretch where
some joint's reference velocity is VEL_EPS or more: it ends at the first sample where none is.
Per move:
  - per joint, the peak lag and the travel of the reference, in degrees, with * when the joint's
    |reference - feedback| went over its path tolerance in jetson_controllers.yaml (the
    controller aborts on > only);
  - aborted: yes when /mission/heartbeat goes to ERROR after the move starts and before the next
    one starts (a goal tolerance abort comes goal_time after the end), no when the mission was
    MOVING and did not, stop when it went to STOPPED (a halt), ? when the move was not the
    mission's (a move from RViz or from another client) or the mission was in ERROR already.
For the first move after each activate (the supervisor going to MONITORING, at the stamp of its
status): the time from the first change of the reference to the first sample where any joint's
feedback is more than MOVED_DEG from where it was, and which joint that is. The reference's first
change is the controller taking the trajectory: the samples come at about 30 Hz, so the times are
to about 0.03 s.
"""

import datetime
import math
import os
import sys

import yaml

ARM_JOINTS = (
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
)

STATE_TOPIC = '/arm_controller/controller_state'
HEARTBEAT_TOPIC = '/mission/heartbeat'
STATUS_TOPIC = '/safety_supervisor/status'
STATE_MOVING = 2      # positronic_interfaces/msg/Heartbeat.msg
STATE_STOPPED = 3
STATE_ERROR = 4
MODE_MONITORING = 2   # positronic_interfaces/msg/SafetyStatus.msg

# rad/s. At rest the controller's reference velocities are up to 7e-16, not 0 (49 bags of #160
# and #232). A sample where every joint is below this is at rest.
VEL_EPS = 1e-6
# A joint has moved once its feedback is this far from the start: more than three steps of the
# position reading, about 0.09 deg each in the bags of #232.
MOVED_DEG = 0.3

HERE = os.path.dirname(os.path.abspath(__file__))
TOLERANCES_FILE = os.path.join(HERE, '..', 'src', 'positronic_bringup', 'config',
                               'jetson_controllers.yaml')


def finite(*values):
    """Return True when every value is a finite number."""
    return all(v is not None and math.isfinite(v) for v in values)


def lag(reference, feedback, velocity):
    """Return (reference - feedback) * sign(velocity): None at velocity 0 or a non-finite value."""
    if not finite(reference, feedback, velocity) or abs(velocity) < VEL_EPS:
        return None
    return reference - feedback if velocity > 0.0 else feedback - reference


def load_tolerances(path=TOLERANCES_FILE):
    """Return the path tolerance of each arm joint in rad, from arm_controller's constraints."""
    with open(path, encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    try:
        constraints = cfg['arm_controller']['ros__parameters']['constraints']
        return [float(constraints[name]['trajectory']) for name in ARM_JOINTS]
    except (KeyError, TypeError) as exc:
        raise ValueError(f'{path}: no trajectory tolerance for {exc}') from None


def check_topics(types, path):
    """Raise ValueError when the bag at `path` has no controller state to read."""
    if STATE_TOPIC not in types:
        raise ValueError(f'{path}: no {STATE_TOPIC} in the bag')


def collect(records):
    """
    Sort the messages of a bag into samples, heartbeats and activations.

    `records` yields (topic, message, t) with t the receive time in seconds. Samples are
    (t, reference, feedback, velocity) in the order of ARM_JOINTS, rad and rad/s.
    """
    samples, heartbeats, activations = [], [], []
    for topic, msg, t in records:
        if topic == HEARTBEAT_TOPIC:
            heartbeats.append((t, msg.state))
        elif topic == STATUS_TOPIC:
            stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            if msg.mode == MODE_MONITORING and stamp not in activations:
                activations.append(stamp)
        elif topic == STATE_TOPIC:
            names = list(msg.joint_names)
            if not all(n in names for n in ARM_JOINTS):
                continue
            idx = [names.index(n) for n in ARM_JOINTS]
            ref = [msg.reference.positions[i] for i in idx]
            fb = [msg.feedback.positions[i] for i in idx]
            vel = msg.reference.velocities
            if len(vel) != len(names):
                raise ValueError(f'{STATE_TOPIC}: a reference without velocities')
            samples.append((t, ref, fb, [vel[i] for i in idx]))
    return samples, heartbeats, sorted(activations)


def moves(samples):
    """Return (first, last) of each move: the sample at rest before it and the one after it."""
    out, first = [], None
    for k in range(1, len(samples)):
        moving = any(abs(v) >= VEL_EPS for v in samples[k][3])
        if moving and first is None:
            first = k - 1
        elif not moving and first is not None:
            out.append((first, k))
            first = None
    if first is not None:
        out.append((first, len(samples) - 1))
    return out


def peaks(samples, first, last):
    """Return per joint (peak lag in rad or None, peak |reference - feedback| in rad or None)."""
    out = []
    for j in range(len(ARM_JOINTS)):
        lags, errors = [], []
        for t, ref, fb, vel in samples[first + 1:last + 1]:
            value = lag(ref[j], fb[j], vel[j])
            if value is not None:
                lags.append(value)
            if finite(ref[j], fb[j]):
                errors.append(abs(ref[j] - fb[j]))
        out.append((max(lags) if lags else None, max(errors) if errors else None))
    return out


def aborted(heartbeats, start, end, next_start):
    """
    Return 'yes', 'stop', 'no' or '?' for the move from `start`.

    'yes' if the mission goes to ERROR before the next move starts, 'stop' if it goes to STOPPED
    (a halt, /mission/stop), 'no' if it was MOVING and did neither. '?' when the move was not
    the mission's (no heartbeat MOVING during it, as for a move sent from RViz) or the mission
    was in ERROR already.
    """
    before = [state for t, state in heartbeats if t < start]
    if before and before[-1] == STATE_ERROR:
        return '?'
    window = [state for t, state in heartbeats if start <= t < next_start]
    if STATE_ERROR in window:
        return 'yes'
    if STATE_STOPPED in window:
        return 'stop'
    during = [state for t, state in heartbeats if start <= t <= end]
    return 'no' if STATE_MOVING in during else '?'


def start_delay(samples, first, last):
    """Return (seconds, joint) from the first change of the reference to the first joint moving."""
    start_t = samples[first + 1][0]
    origin = samples[first][2]
    threshold = math.radians(MOVED_DEG)
    for t, ref, fb, vel in samples[first + 1:last + 1]:
        moved = [j for j in range(len(ARM_JOINTS))
                 if finite(fb[j], origin[j]) and abs(fb[j] - origin[j]) > threshold]
        if moved:
            j = max(moved, key=lambda i: abs(fb[i] - origin[i]))
            return t - start_t, j
    return None


def first_after(activations, spans, samples):
    """Return [(activation, move number)] for the first move that starts after each activate."""
    out = []
    for act, following in zip(activations, activations[1:] + [math.inf]):
        for m, (first, _) in enumerate(spans):
            if act <= samples[first + 1][0] < following:
                out.append((act, m))
                break
    return out


def clock(t):
    """Return the local time of t, to the hundredth of a second."""
    return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4]


def degrees_or_dash(value, error, tolerance):
    """Return a lag in degrees, with * when the error went over the tolerance."""
    if value is None:
        return '-'
    mark = '*' if error is not None and error > tolerance else ''
    return f'{math.degrees(value):.2f}{mark}'


def report(samples, heartbeats, activations, tolerances):
    """Return the lines printed for one bag."""
    spans = moves(samples)
    if not spans:
        return ['no moves: the reference never changes']
    joints = range(len(ARM_JOINTS))
    lines = ['path tolerance (deg): ' + ', '.join(
        f'J{j + 1} {math.degrees(tolerances[j]):.2f}' for j in joints)
        + '; per joint: peak lag/travel of the reference, deg; * = |reference - feedback| over it',
        'move  start        s      ' + '  '.join(f'{f"J{j + 1}":>11}' for j in joints)
        + '  aborted']
    starts = [samples[first + 1][0] for first, _ in spans] + [math.inf]
    for m, (first, last) in enumerate(spans):
        t0, t1 = starts[m], samples[last][0]
        per_joint = peaks(samples, first, last)
        cells = [degrees_or_dash(*per_joint[j], tolerances[j])
                 + f'/{math.degrees(samples[last][1][j] - samples[first][1][j]):.0f}'
                 for j in joints]
        result = aborted(heartbeats, t0, t1, starts[m + 1])
        lines.append(f'{m:>4}  {clock(t0)}  {t1 - t0:5.1f}  '
                     + '  '.join(f'{c:>11}' for c in cells) + f'  {result}')
    lines.append('first move after an activate:')
    found = first_after(activations, spans, samples)
    if not activations:
        lines.append(f'  no activate in the bag ({STATUS_TOPIC} never MONITORING)')
    for act, m in found:
        delay = start_delay(samples, *spans[m])
        what = ('no joint moved' if delay is None
                else f'first joint moving after {delay[0]:.2f} s (J{delay[1] + 1})')
        lines.append(f'  activate {clock(act)}, move {m}: {what}')
    return lines


def read_bag(path):
    """Return collect() of the bag at `path`. Raises ValueError when it cannot be read."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    except RuntimeError as exc:
        raise ValueError(f'{path}: {exc}') from None
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    check_topics(types, path)
    wanted = [t for t in (STATE_TOPIC, HEARTBEAT_TOPIC, STATUS_TOPIC) if t in types]
    try:
        classes = {t: get_message(types[t]) for t in wanted}
    except (ImportError, AttributeError, ValueError) as exc:
        raise ValueError(f'{path}: {exc}: source the workspace') from None
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))

    def records():
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            yield topic, deserialize_message(data, classes[topic]), stamp * 1e-9

    return collect(records())


def main(argv=None):
    """Print the report of each bag. Exit code 1 if a bag could not be read."""
    args = sys.argv[1:] if argv is None else argv
    if not args or args[0] in ('-h', '--help'):
        print(__doc__)
        return 0 if args else 2
    tolerances = load_tolerances()
    failed = False
    for path in args:
        print(path)
        try:
            print('\n'.join(report(*read_bag(path), tolerances)))
        except ValueError as exc:
            print(f'error: {exc}', file=sys.stderr)
            failed = True
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
