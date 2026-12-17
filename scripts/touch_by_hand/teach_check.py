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
#   #285: finish the draft of teach_check.py. Pure functions, no pymycobot and no ROS, so CI can
#   test them: the check of the 6 angles read before a send_angles (a list of 6 finite numbers
#   inside the URDF limits, nothing else), the drop of each joint after the release, the
#   largest jump of each joint after the lock, the rate of get_angles replies with the servos
#   released, and the go or no-go for #286 (go if the supervisor's activate jumped 1 deg or
#   less). Keep SPEED_SEND and REST_DEG of the draft; take the limits from the URDF.
# Follow-up prompt (step 3, the supervisor's activate):
#   The jump when the supervisor's activate locks the arm, read from /joint_states because the
#   driver holds the port. Pure parts here, the node in activate_jump.py, like trial.py and
#   common.py of scripts/fault: arm_degrees() takes the six arm joints of a JointState by name,
#   in degrees; ActivateWatch keeps the last pose while the supervisor is stopped (the servos
#   power on in RESUMING, before MONITORING), then the poses of the next watch_s seconds, and
#   says when the supervisor was already active or halted during the watch. Move the CSV log
#   of release_by_hand.py here so both scripts write the same file.
"""
The checks and the numbers of the release-and-lock spike (#285), without the arm.

Degrees everywhere, as pymycobot gives and takes them and as the README reports them. The
scripts that talk to the arm (release_by_hand.py with pymycobot, activate_jump.py with ROS) keep
their logic here, so CI tests it: nothing here imports pymycobot or ROS.
"""

import csv
from datetime import datetime
import math
import os

# The cap of send_angles for new motion: 30 is 45 deg/s (ADR 0008).
SPEED_SEND = 30

# The rest pose, REST_POSITIONS of positronic_bringup/scripts/thermal_park.py in degrees.
REST_DEG = [147.83, 0.87, -126.65, -16.08, -14.58, 107.88]

# The <limit> of each arm joint, J1 to J6, in mycobot_280_jn_gripper_camera.urdf, the URDF the
# driver checks its commands against. Kept in radians so they match the file to the digit.
LIMITS_RAD = [
    (-2.9321, 2.9321),
    (-2.4434, 2.4434),
    (-2.6179, 2.6179),
    (-2.6179, 2.6179),
    (-2.7052, 2.7925),
    (-3.14159, 3.14159),
]
LIMITS_DEG = [(math.degrees(lower), math.degrees(upper)) for lower, upper in LIMITS_RAD]

# Go for #286 if the supervisor's activate jumps this much or less, on every joint.
MAX_JUMP_DEG = 1.0

# The six arm joints, J1 to J6, as the URDF and /joint_states name them.
ARM_JOINTS = ('joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6')

# SafetyStatus.mode (positronic_interfaces/msg/SafetyStatus.msg). The activate goes STOPPED,
# RESUMING (the hardware is activated and the servos power on), then MONITORING.
MODE_STOPPED = 0
MODE_RESUMING = 1
MODE_MONITORING = 2
MODE_HALTING = 3

# How long the poses are watched after the activate, s: the lock is over well within it.
WATCH_S = 3.0

# Every try of drop and lock, one row each (release_by_hand.py and activate_jump.py).
LOG = os.path.join('log', 'teach_by_hand.csv')

# The three ways of locking again that #285 compares.
ACTIVATE = 'activate'
WAYS = (ACTIVATE, 'focus_all_servos', 'send_angles')


def valid_angles(reply):
    """
    Return the six angles of a get_angles reply as floats, or None if they must not be used.

    pymycobot answers -1, None or an empty list on a failure. Anything but a list or tuple of
    exactly six finite numbers, each inside its joint's limits (the limits included), is None.
    """
    if not isinstance(reply, (list, tuple)) or len(reply) != len(LIMITS_DEG):
        return None
    angles = []
    for value, (lower, upper) in zip(reply, LIMITS_DEG):
        # bool is an int in Python: True is not an angle.
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        if not math.isfinite(value) or not lower <= value <= upper:
            return None
        angles.append(float(value))
    return angles


def drop_deg(before, after):
    """Return how far each joint moved from `before` to `after`, signed, in degrees."""
    if len(before) != len(after):
        raise ValueError(f'{len(before)} angles before, {len(after)} after')
    return [a - b for b, a in zip(before, after)]


def largest_jump_deg(before, samples):
    """
    Return the largest move of each joint away from `before` over `samples`, in degrees.

    `before` is the pose read just before the lock, `samples` the poses read after it. None
    when there is no sample: a try without a reading after the lock has no jump to report.
    """
    if not samples:
        return None
    jumps = [0.0] * len(before)
    for sample in samples:
        if len(sample) != len(before):
            raise ValueError(f'{len(sample)} angles in a sample, {len(before)} before')
        for joint, (b, s) in enumerate(zip(before, sample)):
            jumps[joint] = max(jumps[joint], abs(s - b))
    return jumps


def reply_rate(replies, duration_s):
    """
    Return (valid replies per second, failed replies) of a run of get_angles.

    `replies` is every reply of the run, in order; one is valid when valid_angles() takes it.
    """
    if not duration_s > 0:
        raise ValueError(f'the run must last more than 0 s, not {duration_s}')
    valid = sum(1 for reply in replies if valid_angles(reply) is not None)
    return valid / duration_s, len(replies) - valid


def go_no_go(largest_by_way):
    """
    Return ('go' or 'no-go', the ways that stayed at MAX_JUMP_DEG or less) for #286.

    `largest_by_way` maps each way of WAYS to its largest jump in degrees, over every joint and
    every try. Go only when the supervisor's activate stayed at MAX_JUMP_DEG or less. A way
    with a NaN did not stay under it; a way missing from the map is a ValueError.
    """
    missing = [way for way in WAYS if way not in largest_by_way]
    if missing:
        raise ValueError(f'no number for {", ".join(missing)}')
    within = [way for way in WAYS if largest_by_way[way] <= MAX_JUMP_DEG]
    return ('go' if ACTIVATE in within else 'no-go'), within


def arm_degrees(names, positions):
    """
    Return the six arm joints of a JointState in degrees, J1 to J6, or None.

    The joints are taken by name, so their order in the message and other joints (the gripper)
    do not matter. None when one is missing, when there are fewer positions than names, or when
    a position is not finite.
    """
    if len(positions) < len(names):
        return None
    by_name = dict(zip(names, positions))
    if any(joint not in by_name for joint in ARM_JOINTS):
        return None
    values = [by_name[joint] for joint in ARM_JOINTS]
    if not all(math.isfinite(value) for value in values):
        return None
    return [math.degrees(value) for value in values]


class ActivateWatch:
    """
    The poses around the supervisor's activate: the last one before it and those just after.

    Feed it every supervisor mode (on_mode) and every pose (on_pose), with the time they
    arrived. `before` is the last pose while the supervisor was STOPPED: the servos power on in
    RESUMING, so a pose of RESUMING may already hold the jump. The activate is the first mode
    other than STOPPED. Then every pose of the next `watch_s` seconds is a sample.
    """

    def __init__(self, watch_s=WATCH_S):
        """Start with no mode and no pose."""
        self.watch_s = watch_s
        self.first_mode = None
        self.before = None
        self.activated_at = None
        self.samples = []
        # The supervisor stopped or halted again during the watch: the try does not count.
        self.halted = False

    @property
    def started_active(self):
        """Return whether the supervisor was already past STOPPED when the watch started."""
        return self.first_mode is not None and self.first_mode != MODE_STOPPED

    def on_mode(self, mode, now_s):
        """Take one supervisor mode, received at `now_s`."""
        if self.first_mode is None:
            self.first_mode = mode
        if self.started_active:
            return
        if self.activated_at is None:
            if mode != MODE_STOPPED:
                self.activated_at = now_s
        elif (mode in (MODE_STOPPED, MODE_HALTING)
              and now_s - self.activated_at <= self.watch_s):
            self.halted = True

    def on_pose(self, degrees, now_s):
        """Take one pose in degrees, received at `now_s`."""
        if self.first_mode != MODE_STOPPED:
            # No mode yet, or already active: there is no before to measure from.
            return
        if self.activated_at is None:
            self.before = degrees
        elif now_s - self.activated_at <= self.watch_s:
            self.samples.append(degrees)

    def done(self, now_s):
        """Return whether there is nothing more to wait for."""
        if self.started_active:
            return True
        return self.activated_at is not None and now_s - self.activated_at > self.watch_s

    def jump(self):
        """Return the largest jump of each joint in degrees, or None without a before."""
        if self.started_active or self.before is None:
            return None
        return largest_jump_deg(self.before, self.samples)


def append_csv(path, header, row):
    """Append `row` to the CSV at `path`, with `header` first when the file is new."""
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as file:
        writer = csv.writer(file)
        if new:
            writer.writerow(header)
        writer.writerow(row)


def log_row(command, variant, try_n, before, result, path=None):
    """Append one try to LOG: what ran, the pose before, the 6 results and the largest one."""
    append_csv(path or LOG,
               ['time', 'command', 'variant', 'try']
               + [f'before_j{j}' for j in range(1, 7)]
               + [f'result_j{j}' for j in range(1, 7)] + ['largest'],
               [datetime.now().isoformat(timespec='seconds'), command, variant, try_n]
               + [f'{a:.2f}' for a in before] + [f'{r:.2f}' for r in result]
               + [f'{max(abs(r) for r in result):.2f}'])
