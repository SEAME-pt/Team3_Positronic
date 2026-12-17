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
#   #285, step 3: the jump of each joint when the safety supervisor's activate locks the arm
#   again (the way #286 and #287 lock it). The driver holds the serial port, so the poses come
#   from /joint_states under supervised.launch.py. A node that only listens: the last pose while
#   the supervisor is STOPPED, then the poses of the next 3 s once it leaves STOPPED, the
#   largest jump per joint in degrees, one row in the log of release_by_hand.py. The logic is
#   ActivateWatch in teach_check.py, tested there; this file is only the ROS around it. Document
#   the procedure of a try, so it can be read before the session.
r"""
The jump of each joint when the supervisor's activate locks the arm again (#285, step 3).

    python3 scripts/touch_by_hand/activate_jump.py --try 1

Why a node and not pymycobot: with the supervisor, the driver runs and holds the serial port.
The driver publishes /joint_states while the supervisor is inactive, so the pose before the
activate and the poses after it both come from there.

What it measures. It listens to /safety_supervisor/status (latched) and /joint_states, and
sends nothing. `before` is the last pose while the supervisor is STOPPED. The activate is the
first mode after that: RESUMING, where the hardware component is activated and the servos power
on, then MONITORING. So `before` must come from STOPPED, not from RESUMING: the jump may already
be in a pose of RESUMING. Every pose of the next --watch seconds (3 by default) is a sample. The
jump of a joint is its largest distance from `before` over the samples, in degrees (radians on
the topic, degrees only in this report). One row goes to log/teach_by_hand.csv: command lock,
variant activate, the try number, before, the six jumps and the largest. The go or no-go of #286
is on the largest of the three tries: go at 1 deg or less.

A try, on the Jetson (`make nano-shell` in each terminal, from /ws, ROS_DOMAIN_ID 17). Two
people: one with two hands on the links (never on the camera, its mount or the gripper), one at
the plug.

 1. Driver stopped. Arm at the start pose near home (not at rest: J3 is near its limit there,
    see the README), locked. Release the servos (damped), move the arm by hand, put it back at
    the start pose and hold it there:
        python3 -c "from pymycobot import MyCobot280; \
            m = MyCobot280('/dev/ttyTHS1', 1000000); m.release_all_servos(); m.close()"
 2. Terminal 1, the driver, started only now, after the release. A driver that was running
    while the arm was moved by hand resumed its old target on 10 Dec (J6, 16.1 deg,
    docs/03_verification/pose_error/README.md):
        ros2 launch positronic_bringup supervised.launch.py
    The supervisor is inactive and the hardware component too: the servos stay released and
    the arm is still held by hand.
 3. Terminal 2, the session, before the activate (bringup README, "Recording a session"):
        ros2 run positronic_bringup record_session.py --issue 285 --who <you> \
            --what "activate try <n>"
 4. On the laptop, same ROS_DOMAIN_ID, MoveIt and the mission node: the supervisor activates
    only with the heartbeat of an active mission node, and the node activates only with
    move_group (as in docs/03_verification/mission_chain/README.md):
        ros2 launch positronic_moveit_config move_group.launch.py use_sim_time:=false
        ros2 launch positronic_bringup mission.launch.py use_sim_time:=false
        ros2 lifecycle set /mission_node configure && ros2 lifecycle set /mission_node activate
    No goal is sent: nothing here asks the arm to move.
 5. Terminal 4, this script, before the activate: a ROS process that starts next to an active
    supervisor can halt the arm by itself. It prints "supervisor: STOPPED" and waits:
        python3 scripts/touch_by_hand/activate_jump.py --try <n>
 6. Any terminal, the arm still held at rest: the activate powers the servos on and locks:
        ros2 lifecycle set /safety_supervisor activate
 7. --watch seconds later the script prints the jump of each joint and the largest, and
    writes the row. Then stop the session (Ctrl+C), the mission node, move_group and the
    driver before the next try: the next release is again with the driver stopped.

When the try does not count, the script says why, writes no row and exits with 1:
- The supervisor was already past STOPPED when it started: there is no pose before the lock.
  Stop, release again, start over from 1.
- No pose arrived while STOPPED (the driver is not publishing /joint_states).
- The supervisor stopped or halted again during the watch: the poses may hold the halt, not
  only the lock. Its reason is on /safety_supervisor/status.
- Ctrl+C before the end of the watch.

Without the arm, in the dev container: `supervised.launch.py backend:=fake`, steps 4 to 7. The
fake arm does not move at the activate, so the jump is 0.00 on every joint.
"""

import argparse
import sys
from time import monotonic

from positronic_interfaces.msg import SafetyStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from teach_check import (ACTIVATE, ActivateWatch, arm_degrees, LOG, log_row, MODE_HALTING,
                         MODE_MONITORING, MODE_RESUMING, MODE_STOPPED, WATCH_S)

MODES = {MODE_STOPPED: 'STOPPED', MODE_RESUMING: 'RESUMING', MODE_MONITORING: 'MONITORING',
         MODE_HALTING: 'HALTING'}
# How often the node checks whether the watch is over, s.
CHECK_PERIOD_S = 0.1


class ActivateJump(Node):
    """Listen to the supervisor and /joint_states, and feed both to an ActivateWatch."""

    def __init__(self, watch_s):
        """Subscribe; the status is latched, so the current mode arrives at once."""
        super().__init__('activate_jump')
        self.watch = ActivateWatch(watch_s)
        self.mode = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SafetyStatus, '/safety_supervisor/status', self._on_status,
                                 latched)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 50)

    def _on_status(self, message):
        if message.mode != self.mode:
            print(f'supervisor: {MODES.get(message.mode, message.mode)} '
                  f'(reason {message.reason})', flush=True)
            if self.mode is None and message.mode == MODE_STOPPED:
                print('waiting: activate the supervisor now, the arm held at rest', flush=True)
        self.mode = message.mode
        self.watch.on_mode(message.mode, monotonic())

    def _on_joint_states(self, message):
        degrees = arm_degrees(message.name, message.position)
        if degrees is not None:
            self.watch.on_pose(degrees, monotonic())


def report(watch, try_n):
    """Print the jump of each joint and write the row; return the exit code, 0 or 1."""
    if watch.started_active:
        print('the supervisor was already active: no pose before the lock. Release again and '
              'start over', file=sys.stderr)
        return 1
    if watch.halted:
        print('the supervisor stopped or halted during the watch: this try does not count',
              file=sys.stderr)
        return 1
    jump = watch.jump()
    if jump is None:
        print('no pose on /joint_states while the supervisor was STOPPED: no jump',
              file=sys.stderr)
        return 1
    if not watch.samples:
        print('no pose on /joint_states after the activate: no jump', file=sys.stderr)
        return 1
    print(f'{len(watch.samples)} poses in {watch.watch_s:g} s after the activate')
    print('jump, deg: ' + ', '.join(f'J{j} {v:.2f}' for j, v in enumerate(jump, start=1))
          + f'; largest {max(jump):.2f}')
    log_row('lock', ACTIVATE, try_n, watch.before, jump)
    print(f'written to {LOG}')
    return 0


def parse(argv):
    """Return the command line: the try number and how long to watch."""
    parser = argparse.ArgumentParser(
        description="The jump of each joint at the safety supervisor's activate (#285).")
    parser.add_argument('--try', dest='try_n', type=int, default=1,
                        help='the number of this try, for the log (default 1)')
    parser.add_argument('--watch', dest='watch_s', type=float, default=WATCH_S,
                        help=f'seconds of poses after the activate (default {WATCH_S:g})')
    args = parser.parse_args(argv)
    if not args.watch_s > 0:
        parser.error(f'--watch must be more than 0, not {args.watch_s}')
    return args


def main(argv):
    """Listen until the watch is over, then report. Ctrl+C reports nothing."""
    args = parse(argv)
    rclpy.init()
    node = ActivateJump(args.watch_s)
    try:
        while not node.watch.done(monotonic()):
            rclpy.spin_once(node, timeout_sec=CHECK_PERIOD_S)
    except (KeyboardInterrupt, ExternalShutdownException):
        print('stopped before the end of the watch: no jump for this try', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return report(node.watch, args.try_n)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
