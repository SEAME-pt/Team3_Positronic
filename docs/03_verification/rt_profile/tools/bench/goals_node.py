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

"""#124: send T2 goals from one persistent node, no new DDS participant per goal."""

# python3 goals_node.py --trajectory .../T2.yaml --period 23 --duration 600 --log goals.txt
#
# No T0: the arm must already rest at the first point of the trajectory (the T0 start pose),
# or arm_controller aborts the first goal on its path tolerance.
# It stops at the first goal that does not succeed and exits 1. On a timeout, Ctrl+C, SIGTERM or
# SIGHUP it cancels the running goal first, so the arm stops where it is, and logs whether the
# server accepted the cancel (the signals exit 130).
import argparse
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py import set_message_fields
import yaml

STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}
# Seconds to wait for the server's answer to a cancel, or for a late goal handle to cancel.
CANCEL_TIMEOUT = 5.0
# Seconds of one spin: a Ctrl+C is only seen between two spins (rclpy's own handler is off).
SPIN_SLICE = 0.1
# Set by SIGINT, SIGTERM and SIGHUP, read between two spins: rclpy is never interrupted half-way.
stop = []


def check_stop():
    """Raise KeyboardInterrupt here, between two spins, when a stop signal came."""
    if stop:
        raise KeyboardInterrupt


def wait(node, future, timeout, stoppable=True):
    """Spin until the future completes, return its result or None on timeout."""
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end:
        if stoppable:
            check_stop()
        rclpy.spin_until_future_complete(node, future, timeout_sec=SPIN_SLICE)
    if not future.done():
        return None
    return future.result()


def cancel(node, request):
    """Cancel the goal of this send request, return what became of it for the log."""
    handle = wait(node, request, CANCEL_TIMEOUT, stoppable=False)
    if handle is None:
        return 'no goal handle, the goal may still run'
    if not handle.accepted:
        return 'goal not accepted'
    response = wait(node, handle.cancel_goal_async(), CANCEL_TIMEOUT, stoppable=False)
    if response is None:
        return 'no answer, the goal may still run'
    if response.return_code == CancelGoal.Response.ERROR_GOAL_TERMINATED:
        return 'goal already ended'
    # rclpy servers answer a refused cancel with code 0 and no goal in goals_canceling.
    if response.return_code != CancelGoal.Response.ERROR_NONE or not response.goals_canceling:
        return f'refused (code {response.return_code}), the goal may still run'
    return 'accepted'


def send(node, client, goal, timeout, log, n):
    """
    Send goal n and return how it ended: succeeded, aborted, canceled, rejected or timeout.

    A goal still running at the timeout or on Ctrl+C is canceled first, and the answer to the
    cancel goes to the log.
    """
    request = client.send_goal_async(goal)
    try:
        handle = wait(node, request, timeout)
        if handle is not None and not handle.accepted:
            return 'rejected'
        if handle is not None:
            result = wait(node, handle.get_result_async(), timeout)
            if result is not None:
                return STATUS_NAMES.get(result.status, f'status {result.status}')
    except KeyboardInterrupt:
        log_cancel(log, n, cancel(node, request))
        raise
    log_cancel(log, n, cancel(node, request))
    return 'timeout'


def log_cancel(log, n, outcome):
    """Write what became of the cancel of goal n to the log and to stderr."""
    log.write(f'cancel {n} {outcome} {time.time():.9f}\n')
    print(f'cancel of goal {n}: {outcome}', file=sys.stderr)


def run(node, client, goal, args, log):
    """Send the goal every period until the duration ends, stop at the first that fails."""
    n = 0
    start = time.monotonic()
    try:
        while n * args.period < args.duration:
            while time.monotonic() < start + n * args.period:
                check_stop()
                time.sleep(min(SPIN_SLICE, max(0.0, start + n * args.period - time.monotonic())))
            check_stop()
            n += 1
            log.write(f'goal {n} T2 {time.time():.9f}\n')
            status = send(node, client, goal, args.timeout, log, n)
            log.write(f'result {n} status {status} {time.time():.9f}\n')
            if status != 'succeeded':
                print(f'goal {n} {status}: stopping', file=sys.stderr)
                return 1
        return 0
    except KeyboardInterrupt:
        log.write(f'goals_node interrupted at goal {n}\n')
        print(f'interrupted at goal {n}', file=sys.stderr)
        return 130
    finally:
        log.write(f'goals_node end goals {n}\n')


def main():
    """Read the arguments, wait for arm_controller and run the goals; return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trajectory', required=True,
                        help='goal yaml, as ros2 action send_goal takes it')
    parser.add_argument('--period', type=float, default=23.0, help='seconds between two goals')
    parser.add_argument('--duration', type=float, default=600.0, help='seconds to keep sending')
    parser.add_argument('--timeout', type=float, default=60.0, help='seconds to wait for a result')
    parser.add_argument('--log', required=True, help='file for the send and result lines')
    args = parser.parse_args()

    goal = FollowJointTrajectory.Goal()
    with open(args.trajectory) as handle:
        set_message_fields(goal, yaml.safe_load(handle))

    # rclpy's own handler shuts the context down on Ctrl+C, so the cancel could not be sent. A
    # KeyboardInterrupt raised inside rclpy can come out as another exception and skip the cancel,
    # so the handlers only set the flag. SIGTERM (kill, docker stop) and SIGHUP (closed terminal,
    # dropped ssh) act as Ctrl+C.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, lambda _signum, _frame: stop.append(True))
    node = rclpy.create_node('goals_node_124')
    client = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    try:
        # Short waits, so a Ctrl+C before the server shows up is seen at once, not after 15 s.
        end = time.monotonic() + 15.0
        while not client.wait_for_server(timeout_sec=SPIN_SLICE):
            check_stop()
            if time.monotonic() >= end:
                print('no action server', file=sys.stderr)
                return 1
        with open(args.log, 'a', buffering=1) as log:
            return run(node, client, goal, args, log)
    except KeyboardInterrupt:
        return 130
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
