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

"""
Send one joint goal to move_group, plan and execute, as the RViz Joints tab did in #41 (#160).

    python3 moveit_joint_goal.py 0 15 15 30 30 -50          # goal 2 of #41, degrees J1..J6
    python3 moveit_joint_goal.py 110 50 50 -30 -30 60 --label pose1

The goal goes to move_group's /move_action for the `arm` group, planned and executed, with the
velocity and acceleration scaling of joint_limits.yaml (0.3 and 0.2) unless --velocity or
--acceleration say otherwise. move_group sends the plan to arm_controller, so the trajectory is
MoveIt's (time-parameterised), not a straight one: this is the run that aborted on J5 in #41.

It prints the MoveIt error code (1 = success; -4 = CONTROL_FAILED, the JTC aborted the
execution) and how long it took, and adds one line to log/moveit_joint_goal.csv with --label.
Run it where move_group's action is reachable (the laptop, next to move_group). It moves the
arm: bench clear, one person at the plug. It asks before it sends; Ctrl+C during the move
cancels the goal.
"""

import argparse
import csv
import datetime
import math
import os
import sys
import time

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import rclpy
from rclpy.action import ActionClient

JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
          'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']
GROUP = 'arm'
# How close each joint must end to its goal for MoveIt's goal check, rad (about 0.6 deg).
TOLERANCE_RAD = 0.01
LOG = os.path.join('log', 'moveit_joint_goal.csv')
CODES = {value: name for name, value in vars(MoveItErrorCodes).items()
         if name.isupper() and isinstance(value, int)}


def build_goal(degrees, velocity, acceleration):
    """Return a MoveGroup goal that plans and executes the six joint positions in `degrees`."""
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = GROUP
    request.num_planning_attempts = 1
    request.allowed_planning_time = 5.0
    request.max_velocity_scaling_factor = velocity
    request.max_acceleration_scaling_factor = acceleration
    constraints = Constraints()
    for name, value in zip(JOINTS, degrees):
        joint = JointConstraint()
        joint.joint_name = name
        joint.position = math.radians(value)
        joint.tolerance_above = TOLERANCE_RAD
        joint.tolerance_below = TOLERANCE_RAD
        joint.weight = 1.0
        constraints.joint_constraints.append(joint)
    request.goal_constraints = [constraints]
    goal.planning_options.plan_only = False
    return goal


def main():
    """Send the goal, wait for the result, log it; exit 0 only on MoveIt success."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('degrees', type=float, nargs=6, help='J1 to J6, degrees')
    parser.add_argument('--velocity', type=float, default=0.3)
    parser.add_argument('--acceleration', type=float, default=0.2)
    parser.add_argument('--label', default='')
    args = parser.parse_args()
    if not (0.0 < args.velocity <= 1.0 and 0.0 < args.acceleration <= 1.0):
        sys.exit('--velocity and --acceleration must be in (0, 1]')

    rclpy.init()
    node = rclpy.create_node('moveit_joint_goal')
    client = ActionClient(node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=20.0):
        sys.exit('no /move_action: is move_group running, on the same ROS_DOMAIN_ID?')

    print(f'Goal {args.degrees} deg, velocity {args.velocity}, acceleration {args.acceleration}. '
          f'Label: {args.label}')
    try:
        input('Bench clear, one person at the plug? Enter sends, Ctrl+C gives up. ')
    except (EOFError, KeyboardInterrupt):
        sys.exit('\nnothing was sent')

    start = time.monotonic()
    send = client.send_goal_async(build_goal(args.degrees, args.velocity, args.acceleration))
    rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
    handle = send.result()
    if handle is None or not handle.accepted:
        sys.exit('move_group refused the goal')
    result_future = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=120.0)
    except KeyboardInterrupt:
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        sys.exit('\ncancelled')
    seconds = time.monotonic() - start
    result = result_future.result()
    if result is None:
        sys.exit('no result from move_group in 120 s')
    code = result.result.error_code.val
    planned = result.result.planned_trajectory.joint_trajectory
    duration = planned.points[-1].time_from_start if planned.points else None
    plan_s = duration.sec + duration.nanosec * 1e-9 if duration else float('nan')
    print(f'MoveIt error code {code} ({CODES.get(code, "?")}), {seconds:.1f} s in all, '
          f'plan {plan_s:.1f} s')

    os.makedirs('log', exist_ok=True)
    new = not os.path.exists(LOG)
    with open(LOG, 'a', newline='') as file:
        writer = csv.writer(file)
        if new:
            writer.writerow(['date', 'label', 'goal_deg', 'velocity', 'acceleration',
                             'error_code', 'error_name', 'seconds', 'plan_s'])
        writer.writerow([datetime.datetime.now().strftime('%Y%m%d_%H%M%S'), args.label,
                         ' '.join(f'{v:g}' for v in args.degrees), args.velocity,
                         args.acceleration, code, CODES.get(code, '?'), f'{seconds:.1f}',
                         f'{plan_s:.1f}'])
    node.destroy_node()
    rclpy.shutdown()
    return 0 if code == MoveItErrorCodes.SUCCESS else 1


if __name__ == '__main__':
    sys.exit(main())
