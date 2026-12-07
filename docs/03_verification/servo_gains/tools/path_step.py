#!/usr/bin/env python3
"""
One move of all six joints, from pose A to pose B and back, with a hold at each end (#160).

    python3 path_step.py --a J1 .. J6 --b J1 .. J6 [--speed 15] [--hold 15] [--runs 1]
                         [--enter J1,..,J6 ..] [--leave J1,..,J6 ..] [--label TEXT]

Poses in degrees. The arm must stand at --a (2 deg). Every joint goes in a straight line from A
to B in the same time, set by the joint that moves most at --speed deg/s, holds --hold s, comes
back the same way and holds again. For each joint and leg it measures what joint_step.py
measures (breakaway, peak, rest, overshoot, slips) and writes one line to
log/path_step_summary.csv; the feedback of all six goes to log/path_step_<time>.csv.
Run it from /ws next to joint_step.py, with the supervised driver up (load_relief:=false).
--runs repeats the move in this one process, so the arm does not wait at A while Python starts
again (5 to 8 s on the Nano, 7 Dec). After each run it prints the servo temperatures and stops
at 55 degC. Ctrl+C cancels the goal: arm_controller then holds the arm.
"""
import argparse
import csv
import datetime
import math
import os
import sys

import joint_step as js
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from control_msgs.action import FollowJointTrajectory
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from trajectory_msgs.msg import JointTrajectoryPoint

SUMMARY = os.path.join('log', 'path_step_summary.csv')
MAX_C = 55.0
HEADER = ['date', 'label', 'joint', 'move', 'deg', 'speed_deg_s', 'breakaway_deg', 'peak_deg',
          'rest_deg', 'overshoot_deg', 'slips', 'result']


class PathStep(js.JointStep):
    """joint_step's node, keeping the feedback of all six joints and the servo temperatures."""

    def __init__(self, index):
        super().__init__(index)
        self.temps = {}
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)

    def _on_diagnostics(self, message):
        # The driver's temperature_c/<joint> values (diag_temps.py reads the same).
        for status in message.status:
            for item in status.values:
                if item.key.startswith('temperature_c/'):
                    try:
                        self.temps[item.key[len('temperature_c/'):]] = float(item.value)
                    except ValueError:
                        pass

    def _on_feedback(self, message):
        feedback = message.feedback
        stamp = feedback.header.stamp.sec + feedback.header.stamp.nanosec * 1e-9
        if self.first_stamp is None:
            self.first_stamp = stamp
        self.samples.append([round(stamp - self.first_stamp, 4)] + [
            round(math.degrees(value), 4)
            for value in list(feedback.desired.positions) + list(feedback.actual.positions)])


def check(node, a, b):
    """Exit unless the arm stands at A, load_relief is off and both poses are inside the limits."""
    node.listen()
    if node.pose is None or node.urdf is None:
        sys.exit('no /joint_states or /robot_description: is the driver launch running?')
    limits, relief = js.read_description(node.urdf)
    if relief is None or relief.strip() != 'false':
        sys.exit('the driver runs with load_relief on: launch it with load_relief:=false')
    away = [f'J{n} {math.degrees(s) - w:+.1f}' for n, (s, w) in enumerate(zip(node.pose, a), 1)
            if abs(math.degrees(s) - w) > js.POSE_DEG]
    if away:
        sys.exit(f'more than {js.POSE_DEG:.0f} deg from --a ({", ".join(away)}): nothing was sent')
    for pose in (a, b):
        for name, value in zip(js.JOINTS, pose):
            lower, upper = limits[name]
            if not lower <= math.radians(value) <= upper:
                sys.exit(f'{name} at {value:+.1f} deg is outside its limits: nothing was sent')


def goal_for(a, b, move_s, hold_s):
    """Out to B, hold, back to A, hold."""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = js.JOINTS
    for pose, at_s in ((b, move_s), (b, move_s + hold_s), (a, 2 * move_s + hold_s),
                       (a, 2 * move_s + 2 * hold_s)):
        point = JointTrajectoryPoint()
        point.positions = [math.radians(value) for value in pose]
        point.time_from_start = Duration(seconds=at_s).to_msg()
        goal.trajectory.points.append(point)
    return goal


def save(args, samples, outcome, move_s):
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    os.makedirs('log', exist_ok=True)
    with open(os.path.join('log', f'path_step_{stamp}.csv'), 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['seconds'] + [f'desired_j{n}' for n in range(1, 7)]
                        + [f'actual_j{n}' for n in range(1, 7)])
        writer.writerows(samples)
    new = not os.path.exists(SUMMARY)
    with open(SUMMARY, 'a', newline='') as file:
        writer = csv.writer(file)
        if new:
            writer.writerow(HEADER)
        for i in range(6):
            mine = [(s[0], s[1 + i], s[7 + i]) for s in samples]
            deg = args.b[i] - args.a[i]
            if abs(deg) <= js.POSE_DEG:
                continue
            line = []
            for name, begin_s, end_s, target in (
                    ('out', 0.0, move_s, args.b[i]),
                    ('back', move_s + args.hold, 2 * move_s + args.hold, args.a[i])):
                *numbers, slips = js.describe_move(mine, begin_s, end_s, end_s + args.hold, target)
                row = [js.text(v) for v in numbers] + ['none' if slips is None else str(slips)]
                writer.writerow([stamp, args.label, i + 1, name, f'{deg:+.1f}', args.speed]
                                + row + [outcome])
                line.append(f'{name} {row[0]}/{row[1]}/{row[2]}/{row[3]}/{row[4]}')
            print(f'  J{i + 1}  ' + '   '.join(line))


def travel(node, waypoints, speed=10.0):
    """Go through `waypoints` ("J1,..,J6", degrees) from where the arm stands; exit unless done."""
    node.listen()
    if node.pose is None or not node.client.wait_for_server(timeout_sec=js.WAIT_S):
        sys.exit('no /joint_states or no arm_controller')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = js.JOINTS
    at_s, last = 0.0, [math.degrees(v) for v in node.pose]
    for text in waypoints:
        pose = [float(v) for v in text.split(',')]
        at_s += max(max(abs(b - a) for a, b in zip(last, pose)) / speed, 1.0)
        point = JointTrajectoryPoint()
        point.positions = [math.radians(v) for v in pose]
        point.velocities = [0.0] * 6
        point.time_from_start = Duration(seconds=at_s).to_msg()
        goal.trajectory.points.append(point)
        last = pose
    node.samples, node.first_stamp = [], None
    outcome = node.execute(goal)
    print(f'Travel: {outcome} in {at_s:.0f} s', flush=True)
    if outcome != 'SUCCESSFUL':
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--a', type=float, nargs=6, required=True)
    parser.add_argument('--b', type=float, nargs=6, required=True)
    parser.add_argument('--speed', type=float, default=15.0)
    parser.add_argument('--hold', type=float, default=15.0)
    parser.add_argument('--label', default='')
    parser.add_argument('--runs', type=int, default=1)
    # Waypoints "J1,..,J6" to go through from where the arm stands to --a before the first run,
    # and from --a after the last one, at 10 deg/s stopping at each: the arm waits at rest, not
    # at --a, while Python starts (7 Dec).
    parser.add_argument('--enter', nargs='*', default=[])
    parser.add_argument('--leave', nargs='*', default=[])
    args = parser.parse_args()
    if not 0.0 < args.speed <= js.MAX_SPEED_DEG_S:
        parser.error(f'--speed is in deg/s, above 0 and up to {js.MAX_SPEED_DEG_S:.0f}')
    if args.hold < 1.0 or not all(math.isfinite(v) for v in args.a + args.b + [args.hold]):
        parser.error('--hold at least 1 s, and every angle a finite number')
    if os.path.exists(SUMMARY):
        with open(SUMMARY, newline='') as file:
            if next(csv.reader(file), None) != HEADER:
                sys.exit(f'{SUMMARY} has other columns: move it away, nothing was sent')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PathStep(0)
    try:
        move_s = max(abs(b - a) for a, b in zip(args.a, args.b)) / args.speed
        print(f'A -> B in {move_s:.1f} s, hold {args.hold:.0f} s, back, {args.runs} times. '
              f'Label: {args.label}')
        print('  per joint: out and back, breakaway/peak/rest/overshoot (deg)/slips')
        if args.enter:
            travel(node, args.enter + [','.join(map(str, args.a))])
        for _ in range(args.runs):
            check(node, args.a, args.b)
            if not node.client.wait_for_server(timeout_sec=js.WAIT_S):
                sys.exit(f'{js.ACTION} is not there: is arm_controller active?')
            node.samples, node.first_stamp = [], None
            outcome = node.execute(goal_for(args.a, args.b, move_s, args.hold))
            print(f'Result: {outcome}, {len(node.samples)} feedbacks', flush=True)
            save(args, node.samples, outcome, move_s)
            if outcome != 'SUCCESSFUL':
                sys.exit(1)
            # The temperature after every run, from the newest /diagnostics, and a stop at MAX_C
            # (8 runs from 42 degC would take J4 and J5 to about 60, 7 Dec).
            now = [node.temps.get(joint) for joint in js.JOINTS]
            print('Temps after run: ' + ' '.join('-' if t is None else f'{t:.0f}' for t in now),
                  flush=True)
            hot = [(n, t) for n, t in enumerate(now, 1) if t is not None and t >= MAX_C]
            if hot:
                print('Runs stopped at the limit: '
                      + ', '.join(f'J{n} {t:.0f} degC' for n, t in hot), flush=True)
                break
        if args.leave:
            travel(node, args.leave)
    except KeyboardInterrupt:
        print(f'\nCtrl+C: cancel {"confirmed" if node.cancel() else "not confirmed"}')
        sys.exit(130)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
