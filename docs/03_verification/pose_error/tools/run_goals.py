#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #44: send the 20 pose goals of goals.yaml through the mission node (/mission/go_to_pose,
#   GoToPose mode 0), each approached from the same start pose: start, then the goal. After
#   each goal that ends OK, let the arm settle, average /joint_states, ask MoveIt's /compute_fk
#   where tcp is for those joints, and write one CSV row per goal. On the arm, pause at each goal
#   so the team can measure tcp with a ruler or caliper and type it in mm. Stop the run on a
#   result that needs /mission/reset; a REJECTED goal is written and the run goes on. Ctrl-C
#   during a move cancels the goal. The speed is the mission's and MoveIt's, not changed here.
"""
Send the #44 goals through the mission node and write where tcp ended, one CSV row per goal.

    python3 run_goals.py --platform gazebo --out ../data/<date>_gazebo.csv
    python3 run_goals.py --platform arm --out ../data/<date>_arm.csv            # pauses to measure
    python3 run_goals.py --platform arm --out ... --only G05,G11                # some goals only
    python3 run_goals.py --dry-run                                              # list, no ROS

Needs the mission chain up and /mission_node active (see positronic_mission/README.md). Rows
are appended, so a stopped run can go on with --only. pose_error.py makes the table.
"""

import argparse
import csv
import datetime
import os
import sys
import time

from pose_error import FIELDS, load_goals, make_row, parse_external_mm, RESULT_OK

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_GOALS = os.path.join(HERE, '..', 'goals.yaml')

ACTION = '/mission/go_to_pose'
FK_SERVICE = '/compute_fk'
FRAME = 'g_base'
TIP_LINK = 'tcp'
ARM_JOINTS = (
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
)

SERVER_TIMEOUT_S = 5.0    # wait for the action server and /compute_fk to appear
ANSWER_TIMEOUT_S = 10.0   # wait for the mission to accept a goal, or for the FK to answer
CANCEL_TIMEOUT_S = 5.0
DEFAULT_SETTLE_S = 3.0    # after OK, before reading the joints: the servos stop late (#33)
DEFAULT_AVERAGE_S = 1.0   # /joint_states averaged over this long
SPIN_STEP_S = 0.1

QUIT_WORDS = ('q', 'quit')


def select(goals, only):
    """Return the goals whose id is in the comma list `only` (all if empty), in file order."""
    if not only:
        return list(goals)
    wanted = [w.strip() for w in only.split(',') if w.strip()]
    known = {g.id for g in goals}
    unknown = [w for w in wanted if w not in known]
    if unknown:
        raise ValueError(f'unknown goal ids: {", ".join(unknown)}')
    return [g for g in goals if g.id in wanted]


def append_row(path, row):
    """Append `row` to the CSV at `path`, with the header first if the file is new or empty."""
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, 'a', encoding='utf-8', newline='') as fh:
        writer = csv.DictWriter(fh, fieldnames=FIELDS)
        if new:
            writer.writeheader()
        writer.writerow(row)


def mean_joints(samples):
    """Mean of each arm joint over `samples` ([{name: position}]). None if a joint is missing."""
    if not samples:
        return None
    out = []
    for name in ARM_JOINTS:
        values = [s[name] for s in samples if name in s]
        if not values:
            return None
        out.append(sum(values) / len(values))
    return out


def ask_external(goal_id):
    """Ask for the measured tcp position, in mm. Returns a tuple, None (skipped) or 'quit'."""
    while True:
        text = input(f'{goal_id}: measured tcp x y z mm in g_base (Enter skips, q stops): ')
        if text.strip().lower() in QUIT_WORDS:
            return 'quit'
        try:
            return parse_external_mm(text)
        except ValueError as exc:
            print(f'  {exc}')


def run(args):
    # ROS imports here, so --dry-run and the unit tests need no ROS.
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPositionFK
    from positronic_interfaces.action import GoToPose
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    names = {
        GoToPose.Result.OK: RESULT_OK,
        GoToPose.Result.REJECTED: 'REJECTED',
        GoToPose.Result.ERROR: 'ERROR',
        GoToPose.Result.CANCELED: 'CANCELED',
        GoToPose.Result.STOPPED: 'STOPPED',
    }
    goes_on = ('REJECTED', 'NOT_ACCEPTED')  # refused before any move

    start, goals = load_goals(args.goals)
    goals = select(goals, args.only)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('pose_error_runner')
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    client = ActionClient(node, GoToPose, ACTION)
    fk = node.create_client(GetPositionFK, FK_SERVICE)
    samples = []
    recording = [False]

    def on_joints(msg):
        if recording[0]:
            samples.append(dict(zip(msg.name, msg.position)))

    node.create_subscription(JointState, '/joint_states', on_joints, 10)

    def spin_until(future, timeout_s=None):
        deadline = None if timeout_s is None else time.monotonic() + timeout_s
        while not future.done():
            step = SPIN_STEP_S
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False
                step = min(step, remaining)
            executor.spin_once(timeout_sec=step)
        return True

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=SPIN_STEP_S)

    def move(goal):
        """Send `goal` (mode 0) and return its result name. Ctrl-C cancels it."""
        msg = GoToPose.Goal()
        msg.mode = GoToPose.Goal.MODE_POSE
        msg.target_pose.header.frame_id = FRAME
        p, o = msg.target_pose.pose.position, msg.target_pose.pose.orientation
        p.x, p.y, p.z = goal.position
        o.x, o.y, o.z, o.w = goal.orientation
        future = client.send_goal_async(msg)
        try:
            if not spin_until(future, ANSWER_TIMEOUT_S):
                return 'NO_ANSWER'
            handle = future.result()
            if not handle.accepted:
                return 'NOT_ACCEPTED'
            result = handle.get_result_async()
            spin_until(result)
            return names.get(result.result().result.code, 'UNKNOWN')
        except KeyboardInterrupt:
            print('\nCtrl-C: canceling the goal...', flush=True)
            if spin_until(future, CANCEL_TIMEOUT_S) and future.result().accepted:
                spin_until(future.result().cancel_goal_async(), CANCEL_TIMEOUT_S)
            raise

    def tcp_pose(joints):
        """Pose of tcp in g_base for `joints`, from move_group's model, or a str saying why not."""
        request = GetPositionFK.Request()
        request.header.frame_id = FRAME
        request.fk_link_names = [TIP_LINK]
        request.robot_state.joint_state.name = list(ARM_JOINTS)
        request.robot_state.joint_state.position = list(joints)
        future = fk.call_async(request)
        if not spin_until(future, ANSWER_TIMEOUT_S):
            return f'{FK_SERVICE} did not answer'
        response = future.result()
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
            return f'{FK_SERVICE} failed (MoveIt error {response.error_code.val})'
        pose = response.pose_stamped[0].pose
        return ((pose.position.x, pose.position.y, pose.position.z),
                (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))

    try:
        if not client.wait_for_server(timeout_sec=SERVER_TIMEOUT_S):
            print(f'No action server on {ACTION}: is the mission node up and active? '
                  'Nothing was sent.')
            return 1
        if not fk.wait_for_service(timeout_sec=SERVER_TIMEOUT_S):
            print(f'No {FK_SERVICE}: is move_group running? Nothing was sent.')
            return 1
        for goal in goals:
            print(f'{goal.id}: to the start pose {start.id}...', flush=True)
            result = move(start)
            if result != RESULT_OK:
                print(f'Start pose ended {result}: the run stops here. The arm is not at the '
                      'start pose, so the next goals would not be approached from it.')
                if result == 'REJECTED':
                    print('The mission log says why: no plan, or the planning scene is not '
                          'loaded (#230: the mission refuses goals without it).')
                return 1
            print(f'{goal.id}: to {goal.position} ({goal.orientation_name})...', flush=True)
            result = move(goal)
            stamp = datetime.datetime.now().isoformat(timespec='seconds')
            if result != RESULT_OK:
                append_row(args.out, make_row(goal.id, args.platform, result, stamp=stamp))
                print(f'{goal.id}: {result}, written.')
                if result not in goes_on:
                    print(f'{result}: the run stops here. Check the arm, reset the mission '
                          'if it is STOPPED or in ERROR, and go on with --only.')
                    return 1
                continue
            spin_for(args.settle)
            samples.clear()
            recording[0] = True
            spin_for(args.average)
            recording[0] = False
            joints = mean_joints(samples)
            if joints is None:
                print(f'{goal.id}: no /joint_states for every arm joint: the run stops here.')
                return 1
            pose = tcp_pose(joints)
            if isinstance(pose, str):
                print(f'{goal.id}: {pose}: the run stops here.')
                return 1
            external = None
            if args.measure:
                external = ask_external(goal.id)
                if external == 'quit':
                    append_row(args.out, make_row(goal.id, args.platform, result, joints, pose,
                                                  stamp=stamp))
                    print('Stopped by the operator, after writing this goal.')
                    return 0
            append_row(args.out, make_row(goal.id, args.platform, result, joints, pose,
                                          external, stamp))
            print(f'{goal.id}: OK, written.', flush=True)
        print(f'Done: {len(goals)} goals in {args.out}.')
        return 0
    except KeyboardInterrupt:
        print('Interrupted: check the arm is still, or stop it with /mission/stop or the e-stop.')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goals', default=DEFAULT_GOALS)
    parser.add_argument('--platform', choices=('gazebo', 'arm'))
    parser.add_argument('--out', help='CSV to append to')
    parser.add_argument('--only', default='', help='comma list of goal ids, e.g. G05,G11')
    parser.add_argument('--settle', type=float, default=DEFAULT_SETTLE_S,
                        help='seconds after OK before reading the joints (default %(default)s)')
    parser.add_argument('--average', type=float, default=DEFAULT_AVERAGE_S,
                        help='seconds of /joint_states averaged (default %(default)s)')
    parser.add_argument('--measure', action=argparse.BooleanOptionalAction, default=None,
                        help='pause at each goal for the external measurement '
                             '(default: on for the arm, off for Gazebo)')
    parser.add_argument('--dry-run', action='store_true', help='list the goals, send nothing')
    args = parser.parse_args(argv)
    try:
        start, goals = load_goals(args.goals)
        chosen = select(goals, args.only)
    except (OSError, ValueError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    if args.dry_run:
        print(f'start {start.id}: {start.position} ({start.orientation_name})')
        for goal in chosen:
            print(f'{goal.label}: {goal.position} ({goal.orientation_name})')
        return 0
    if not args.platform or not args.out:
        parser.error('--platform and --out are needed unless --dry-run')
    if args.settle < 0 or args.average <= 0:
        parser.error('--settle must be >= 0 and --average > 0')
    if args.measure is None:
        args.measure = args.platform == 'arm'
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
