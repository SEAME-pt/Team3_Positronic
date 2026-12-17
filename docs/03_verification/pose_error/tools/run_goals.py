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
# Follow-up prompt (part 2, the arm):
#   Before the first goal, check the mission heartbeat is IDLE and say how to reset it if not.
#   On the arm, start before the supervisor is activated (a ros2 process starting next to an
#   active supervisor can halt the arm), wait for it to be MONITORING, ask "bench clear, hand on
#   the plug?", then close the gripper from this process (tcp is exact only closed). Before each
#   goal, stop if the supervisor is not MONITORING, and pause when a servo is hot, before the
#   thermal park (63 degC) moves the arm with someone measuring at it.
# Review of #250: no temperature reading is a reason to wait too, not a pass.
"""
Send the #44 goals through the mission node and write where tcp ended, one CSV row per goal.

    python3 run_goals.py --platform gazebo --out ../data/YYYY-MM-DD_gazebo.csv
    python3 run_goals.py --platform arm --out ../data/YYYY-MM-DD_arm.csv        # pauses to measure
    python3 run_goals.py --platform arm --out ... --only G05,G11                # some goals only
    python3 run_goals.py --platform arm --start-only                           # hold at S
    python3 run_goals.py --dry-run                                              # list, no ROS

Needs the mission chain up and /mission_node active and IDLE (positronic_mission/README.md).
Rows are appended, so a stopped run goes on with --only. pose_error.py makes the table.

On the arm, start this BEFORE `ros2 lifecycle set /safety_supervisor activate`: it waits for the
supervisor, asks for the bench to be clear, closes the gripper, then sends the goals.
"""

import argparse
import csv
import datetime
import math
import os
import sys
import time

from pose_error import FIELDS, load_goals, make_row, parse_external_mm, RESULT_OK

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_GOALS = os.path.join(HERE, '..', 'goals.yaml')

ACTION = '/mission/go_to_pose'
FK_SERVICE = '/compute_fk'
HEARTBEAT_TOPIC = '/mission/heartbeat'
STATUS_TOPIC = '/safety_supervisor/status'
DIAGNOSTICS_TOPIC = '/diagnostics'
GRIPPER_ACTION = '/gripper_action_controller/gripper_cmd'
FRAME = 'g_base'
TIP_LINK = 'tcp'
ARM_JOINTS = (
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
)
GRIPPER_JOINT = 'gripper_controller'
GRIPPER_CLOSED_RAD = -0.74   # the SRDF `closed` state: tcp is between the pads only there
GRIPPER_TOLERANCE_RAD = 0.02  # two firmware steps (0.0089 rad each, gripper_on_the_arm)

# The driver's status on /diagnostics (thermal_park.py reads the same keys).
HARDWARE_ID = 'positronic_arm'
TEMPERATURE_KEY_PREFIX = 'temperature_c/'
# thermal_park.py parks the arm at 65 degC, the driver cuts the torque at 70. The run pauses
# well before, so the park never moves the arm while someone measures at it.
DEFAULT_MAX_TEMP_C = 55
COOL_HINT_C = 45

# Mission heartbeat states (positronic_interfaces/msg/Heartbeat.msg).
STATE_NAMES = {0: 'IDLE', 1: 'INACTIVE', 2: 'MOVING', 3: 'STOPPED', 4: 'ERROR'}
STATE_IDLE = 0
RESET_COMMAND = 'ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"'
MODE_MONITORING = 2  # positronic_interfaces/msg/SafetyStatus.msg
ACTIVATE_COMMAND = 'ros2 lifecycle set /safety_supervisor activate'

SERVER_TIMEOUT_S = 5.0    # wait for the action servers and /compute_fk to appear
ANSWER_TIMEOUT_S = 10.0   # wait for the mission to accept a goal, or for the FK to answer
CANCEL_TIMEOUT_S = 5.0
GRIPPER_TIMEOUT_S = 10.0
TOPIC_TIMEOUT_S = 5.0     # wait for the first heartbeat, status or temperatures
DRAIN_S = 0.5             # spin after a question: the messages queued meanwhile come first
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


def heartbeat_problem(state):
    """Return why the mission cannot take a goal in heartbeat `state`, or None when IDLE."""
    if state == STATE_IDLE:
        return None
    name = STATE_NAMES.get(state, f'unknown ({state})')
    if state in (3, 4):
        return f'the mission is {name}: it takes no goal until a reset.\n  {RESET_COMMAND}'
    if state == 1:
        return (f'the mission is {name}: '
                'ros2 lifecycle set /mission_node configure, then activate')
    return f'the mission is {name}: wait until it is IDLE, or stop what is moving the arm'


def joint_label(name):
    """J1..J6 for an arm joint, the name itself otherwise."""
    return f'J{ARM_JOINTS.index(name) + 1}' if name in ARM_JOINTS else name


def temperatures_from(message, hardware_id=HARDWARE_ID):
    """Return {joint: degC} from the driver's status in a DiagnosticArray, or None if absent."""
    for status in message.status:
        if status.hardware_id != hardware_id:
            continue
        out = {}
        for value in status.values:
            if value.key.startswith(TEMPERATURE_KEY_PREFIX):
                try:
                    out[value.key[len(TEMPERATURE_KEY_PREFIX):]] = int(value.value)
                except ValueError:
                    continue
        return out
    return None


def hottest(temperatures):
    """Return (joint, degC) of the hottest servo, or None when there is no reading."""
    if not temperatures:
        return None
    joint = max(temperatures, key=temperatures.get)
    return joint, temperatures[joint]


def temperatures_line(temperatures):
    """One line of the servo temperatures, J1 first: 'J1 38, J2 45, ...' (degC)."""
    if not temperatures:
        return 'no temperatures yet'
    order = sorted(temperatures, key=lambda j: (j not in ARM_JOINTS,
                                                ARM_JOINTS.index(j) if j in ARM_JOINTS else 0, j))
    return ', '.join(f'{joint_label(j)} {temperatures[j]}' for j in order) + ' degC'


def heat_problem(temperatures, max_temp):
    """Return why no goal may be sent now, or None when every servo is under `max_temp` degC."""
    hot = hottest(temperatures)
    if hot is None:
        return f'no servo temperatures on {DIAGNOSTICS_TOPIC}: the heat pause cannot work'
    if hot[1] >= max_temp:
        return f'{joint_label(hot[0])} at {hot[1]} degC (limit {max_temp})'
    return None


def gripper_problem(position):
    """Return why `position` (rad) is not the closed gripper, or None when it is."""
    if position is None or math.isnan(position):
        return 'no gripper position on /joint_states'
    if abs(position - GRIPPER_CLOSED_RAD) > GRIPPER_TOLERANCE_RAD:
        return (f'the gripper is at {position:.3f} rad, not closed ({GRIPPER_CLOSED_RAD}): '
                'tcp is between the pads only closed')
    return None


def ask_external(goal_id):
    """Ask for the measured tcp position, in mm. Returns a tuple, None (skipped) or 'quit'."""
    while True:
        try:
            text = input(f'{goal_id}: measured tcp x y z mm in g_base (Enter skips, q stops): ')
        except EOFError:
            return 'quit'
        if text.strip().lower() in QUIT_WORDS:
            return 'quit'
        try:
            return parse_external_mm(text)
        except ValueError as exc:
            print(f'  {exc}')


def run(args):
    # ROS imports here, so --dry-run and the unit tests need no ROS.
    from control_msgs.action import GripperCommand
    from diagnostic_msgs.msg import DiagnosticArray
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPositionFK
    from positronic_interfaces.action import GoToPose
    from positronic_interfaces.msg import Heartbeat, SafetyStatus
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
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
    on_arm = args.platform == 'arm'

    start, goals = load_goals(args.goals)
    goals = select(goals, args.only)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('pose_error_runner')
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    client = ActionClient(node, GoToPose, ACTION)
    fk = node.create_client(GetPositionFK, FK_SERVICE)
    gripper = ActionClient(node, GripperCommand, GRIPPER_ACTION) if on_arm else None

    seen = {'joints': {}, 'state': None, 'mode': None, 'temps': None}
    samples = []
    recording = [False]

    def on_joints(msg):
        seen['joints'].update(zip(msg.name, msg.position))
        if recording[0]:
            samples.append(dict(zip(msg.name, msg.position)))

    def on_heartbeat(msg):
        seen['state'] = msg.state

    def on_status(msg):
        seen['mode'] = msg.mode

    def on_diagnostics(msg):
        temperatures = temperatures_from(msg)
        if temperatures:
            seen['temps'] = temperatures

    node.create_subscription(JointState, '/joint_states', on_joints, 10)
    node.create_subscription(Heartbeat, HEARTBEAT_TOPIC, on_heartbeat, qos_profile_sensor_data)
    if on_arm:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(SafetyStatus, STATUS_TOPIC, on_status, latched)
        node.create_subscription(DiagnosticArray, DIAGNOSTICS_TOPIC, on_diagnostics, 10)

    def spin_while(waiting, timeout_s=None):
        """Spin while waiting() is true; return False if timeout_s ran out first."""
        deadline = None if timeout_s is None else time.monotonic() + timeout_s
        while waiting():
            step = SPIN_STEP_S
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False
                step = min(step, remaining)
            executor.spin_once(timeout_sec=step)
        return True

    def spin_until(future, timeout_s=None):
        return spin_while(lambda: not future.done(), timeout_s)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        spin_while(lambda: time.monotonic() < end)

    def monitoring():
        return seen['mode'] == MODE_MONITORING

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

    def confirm(question):
        """Ask on the terminal; False for q. A pipe never answers for a person."""
        if not sys.stdin.isatty():
            print('No terminal to answer on: nothing was sent.')
            return False
        try:
            answer = input(question)
        except EOFError:
            return False
        spin_for(DRAIN_S)
        return answer.strip().lower() not in QUIT_WORDS

    def arm_ready():
        """On the arm: wait for MONITORING, ask for the bench, close the gripper."""
        if not spin_while(lambda: seen['mode'] is None, TOPIC_TIMEOUT_S):
            print(f'No {STATUS_TOPIC}: is supervised.launch.py running on the Jetson, on the same '
                  'ROS_DOMAIN_ID and interface? Nothing was sent.')
            return False
        if not monitoring():
            print(f'Waiting for the supervisor. From another terminal: {ACTIVATE_COMMAND}',
                  flush=True)
            spin_while(lambda: not monitoring())
        print('Supervisor MONITORING.')
        if not confirm('Bench clear, one person with a hand on the plug? '
                       'Enter starts, q gives up. '):
            return False
        if not monitoring():
            print('The supervisor is not MONITORING any more: nothing was sent.')
            return False
        if args.close_gripper:
            if not gripper.wait_for_server(timeout_sec=SERVER_TIMEOUT_S):
                print(f'No {GRIPPER_ACTION}: is gripper_action_controller active? '
                      'Nothing was sent.')
                return False
            print('Closing the gripper...', flush=True)
            goal = GripperCommand.Goal()
            goal.command.position = GRIPPER_CLOSED_RAD
            future = gripper.send_goal_async(goal)
            if not spin_until(future, ANSWER_TIMEOUT_S) or not future.result().accepted:
                print('The gripper goal was not accepted: nothing else was sent.')
                return False
            spin_until(future.result().get_result_async(), GRIPPER_TIMEOUT_S)
            spin_for(DRAIN_S)
        position = seen['joints'].get(GRIPPER_JOINT)
        if position is not None:
            print(f'Gripper at {position:.4f} rad.')
        problem = gripper_problem(position)
        if problem:
            print(f'Warning: {problem}.')
            if not confirm('Go on anyway? Enter goes on, q gives up. '):
                return False
        return True

    def cool_enough():
        """On the arm: pause while a servo is at --max-temp or more. False: the operator stops."""
        while True:
            spin_while(lambda: not seen['temps'], TOPIC_TIMEOUT_S)
            problem = heat_problem(seen['temps'], args.max_temp)
            if problem is None:
                return True
            print(f'{problem}: {temperatures_line(seen["temps"])}.')
            if seen['temps']:
                print('  Send the arm to `rest` from RViz (Goal State: rest, Plan & Execute) and '
                      f'let it cool under {COOL_HINT_C} degC. '
                      f'The next goal starts from {start.id}.')
            else:
                print(f'  Check that {DIAGNOSTICS_TOPIC} reaches this laptop (same domain and '
                      'interface) and that the driver is active.')
            if not confirm('Enter checks again, q stops. '):
                return False
            spin_for(1.5)

    try:
        if not client.wait_for_server(timeout_sec=SERVER_TIMEOUT_S):
            print(f'No action server on {ACTION}: is the mission node up and active? '
                  'Nothing was sent.')
            return 1
        if not fk.wait_for_service(timeout_sec=SERVER_TIMEOUT_S):
            print(f'No {FK_SERVICE}: is move_group running? Nothing was sent.')
            return 1
        if not spin_while(lambda: seen['state'] is None, TOPIC_TIMEOUT_S):
            print(f'No {HEARTBEAT_TOPIC}: is /mission_node active? Nothing was sent.')
            return 1
        problem = heartbeat_problem(seen['state'])
        if problem:
            print(f'Nothing was sent: {problem}')
            return 1
        if on_arm and not arm_ready():
            return 1
        if args.start_only:
            print(f'To the start pose {start.id}...', flush=True)
            result = move(start)
            if result != RESULT_OK:
                print(f'Start pose ended {result}.')
                return 1
            print(f'At {start.id}: {start.position}. The arm holds here: set the grid up and '
                  'measure it. Nothing is written.')
            if on_arm:
                print(f'  {temperatures_line(seen["temps"])}')
            confirm('Enter ends (the arm stays at S). ')
            return 0
        for goal in goals:
            if on_arm:
                if not cool_enough():
                    print('Stopped by the operator.')
                    return 0
                if not monitoring():
                    print('The supervisor is not MONITORING: the run stops here. After a halt: '
                          f'check the arm, {ACTIVATE_COMMAND}, then go on with --only.')
                    return 1
            print(f'{goal.label}: to the start pose {start.id}...', flush=True)
            result = move(start)
            if result != RESULT_OK:
                print(f'Start pose ended {result}: the run stops here. The arm is not at the '
                      'start pose, so the next goals would not be approached from it.')
                if result == 'REJECTED':
                    print('The mission log says why: no plan, or the planning scene is not '
                          'loaded (#230: the mission refuses goals without it).')
                if result == 'NOT_ACCEPTED':
                    print('The mission terminal says why on a "Rejected, ..." line. If the arm '
                          f'is not IDLE:\n  {RESET_COMMAND}')
                return 1
            print(f'{goal.label}: to {goal.position} ({goal.orientation_name})...', flush=True)
            result = move(goal)
            stamp = datetime.datetime.now().isoformat(timespec='seconds')
            if result != RESULT_OK:
                append_row(args.out, make_row(goal.id, args.platform, result, stamp=stamp))
                print(f'{goal.id}: {result}, written.')
                if result not in goes_on:
                    print(f'{result}: the run stops here. Check the arm, reset the mission if it '
                          f'is STOPPED or in ERROR:\n  {RESET_COMMAND}\nand go on with --only.')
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
            if on_arm:
                print(f'  {temperatures_line(seen["temps"])}')
            external = None
            if args.measure:
                external = ask_external(goal.id)
                spin_for(DRAIN_S)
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
    parser.add_argument('--close-gripper', action=argparse.BooleanOptionalAction, default=True,
                        help='on the arm, close the gripper before the first goal '
                             '(default: on)')
    parser.add_argument('--max-temp', type=int, default=DEFAULT_MAX_TEMP_C,
                        help='on the arm, pause before a goal while a servo is at this degC or '
                             'more, 30 to 64 (default %(default)s; the thermal park is at 65)')
    parser.add_argument('--start-only', action='store_true',
                        help='go to the start pose and hold there, write nothing: the first day, '
                             'to set the grid up and measure the uncertainty')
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
    if not args.platform:
        parser.error('--platform is needed unless --dry-run')
    if not args.out and not args.start_only:
        parser.error('--out is needed unless --dry-run or --start-only')
    if args.settle < 0 or args.average <= 0:
        parser.error('--settle must be >= 0 and --average > 0')
    if not 30 <= args.max_temp <= 64:
        parser.error('--max-temp must be 30 to 64 degC: the thermal park moves the arm at 65')
    if args.measure is None:
        args.measure = args.platform == 'arm'
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
