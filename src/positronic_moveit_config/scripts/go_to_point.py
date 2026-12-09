#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #207: for the M1 presentation and for #44, a terminal script that sends points to the
#   mission node's /mission/go_to_pose (GoToPose, mode 0) with a fixed orientation. It refuses a
#   point outside the work space before sending anything: only strictly inside the inner faces
#   of the walls, the underside of the roof and the top of the bench, computed from
#   planning_scene.yaml, not copied. NaN, inf and text are refused too. It prints the result
#   code, says when there is no action server and when the goal is not accepted, and Ctrl-C
#   during a move cancels the goal.
#
# Follow-up prompt (the team's change to the issue):
#   Make it a jog tool that stays alive. On start it moves to a fixed zero pose; then it asks
#   for x y z in centimetres (whole numbers or decimals) measured from that zero, moves, prints
#   the result and asks again. On quit it goes back to all joints at 0, so the arm is not left
#   leaning: the mission only takes poses, so it sends the pose MoveIt's /compute_fk gives for
#   joints at 0 (mode 0), which IK may reach with other angles.
#
# Follow-up prompt (on the real arm, a lateral jog swung wide):
#   Send jog points as a straight line (mode 1) by default, so a sideways move goes direct
#   instead of letting the planner swing around. 'line off'/'line on' switch to and from free
#   planning (mode 0) for the points that follow. The two moves the script makes on its own, to
#   the jog zero and to the joint-zero pose, stay free planning: a straight line from a folded
#   start is rarely feasible.
#
# Follow-up prompt (review):
#   Ctrl-C at the prompt should exit without moving the arm (it is an abort, not a request for
#   a new move). q/quit/exit and Ctrl-D stay the deliberate return to joint zero.
#
# Follow-up prompt (review, after the TCP issue #200 landed):
#   The arm group tip is 'tcp' now, so the jog zero moves to the NEAR_POSE of
#   test_mission_chain.py at tcp. A client cancel leaves the mission in STOPPED, so CANCELED
#   needs a reset too.
"""
Jog the arm from the terminal through the mission node (#207).

On start the arm goes to the jog zero. Each line typed is x y z in centimetres from that zero;
the point is checked against the work box of planning_scene.yaml before anything is sent. On
quit the arm goes to the pose of all joints at 0.
"""

import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK
from positronic_interfaces.action import GoToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
import yaml

ACTION = '/mission/go_to_pose'
FK_SERVICE = '/compute_fk'
FRAME = 'g_base'

# The link MoveIt places at the goal: the tip of the arm group in positronic.srdf.
TIP_LINK = 'tcp'
ARM_JOINTS = (
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
)

# The one orientation every jog goal gets, as a quaternion (x, y, z, w) in g_base: 90 deg about y.
# The jog zero is the NEAR_POSE of test_mission_chain.py, which plans and runs on the fake arm.
ORIENTATION = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))
ZERO = (0.264, -0.022, 0.22)  # metres, in g_base
CM = 0.01                   # what is typed is centimetres

QUIT_WORDS = ('q', 'quit', 'exit')

SERVER_TIMEOUT_S = 5.0   # wait for /mission/go_to_pose and /compute_fk to appear
ANSWER_TIMEOUT_S = 10.0  # wait for the mission to accept or refuse a goal, or for the FK
CANCEL_TIMEOUT_S = 5.0   # wait for the answer to a cancel, then for the result
# Spin in short steps: Ctrl-C is raised in Python only when the wait returns.
SPIN_STEP_S = 0.1
# Faces and points are rounded to the nanometre, so 0.33 - 0.01 and 0.264 + 5.6 cm are both 0.32,
# and a point typed on a face is on it, not 1e-17 m inside.
DECIMALS = 9

CODE_NAMES = {
    GoToPose.Result.OK: 'OK',
    GoToPose.Result.REJECTED: 'REJECTED',
    GoToPose.Result.ERROR: 'ERROR',
    GoToPose.Result.CANCELED: 'CANCELED',
    GoToPose.Result.STOPPED: 'STOPPED',
}
# After these the mission refuses new goals until /mission/reset. A client cancel leaves the
# mission in STOPPED too, so CANCELED needs a reset before the next goal.
NEEDS_RESET = (GoToPose.Result.ERROR, GoToPose.Result.CANCELED, GoToPose.Result.STOPPED)


def scene_file():
    """Return the path of the installed planning_scene.yaml."""
    return os.path.join(
        get_package_share_directory('positronic_moveit_config'), 'config', 'planning_scene.yaml')


def load_scene(path):
    """Parse a planning-scene yaml file."""
    with open(path, encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def workspace_bounds(cfg):
    """
    Return the free space inside the work box: {'x': (low, high), 'y': ..., 'z': ...}, metres.

    Low and high are the inner faces of the walls, the top of the bench and the underside of the
    roof, from the sizes and poses in the planning scene. A box that is missing or rotated is a
    ValueError: the faces would not be planes of g_base.
    """
    if cfg.get('frame_id') != FRAME:
        raise ValueError(f"the planning scene is in '{cfg.get('frame_id')}', not in '{FRAME}'")
    boxes = {}
    for obj in cfg.get('objects', []):
        if obj.get('type') != 'box':
            continue
        pose = obj.get('pose', {})
        if any(float(pose.get(k, 0.0)) != 0.0 for k in ('qx', 'qy', 'qz')):
            raise ValueError(f"'{obj['id']}' is rotated: its faces are not planes of {FRAME}")
        boxes[obj['id']] = obj

    def face(obj_id, axis, toward):
        """Face of box `obj_id` on `axis`: the + side if `toward` is 1, the - side if -1."""
        if obj_id not in boxes:
            raise ValueError(f"the planning scene has no box '{obj_id}'")
        obj = boxes[obj_id]
        centre = float(obj.get('pose', {}).get(axis, 0.0))
        half = float(obj['size']['xyz'.index(axis)]) / 2.0
        return round(centre + toward * half, DECIMALS)

    return {
        'x': (face('wall_back', 'x', 1), face('wall_front', 'x', -1)),
        'y': (face('wall_right', 'y', 1), face('wall_left', 'y', -1)),
        'z': (face('bench', 'z', 1), face('roof', 'z', -1)),
    }


def parse_offset(text):
    """Read 'x y z' (spaces or commas) as three floats. Text that is not three numbers raises."""
    words = text.replace(',', ' ').split()
    if len(words) != 3:
        raise ValueError(f'type three numbers, x y z in cm: got {len(words)} values')
    offset = []
    for word in words:
        try:
            offset.append(float(word))
        except ValueError:
            raise ValueError(f"'{word}' is not a number") from None
    return tuple(offset)


def point_from_offset(offset_cm):
    """Return the point in g_base, metres, that is `offset_cm` centimetres from the jog zero."""
    return tuple(round(z + d * CM, DECIMALS) for z, d in zip(ZERO, offset_cm))


def check_point(point, bounds):
    """Return why `point` (metres, g_base) is refused, or '' if strictly inside the work box."""
    for axis, value in zip('xyz', point):
        if not math.isfinite(value):
            return f'{axis} is not a finite number'
        low, high = bounds[axis]
        if not low < value < high:
            return f'{axis} is not inside the work space ({jog_range(bounds, axis)})'
    return ''


def jog_range(bounds, axis):
    """Return what can be typed for `axis`, in cm from the jog zero, as text."""
    i = 'xyz'.index(axis)
    low, high = (round((b - ZERO[i]) / CM, 3) for b in bounds[axis])
    return f'{low:g} < {axis} < {high:g} cm'


def _set_pose(pose, position, orientation):
    """Write `position` and `orientation` into a geometry_msgs/Pose."""
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = orientation


def make_goal(position, orientation=ORIENTATION):
    """Build a mode 0 (free-planning) GoToPose goal at `position`, in g_base."""
    goal = GoToPose.Goal()
    goal.mode = GoToPose.Goal.MODE_POSE
    goal.target_pose.header.frame_id = FRAME
    _set_pose(goal.target_pose.pose, position, orientation)
    return goal


def make_line_goal(position, orientation=ORIENTATION):
    """
    Build a mode 1 (straight-line) GoToPose goal ending at `position`, in g_base.

    One waypoint: MoveIt draws a straight line from where the arm is now to it. The work box is
    convex and the arm starts inside it, so a line to another in-box point stays in the box; the
    reach and self-collision along the way are MoveIt's to check (REJECTED if it cannot).
    """
    goal = GoToPose.Goal()
    goal.mode = GoToPose.Goal.MODE_CARTESIAN
    waypoint = Pose()
    _set_pose(waypoint, position, orientation)
    goal.cartesian_path = [waypoint]
    return goal


def describe_result(result):
    """Return 'NAME (code)', with ': reason' once the mission's result carries one."""
    text = f"{CODE_NAMES.get(result.code, 'UNKNOWN')} ({result.code})"
    # GoToPose.Result has no reason field yet: the code alone until the mission adds one.
    reason = getattr(result, 'reason', '')
    return f'{text}: {reason}' if reason else text


class Outcome:
    """How one move ended: a result from the mission, or why there is none."""

    def __init__(self, message, result=None):
        self.message = message
        self.result = result

    @property
    def ok(self):
        return self.result is not None and self.result.code == GoToPose.Result.OK


def result_outcome(result):
    text = f'Result: {describe_result(result)}'
    if result.code in NEEDS_RESET:
        text += ('\nThe mission refuses new goals until it is reset: '
                 'ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"')
    return Outcome(text, result)


class JogClient(Node):
    """Send goals to the mission node one at a time; Ctrl-C during a move cancels it."""

    def __init__(self, action_name=None, fk_service=None):
        super().__init__('go_to_point')
        self._action_name = action_name or ACTION
        self._fk_service = fk_service or FK_SERVICE
        self._client = ActionClient(self, GoToPose, self._action_name)
        self._fk = self.create_client(GetPositionFK, self._fk_service)
        self._executor = SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self)

    def _spin_until(self, future, timeout_s=None):
        """Spin until `future` is done (True) or `timeout_s` has passed (False)."""
        deadline = None if timeout_s is None else time.monotonic() + timeout_s
        while not future.done():
            step = SPIN_STEP_S
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False
                step = min(step, remaining)
            self._executor.spin_once(timeout_sec=step)
        return True

    def _on_feedback(self, msg):
        print(f'  stage: {msg.feedback.stage}', flush=True)

    def wait_for_mission(self):
        """Return True once /mission/go_to_pose is there, False after SERVER_TIMEOUT_S."""
        return self._client.wait_for_server(timeout_sec=SERVER_TIMEOUT_S)

    def move(self, position, orientation=ORIENTATION, line=False):
        """
        Send one goal and return its Outcome. Ctrl-C after the goal is out cancels it.

        line=True sends a straight-line (mode 1) goal, else a free-planning (mode 0) one.
        """
        goal = make_line_goal(position, orientation) if line else make_goal(position, orientation)
        goal_future = None
        try:
            goal_future = self._client.send_goal_async(
                goal, feedback_callback=self._on_feedback)
            if not self._spin_until(goal_future, ANSWER_TIMEOUT_S):
                return self._no_answer()
            handle = goal_future.result()
            if not handle.accepted:
                return self._not_accepted()
            result_future = handle.get_result_async()
            self._spin_until(result_future)
            return result_outcome(result_future.result().result)
        except KeyboardInterrupt:
            if goal_future is None:
                return Outcome('Ctrl-C: nothing was sent.')
            return self._cancel(goal_future)

    def joint_zero_pose(self):
        """
        Return (position, orientation) of TIP_LINK in g_base with every arm joint at 0.

        Asked to MoveIt's /compute_fk, so it follows the model move_group has loaded. Returns a
        str saying why instead, when there is no answer.
        """
        if not self._fk.wait_for_service(timeout_sec=SERVER_TIMEOUT_S):
            return f'no {self._fk_service} service: is move_group running?'
        request = GetPositionFK.Request()
        request.header.frame_id = FRAME
        request.fk_link_names = [TIP_LINK]
        request.robot_state.joint_state.name = list(ARM_JOINTS)
        request.robot_state.joint_state.position = [0.0] * len(ARM_JOINTS)
        future = self._fk.call_async(request)
        if not self._spin_until(future, ANSWER_TIMEOUT_S):
            return f'{self._fk_service} did not answer in {ANSWER_TIMEOUT_S} s'
        response = future.result()
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
            return f'{self._fk_service} failed (MoveIt error {response.error_code.val})'
        pose = response.pose_stamped[0]
        if pose.header.frame_id.lstrip('/') != FRAME:
            return f"{self._fk_service} answered in '{pose.header.frame_id}', not in '{FRAME}'"
        p, o = pose.pose.position, pose.pose.orientation
        return (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)

    def _no_answer(self):
        return Outcome(f'The mission did not answer the goal in {ANSWER_TIMEOUT_S} s. It may '
                       'still run it: stop the arm with /mission/stop or the e-stop.')

    def _not_accepted(self):
        # Refused at acceptance, before any motion: not the result code REJECTED.
        return Outcome('Goal not accepted by the mission: the node is not active, the goal is '
                       'invalid or the arm is busy (the mission node log says which). '
                       'The arm did not move.')

    def _cancel(self, goal_future):
        """Ctrl-C with a goal out: cancel it once accepted, then report its result."""
        print('\nCtrl-C: canceling the goal...', flush=True)
        if not self._spin_until(goal_future, ANSWER_TIMEOUT_S):
            return self._no_answer()
        handle = goal_future.result()
        if not handle.accepted:
            return self._not_accepted()
        cancel_future = handle.cancel_goal_async()
        if not self._spin_until(cancel_future, CANCEL_TIMEOUT_S):
            return Outcome(f'The mission did not answer the cancel in {CANCEL_TIMEOUT_S} s: '
                           'stop the arm with /mission/stop or the e-stop.')
        result_future = handle.get_result_async()
        if not self._spin_until(result_future, CANCEL_TIMEOUT_S):
            return Outcome(f'Cancel sent, but no result in {CANCEL_TIMEOUT_S} s: check the arm '
                           'is still, or stop it with /mission/stop or the e-stop.')
        return result_outcome(result_future.result().result)


def _path_name(line):
    return 'straight line' if line else 'free planning'


def jog(node, bounds, line=True):
    """
    Prompt for offsets and move to each, until the user leaves.

    Return True to park at joint zero on the way out (q/quit/exit or Ctrl-D), False to leave the
    arm where it is (Ctrl-C: an abort, not a request for a new move). `line` picks the first path
    mode: True is a straight line (mode 1), False free planning (mode 0); 'line on'/'line off'
    switch it for the points that follow.
    """
    while True:
        try:
            text = input(f'x y z cm from zero [{_path_name(line)}] (q quits): ').strip()
        except EOFError:
            print()
            return True
        except KeyboardInterrupt:
            print()
            return False
        if not text:
            continue
        if text.lower() in QUIT_WORDS:
            return True
        if text.lower().split() and text.lower().split()[0] == 'line':
            line = _toggle_line(text, line)
            continue
        try:
            point = point_from_offset(parse_offset(text))
        except ValueError as exc:
            print(f'Refused, no goal sent: {exc}')
            continue
        reason = check_point(point, bounds)
        if reason:
            print(f'Refused, no goal sent: {reason}')
            continue
        print(f'Moving to x {point[0]}, y {point[1]}, z {point[2]} m in {FRAME} '
              f'by {_path_name(line)}. Ctrl-C cancels.', flush=True)
        print(node.move(point, line=line).message, flush=True)


def _toggle_line(text, line):
    """Read 'line on'/'line off' and return the new flag; a bare 'line' just reports it."""
    word = text.lower().split()
    if word[1:] == ['on']:
        line = True
    elif word[1:] == ['off']:
        line = False
    elif word[1:]:
        print("Type 'line on' (straight line) or 'line off' (free planning).")
        return line
    print(f'Path mode: {_path_name(line)}.')
    return line


def go_to_joint_zero(node):
    """Send the arm to the pose of all joints at 0 and return the Outcome."""
    print('Going to all joints at 0 (free planning). Ctrl-C cancels.', flush=True)
    pose = node.joint_zero_pose()
    if isinstance(pose, str):
        return Outcome(f'Not going to joint zero, {pose}. The arm stays where it is.')
    # Free planning (mode 0): a straight line to the joint-zero pose is usually not feasible.
    outcome = node.move(*pose)
    if not outcome.ok:
        outcome.message += ('\nThe arm is not at joint zero. The pose was sent, not the angles: '
                            'IK may have picked other angles too.')
    return outcome


def main(argv=None):
    argv = sys.argv if argv is None else argv
    # No rclpy signal handler: Ctrl-C stays a KeyboardInterrupt and the context stays up, so
    # a cancel can still go out.
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = JogClient()
    try:
        # Default is the installed planning scene. For your own testing you can point the
        # pre-check at another yaml (a wider box) with -p scene_file:=<path>, without touching
        # the repo's config. Load the SAME file into MoveIt with planning_scene.py, or the two
        # disagree: see the README. The committed default box is unchanged.
        node.declare_parameter('scene_file', '')
        path = node.get_parameter('scene_file').value or scene_file()
        try:
            bounds = workspace_bounds(load_scene(path))
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            print(f'Cannot read the work space from {path}: {exc}')
            return 2

        if not node.wait_for_mission():
            print(f'No action server on {ACTION} after {SERVER_TIMEOUT_S} s: is the mission node '
                  'running? Nothing was sent.')
            return 1

        print(f'Jog zero: x {ZERO[0]}, y {ZERO[1]}, z {ZERO[2]} m in {FRAME} ({TIP_LINK}), '
              'orientation (x, y, z, w) ' + ', '.join(f'{v:.5f}' for v in ORIENTATION))
        print('Accepted from zero: '
              + ', '.join(jog_range(bounds, axis) for axis in 'xyz') + ' (faces excluded)')
        print("Jog points go by straight line (mode 1); type 'line off' for free planning "
              "(mode 0), 'line on' to switch back.")
        # The jog zero is a free-planning move: a straight line from the arm's current pose
        # (often folded) to the zero is rarely feasible.
        print('Going to the jog zero (free planning). Ctrl-C cancels.', flush=True)
        outcome = node.move(ZERO)
        print(outcome.message, flush=True)
        if not outcome.ok:
            print('Not at the jog zero: leaving without moving the arm again.')
            return 1

        if not jog(node, bounds, line=True):
            print('Ctrl-C: leaving without moving the arm.')
            return 0
        outcome = go_to_joint_zero(node)
        print(outcome.message)
        return 0 if outcome.ok else 1
    except KeyboardInterrupt:
        # Ctrl-C while waiting for the server or the FK, or a second one during a cancel.
        print('\nInterrupted: check the arm is still, or stop it with /mission/stop or the '
              'e-stop.')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
