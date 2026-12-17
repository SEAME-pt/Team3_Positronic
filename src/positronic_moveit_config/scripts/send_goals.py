#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #53: a script that runs the sim-to-real goals through MoveIt with the Pilz PTP planner, so
#   the commanded route is the same in every run, in Gazebo and on the arm, with nothing saved
#   to replay. It reads goals.yaml (pose goals of tcp in g_base, shared with #44), refuses a
#   goal outside the work box of planning_scene.yaml (reuse go_to_point.py), and:
#   --solve-ik asks /compute_ik once per goal from a fixed seed and prints the joints to write
#   into goals.yaml as ik_joints, with each joint's travel; --plan-only plans home -> goal ->
#   home and prints a digest of each plan, so two runs can be compared, without moving; the
#   default run moves to home, then home -> goal from exactly home, holds, and goal -> home.
#   Every plan is checked before it runs: 10 deg inside the URDF limits, at most 15 deg/s
#   (#33), finite values, increasing times, ends at the target; then exactly that plan goes to
#   /execute_trajectory. Nothing moves if the #42 scene objects are missing. Ctrl-C during a
#   move cancels it.
#   Then: scaling 1.0/1.0, the team's speed after #247, instead of 0.3/0.2.
#   Then (PR review): after Ctrl-C, say "canceled" only when move_group accepted the cancel
#   and the result is CANCELED; a refused cancel or no result points to the e-stop. A Ctrl-C
#   outside a move (or a second one) no longer claims that nothing is running.
# Follow-up prompt (#261):
#   Let a goal have an optional `start` (6 joints in rad, checked like ik_joints), for moves
#   that start from a loaded pose: the run goes current -> start, start -> goal, goal -> start,
#   each planned from where the arm is, because with a load it settles past the 0.04 rad start
#   tolerance; --plan-only plans from exactly the start and the travel report counts from it.
#   Add --platform arm|gazebo, required to move. Read the servo temperatures on /diagnostics
#   first and send nothing if one is at 55 degC or more; on the arm, also if any arm servo has
#   none. Refuse --platform gazebo on domain 17, the arm's. When a run from a start ends, well
#   or not, say the arm may be in a loaded pose.
#   A plan from the new rest pose (J3 3 deg from its limit) was refused: a point less than
#   10 deg inside a limit is now accepted when that joint is no nearer the limit than at the
#   plan's first point.
"""
Run the sim-to-real goals of #53 through MoveIt with Pilz PTP.

Pilz PTP is analytic: the same start and goal give the same plan, so every run (Gazebo or arm)
gets the same commanded route. Pose goals are turned into joints once (--solve-ik) and the
joints are written into goals.yaml, so the IK's choice of elbow can never change between runs.

  send_goals.py --goals goals.yaml --solve-ik          # print ik_joints for every goal
  send_goals.py --goals goals.yaml --plan-only         # plan, check, print digests; no motion
  send_goals.py --goals goals.yaml --goal G1 --platform arm   # MOVES THE ARM: home, G1, home

A goal with a `start` runs from that pose instead of home (#261).

Exit code 0 when everything asked for succeeded, 1 when it failed, 2 for bad input.
"""

import argparse
import hashlib
import math
import os
import sys
import time
import xml.etree.ElementTree as ElementTree

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes,
                             PlanningSceneComponents)
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
import yaml

# go_to_point.py sits next to this script (scripts/ in the source, lib/ once installed).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import go_to_point  # noqa: E402, I100

PLAN_SERVICE = '/plan_kinematic_path'
IK_SERVICE = '/compute_ik'
SCENE_SERVICE = '/get_planning_scene'
EXECUTE_ACTION = '/execute_trajectory'
DIAGNOSTICS_TOPIC = '/diagnostics'

FRAME = go_to_point.FRAME
TIP_LINK = go_to_point.TIP_LINK
ARM_JOINTS = go_to_point.ARM_JOINTS
GROUP = 'arm'
HOME = (0.0,) * len(ARM_JOINTS)

PIPELINE = 'pilz_industrial_motion_planner'
PLANNER = 'PTP'
# The team's speed, the 1.0 defaults of joint_limits.yaml (#247): peak 0.26 rad/s, just under the
# 15 deg/s (0.2618 rad/s) check. Set explicitly so a changed default cannot change the route.
VELOCITY_SCALING = 1.0
ACCELERATION_SCALING = 1.0
PLANNING_TIME_S = 5.0

# Every point at least 10 deg inside the URDF limits (#37), or no nearer than the first (#261).
LIMIT_MARGIN = math.radians(10.0)
ARM_MAX_SPEED = math.radians(15.0)  # 0.262 rad/s: joints 4 and 5 with a load (#33, #261)
END_TOLERANCE = 1e-3  # rad, how far a plan's last point may be from the target
JOINT_TOLERANCE = 1e-4  # rad, the goal constraint given to the planner
TRAVEL_WARNING = math.radians(120.0)  # a longer move takes over 8 s at 0.26 rad/s
J5_MIN_TRAVEL = math.radians(15.0)  # J5 must move this much in one goal, or it has no data
QUATERNION_TOLERANCE = 1e-3  # |q| may differ from 1 by this much
DIGEST_DECIMALS = 6  # plans are compared rounded to the micro-radian / microsecond
HOLD_S = 2.0  # at the goal, between the move there and the move back

SERVER_TIMEOUT_S = 5.0
ANSWER_TIMEOUT_S = 15.0  # planning (5 s) plus margin, or one IK answer
RESULT_MARGIN_S = 30.0  # past the plan's duration: move_group itself aborts at 1.1 x + 1.2 s
CANCEL_TIMEOUT_S = 5.0
SPIN_STEP_S = 0.1  # spin in short steps: Ctrl-C is raised in Python only when the wait returns
NS_PER_S = 1_000_000_000

# The driver's status on /diagnostics (thermal_park.py and run_goals.py read the same keys).
HARDWARE_ID = 'positronic_arm'
TEMPERATURE_KEY_PREFIX = 'temperature_c/'
# thermal_park.py parks the arm at 65 degC, the driver cuts the torque at 70: a run starts only
# under run_goals.py's default limit, so the park never moves the arm during a measured move.
MAX_TEMP_C = 55
READ_TEMPS_S = 5.0  # the driver publishes its status about once a second

EXIT_OK, EXIT_FAILED, EXIT_BAD_INPUT = 0, 1, 2
ARM_DOMAIN_ID = 17  # the real arm's ROS domain: --platform gazebo is refused there


# --- Pure functions: no ROS graph, tested with pytest ----------------------------------------

def _numbers(value, count, what):
    """Return `value` as a list of `count` finite floats, or raise ValueError naming `what`."""
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError(f'{what}: expected a list of {count} numbers')
    numbers = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise ValueError(f'{what}: {item!r} is not a number')
        if not math.isfinite(item):
            raise ValueError(f'{what}: {item} is not a finite number')
        numbers.append(float(item))
    return numbers


def load_goals(text):
    """
    Parse goals.yaml into {name: goal}, in file order.

    A goal is {'position': [x, y, z] m, 'orientation': [x, y, z, w], 'seed': 6 rad,
    'ik_joints': 6 rad or None, 'start': 6 rad or None}. The seed defaults to home; no start
    means the goal runs from home. Anything else raises ValueError.
    """
    data = yaml.safe_load(text)
    if not isinstance(data, dict):
        raise ValueError('goals file: expected a mapping with frame, link and goals')
    if data.get('frame') != FRAME:
        raise ValueError(f"goals file: frame is '{data.get('frame')}', not '{FRAME}'")
    if data.get('link') != TIP_LINK:
        raise ValueError(f"goals file: link is '{data.get('link')}', not '{TIP_LINK}'")
    entries = data.get('goals')
    if not isinstance(entries, dict) or not entries:
        raise ValueError('goals file: no goals')
    count = len(ARM_JOINTS)
    goals = {}
    for name, entry in entries.items():
        if not isinstance(entry, dict):
            raise ValueError(f'{name}: expected a mapping')
        orientation = _numbers(entry.get('orientation'), 4, f'{name} orientation')
        norm = math.sqrt(sum(value * value for value in orientation))
        if abs(norm - 1.0) > QUATERNION_TOLERANCE:
            raise ValueError(f'{name} orientation: |q| is {norm:.4f}, not 1')
        ik_joints = entry.get('ik_joints')
        start = entry.get('start')
        goals[str(name)] = {
            'position': _numbers(entry.get('position'), 3, f'{name} position'),
            'orientation': orientation,
            'seed': _numbers(entry.get('seed', list(HOME)), count, f'{name} seed'),
            'ik_joints': (None if ik_joints is None
                          else _numbers(ik_joints, count, f'{name} ik_joints')),
            'start': None if start is None else _numbers(start, count, f'{name} start'),
        }
    return goals


def urdf_arm_limits(urdf_text):
    """Return {arm joint: (lower, upper)} in rad from a URDF; a missing arm joint raises."""
    limits = {}
    for joint in ElementTree.fromstring(urdf_text).findall('joint'):
        limit = joint.find('limit')
        if joint.get('name') in ARM_JOINTS and limit is not None:
            limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    missing = [name for name in ARM_JOINTS if name not in limits]
    if missing:
        raise ValueError(f'the URDF has no limits for {", ".join(missing)}')
    return limits


def no_nearer_the_limit(value, start, lower, upper, margin):
    """Return True when `value`, within margin of a limit, is inside it, no nearer than start."""
    if value < lower + margin:
        return lower <= value and value >= start
    return value <= upper and value <= start


def check_joints(positions, limits, label, margin=LIMIT_MARGIN, start=None):
    """
    Return problems for every position that is not finite or less than margin inside.

    With `start` (the plan's first point), a position less than margin inside is accepted when
    it is inside the limits and no nearer that limit than its start: the arm moves away from the
    limit or stays, as from the rest pose, J3 3 deg from its limit (#261).
    """
    problems = []
    for i, (name, value) in enumerate(zip(ARM_JOINTS, positions)):
        lower, upper = limits[name]
        if not math.isfinite(value):
            problems.append(f'{label} {name}: {value} is not a finite number')
        elif lower + margin <= value <= upper - margin:
            continue
        elif start is None or not no_nearer_the_limit(value, start[i], lower, upper, margin):
            problems.append(
                f'{label} {name}: {math.degrees(value):.1f} deg, allowed '
                f'{math.degrees(lower + margin):.1f} to {math.degrees(upper - margin):.1f}')
    return problems


def seconds(duration):
    """Return a builtin_interfaces/Duration as float seconds."""
    return duration.sec + duration.nanosec / NS_PER_S


def check_plan(trajectory, target, limits, max_speed=ARM_MAX_SPEED):
    """
    Return why a JointTrajectory must not run, or [] if it may.

    It must name exactly the arm joints, have finite positions and velocities, increasing
    times, every point LIMIT_MARGIN inside the limits, no velocity above max_speed, and end
    within END_TOLERANCE of `target` (in ARM_JOINTS order). The first point is where the arm
    already is, so it only has to be inside the limits, not LIMIT_MARGIN inside; a later point
    less than LIMIT_MARGIN inside is accepted only for joints no nearer the limit than there.
    """
    if not trajectory.points:
        return ['the plan has no points']
    if sorted(trajectory.joint_names) != sorted(ARM_JOINTS):
        return [f'the plan moves {list(trajectory.joint_names)}, not the arm joints']
    columns = [list(trajectory.joint_names).index(name) for name in ARM_JOINTS]
    problems = []
    previous = -1.0
    first = None
    for i, point in enumerate(trajectory.points):
        label = f'point {i}'
        if len(point.positions) != len(columns) or len(point.velocities) != len(columns):
            return [f'{label}: {len(point.positions)} positions and {len(point.velocities)} '
                    f'velocities for {len(columns)} joints']
        time_s = seconds(point.time_from_start)
        if not time_s > previous:
            problems.append(f'{label}: time {time_s} s is not after {previous} s')
        previous = time_s
        positions = [point.positions[c] for c in columns]
        if i == 0:
            first = positions
            problems += check_joints(positions, limits, label, margin=0.0)
        else:
            problems += check_joints(positions, limits, label, start=first)
        for name, c in zip(ARM_JOINTS, columns):
            speed = point.velocities[c]
            if not math.isfinite(speed):
                problems.append(f'{label} {name}: velocity {speed} is not a finite number')
            elif abs(speed) > max_speed:
                problems.append(f'{label} {name}: {abs(speed):.3f} rad/s, allowed '
                                f'{max_speed:.3f}')
    if problems:
        return problems
    last = [trajectory.points[-1].positions[c] for c in columns]
    for name, end, goal in zip(ARM_JOINTS, last, target):
        if abs(end - goal) > END_TOLERANCE:
            problems.append(f'the plan ends {name} at {end:.4f} rad, not at {goal:.4f}')
    return problems


def plan_request(goal_joints, start=None):
    """
    Build a GetMotionPlan request for Pilz PTP to `goal_joints` (ARM_JOINTS order, rad).

    start=None plans from the arm's current state; a list plans from exactly that pose.
    """
    request = GetMotionPlan.Request()
    motion = request.motion_plan_request
    motion.pipeline_id = PIPELINE
    motion.planner_id = PLANNER
    motion.group_name = GROUP
    motion.num_planning_attempts = 1
    motion.allowed_planning_time = PLANNING_TIME_S
    motion.max_velocity_scaling_factor = VELOCITY_SCALING
    motion.max_acceleration_scaling_factor = ACCELERATION_SCALING
    if start is None:
        motion.start_state.is_diff = True
    else:
        motion.start_state.joint_state.name = list(ARM_JOINTS)
        motion.start_state.joint_state.position = [float(value) for value in start]
    motion.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=float(value), tolerance_above=JOINT_TOLERANCE,
                        tolerance_below=JOINT_TOLERANCE, weight=1.0)
        for name, value in zip(ARM_JOINTS, goal_joints)])]
    return request


def ik_request(goal):
    """Build a GetPositionIK request for the goal's pose of TIP_LINK, seeded at goal['seed']."""
    request = GetPositionIK.Request()
    ik = request.ik_request
    ik.group_name = GROUP
    ik.ik_link_name = TIP_LINK
    ik.avoid_collisions = True
    ik.timeout.sec = 1
    ik.robot_state.joint_state.name = list(ARM_JOINTS)
    ik.robot_state.joint_state.position = list(goal['seed'])
    ik.pose_stamped.header.frame_id = FRAME
    pose = ik.pose_stamped.pose
    pose.position.x, pose.position.y, pose.position.z = goal['position']
    o = pose.orientation
    o.x, o.y, o.z, o.w = goal['orientation']
    return request


def joints_from_state(joint_state):
    """Return the arm joints of a sensor_msgs/JointState in ARM_JOINTS order; missing raises."""
    names = list(joint_state.name)
    missing = [name for name in ARM_JOINTS if name not in names]
    if missing:
        raise ValueError(f'no value for {", ".join(missing)}')
    return [joint_state.position[names.index(name)] for name in ARM_JOINTS]


def origin(goal):
    """Return (joints, name) of where the goal's moves start and end: its start, or home."""
    return (HOME, 'home') if goal['start'] is None else (goal['start'], 'start')


def travel_report(goals):
    """
    Return (lines, warnings) on how far each joint travels to each goal's ik_joints.

    The travel is from the goal's start, or from home when it has none.

    A warning for every travel above TRAVEL_WARNING, and one if J5 never moves J5_MIN_TRAVEL:
    the report compares every joint, so each one has to move in at least one goal.
    """
    lines, warnings = [], []
    j5 = ARM_JOINTS.index('joint6_to_joint5')
    j5_moves = False
    for name, goal in goals.items():
        joints = goal['ik_joints']
        if joints is None:
            warnings.append(f'{name}: no ik_joints yet')
            continue
        first, where = origin(goal)
        travel = [value - start for value, start in zip(joints, first)]
        lines.append(f'{name}: ' + ', '.join(f'{math.degrees(v):7.1f}' for v in travel)
                     + f' deg from {where}')
        for joint, value in zip(ARM_JOINTS, travel):
            if abs(value) > TRAVEL_WARNING:
                warnings.append(f'{name} {joint}: travels {math.degrees(abs(value)):.0f} deg')
        j5_moves = j5_moves or abs(travel[j5]) >= J5_MIN_TRAVEL
    if not j5_moves:
        warnings.append(f'J5 moves less than {math.degrees(J5_MIN_TRAVEL):.0f} deg in every '
                        'goal: the report has no J5 data')
    return lines, warnings


def plan_digest(trajectory):
    """Return a short sha256 of a JointTrajectory, rounded so equal plans give equal digests."""
    digest = hashlib.sha256()
    digest.update(','.join(trajectory.joint_names).encode())
    for point in trajectory.points:
        values = [seconds(point.time_from_start), *point.positions, *point.velocities]
        digest.update(','.join(f'{v:.{DIGEST_DECIMALS}f}' for v in values).encode())
    return digest.hexdigest()[:16]


def describe_plan(trajectory):
    """Return 'N points, T s, peak V rad/s' for a JointTrajectory."""
    duration = seconds(trajectory.points[-1].time_from_start) if trajectory.points else 0.0
    peak = max((abs(v) for p in trajectory.points for v in p.velocities), default=0.0)
    return f'{len(trajectory.points)} points, {duration:.2f} s, peak {peak:.3f} rad/s'


def missing_scene_objects(required, present):
    """Return the required object ids that the planning scene does not have, sorted."""
    return sorted(set(required) - set(present))


def temperatures_from(message):
    """Return {joint: degC} from the driver's status in a DiagnosticArray, or None if absent."""
    for status in message.status:
        if status.hardware_id != HARDWARE_ID:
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


def heat_problem(temperatures):
    """Return why the arm must not move now, or None when every arm servo is under MAX_TEMP_C."""
    if not temperatures:
        return f'no servo temperatures on {DIAGNOSTICS_TOPIC}'
    missing = [joint for joint in ARM_JOINTS if joint not in temperatures]
    if missing:
        return f'no temperature for {", ".join(missing)} on {DIAGNOSTICS_TOPIC}'
    joint = max(temperatures, key=temperatures.get)
    if temperatures[joint] >= MAX_TEMP_C:
        return f'{joint} at {temperatures[joint]} degC (limit {MAX_TEMP_C})'
    return None


# --- ROS part ----------------------------------------------------------------------------------

class Failed(Exception):
    """A step failed: the message says which and why. Nothing more is sent after it."""


class MoveGroupClient(Node):
    """Plans with Pilz PTP, checks each plan, and runs exactly that plan on move_group."""

    def __init__(self, limits):
        super().__init__('send_goals')
        self.limits = limits
        self._plan = self.create_client(GetMotionPlan, PLAN_SERVICE)
        self._ik = self.create_client(GetPositionIK, IK_SERVICE)
        self._scene = self.create_client(GetPlanningScene, SCENE_SERVICE)
        self._execute = ActionClient(self, ExecuteTrajectory, EXECUTE_ACTION)
        self._executor = SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self)

    def _spin_until(self, future, timeout_s):
        """Spin until `future` is done (True) or `timeout_s` has passed (False)."""
        deadline = time.monotonic() + timeout_s
        while not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            self._executor.spin_once(timeout_sec=min(SPIN_STEP_S, remaining))
        return True

    def _call(self, client, name, request):
        if not client.wait_for_service(timeout_sec=SERVER_TIMEOUT_S):
            raise Failed(f'no {name} service after {SERVER_TIMEOUT_S} s: is move_group running?')
        future = client.call_async(request)
        if not self._spin_until(future, ANSWER_TIMEOUT_S):
            raise Failed(f'{name} did not answer in {ANSWER_TIMEOUT_S} s')
        return future.result()

    def scene_objects(self):
        """Return the ids of the collision objects move_group has."""
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        response = self._call(self._scene, SCENE_SERVICE, request)
        return [obj.id for obj in response.scene.world.collision_objects]

    def solve_ik(self, goal):
        """Return the goal's joints (ARM_JOINTS order) from /compute_ik, or raise Failed."""
        response = self._call(self._ik, IK_SERVICE, ik_request(goal))
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise Failed(f'no IK solution from the seed (MoveIt error {response.error_code.val})')
        try:
            return joints_from_state(response.solution.joint_state)
        except ValueError as exc:
            raise Failed(f'{IK_SERVICE} answered {exc}') from None

    def plan(self, goal_joints, start=None):
        """Ask Pilz PTP for a RobotTrajectory to goal_joints, check it, or raise Failed."""
        response = self._call(self._plan, PLAN_SERVICE, plan_request(goal_joints, start))
        result = response.motion_plan_response
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise Failed(f'Pilz {PLANNER} found no plan (MoveIt error {result.error_code.val})')
        problems = check_plan(result.trajectory.joint_trajectory, goal_joints, self.limits)
        if problems:
            raise Failed('the plan was refused, nothing sent:\n  ' + '\n  '.join(problems))
        return result.trajectory

    def execute(self, trajectory):
        """Run exactly `trajectory` on move_group. Ctrl-C cancels it. Raise Failed if not OK."""
        if not self._execute.wait_for_server(timeout_sec=SERVER_TIMEOUT_S):
            raise Failed(f'no {EXECUTE_ACTION} action after {SERVER_TIMEOUT_S} s')
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        duration = seconds(trajectory.joint_trajectory.points[-1].time_from_start)
        goal_future = None
        try:
            goal_future = self._execute.send_goal_async(goal)
            if not self._spin_until(goal_future, ANSWER_TIMEOUT_S):
                raise Failed(f'{EXECUTE_ACTION} did not answer the goal: it may still run it, '
                             'stop the arm with the e-stop')
            handle = goal_future.result()
            if not handle.accepted:
                raise Failed(f'{EXECUTE_ACTION} did not accept the plan; the arm did not move')
            result_future = handle.get_result_async()
            if not self._spin_until(result_future, duration + RESULT_MARGIN_S):
                raise Failed(f'no result {RESULT_MARGIN_S} s after the plan should have ended: '
                             'check the arm is still, or stop it with the e-stop')
        except KeyboardInterrupt:
            raise Failed(self._cancel(goal_future)) from None
        code = result_future.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise Failed(f'the execution ended with MoveIt error {code}')

    def _cancel(self, goal_future):
        """
        Ctrl-C with a goal out: cancel it once accepted, and say what happened.

        "Canceled" only once move_group accepted the cancel and the goal's result says so: a
        refused cancel, or a cancel with no result, may leave the arm moving.
        """
        if goal_future is None:
            return 'Ctrl-C: nothing was sent'
        print('\nCtrl-C: canceling the move...', flush=True)
        if not self._spin_until(goal_future, CANCEL_TIMEOUT_S) or \
                not goal_future.result().accepted:
            return 'Ctrl-C: the move was not accepted; check the arm is still'
        handle = goal_future.result()
        cancel_future = handle.cancel_goal_async()
        if not self._spin_until(cancel_future, CANCEL_TIMEOUT_S):
            return f'Ctrl-C: no answer to the cancel in {CANCEL_TIMEOUT_S} s: use the e-stop'
        # A refused cancel shows as a return code (rclcpp servers) or as no goal in
        # goals_canceling with ERROR_NONE (rclpy servers): check both.
        answer = cancel_future.result()
        if answer.return_code != CancelGoal.Response.ERROR_NONE or not answer.goals_canceling:
            return (f'Ctrl-C: move_group refused the cancel (code {answer.return_code}, '
                    f'{len(answer.goals_canceling)} goals canceling): if the arm is still '
                    'moving, use the e-stop')
        result_future = handle.get_result_async()
        if not self._spin_until(result_future, CANCEL_TIMEOUT_S):
            return (f'Ctrl-C: cancel accepted, but no result in {CANCEL_TIMEOUT_S} s: check the '
                    'arm is still, or stop it with the e-stop')
        if result_future.result().status != GoalStatus.STATUS_CANCELED:
            return (f'Ctrl-C: the move ended with status {result_future.result().status}, not '
                    'canceled: check the arm is still')
        return 'Ctrl-C: the move was canceled'

    def temperatures(self):
        """Return {joint: degC} from /diagnostics, or None if none came in READ_TEMPS_S."""
        seen = {}

        def on_diagnostics(message):
            temperatures = temperatures_from(message)
            if temperatures:
                seen['temperatures'] = temperatures

        subscription = self.create_subscription(DiagnosticArray, DIAGNOSTICS_TOPIC,
                                                on_diagnostics, 10)
        deadline = time.monotonic() + READ_TEMPS_S
        while 'temperatures' not in seen and time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=SPIN_STEP_S)
        self.destroy_subscription(subscription)
        return seen.get('temperatures')

    def plan_and_run(self, label, goal_joints, start=None):
        """Plan, check, print and run one move."""
        trajectory = self.plan(goal_joints, start)
        print(f'{label}: {describe_plan(trajectory.joint_trajectory)}. Running...', flush=True)
        self.execute(trajectory)
        print(f'{label}: done', flush=True)


def default_urdf():
    """Return the installed URDF whose limits the plans are checked against."""
    return os.path.join(get_package_share_directory('positronic_description'), 'urdf',
                        'mycobot_280_jn_sim', 'mycobot_280_jn.urdf')


def check_goals(goals, limits, bounds):
    """Return problems with the goals before anything is sent: work box, ik_joints, start."""
    problems = []
    for name, goal in goals.items():
        reason = go_to_point.check_point(tuple(goal['position']), bounds)
        if reason:
            problems.append(f'{name}: {reason}')
        problems += check_joints(goal['seed'], limits, f'{name} seed', margin=0.0)
        if goal['ik_joints'] is not None:
            problems += check_joints(goal['ik_joints'], limits, f'{name} ik_joints')
        if goal['start'] is not None:
            problems += check_joints(goal['start'], limits, f'{name} start')
    return problems


def run_solve_ik(node, goals):
    """Print the ik_joints of every goal and the travel report; True if every goal solved."""
    solved = True
    for name, goal in goals.items():
        try:
            joints = node.solve_ik(goal)
        except Failed as exc:
            print(f'{name}: {exc}')
            solved = False
            continue
        problems = check_joints(joints, node.limits, name)
        if problems:
            print(f'{name}: the IK answer is too close to a limit:\n  ' + '\n  '.join(problems))
            solved = False
        goal['ik_joints'] = joints
        print(f'{name}:\n    ik_joints: [' + ', '.join(f'{v:.4f}' for v in joints) + ']')
    lines, warnings = travel_report(goals)
    print('\n'.join(lines + [f'WARNING: {w}' for w in warnings]))
    return solved


def run_plan_only(node, goals):
    """Plan home (or start) -> goal and back for every goal, print the digests; True if all."""
    ok = True
    for name, goal in goals.items():
        first, where = origin(goal)
        try:
            there = node.plan(goal['ik_joints'], start=first)
            back = node.plan(first, start=goal['ik_joints'])
        except Failed as exc:
            print(f'{name}: {exc}')
            ok = False
            continue
        for label, trajectory in ((f'{where} -> goal', there), (f'goal -> {where}', back)):
            joint_trajectory = trajectory.joint_trajectory
            print(f'{name} {label}: {describe_plan(joint_trajectory)}, '
                  f'digest {plan_digest(joint_trajectory)}')
    return ok


def run_goal(node, name, goal):
    """
    MOVE THE ARM: to home, home -> goal from exactly home, hold, goal -> home.

    A goal with a start: to the start, hold, start -> goal, hold, goal -> start, each planned
    from where the arm is. With a load a joint settles past move_group's allowed_start_tolerance
    of 0.04 rad (2.3 deg; up to 3.5 deg on J2, docs/03_verification/j5_under_load), so a plan from
    exactly the start would be refused. The targets are the same fixed joints; the digests of
    --plan-only are for the plans from exactly the start.
    """
    if goal['start'] is not None:
        try:
            node.plan_and_run('current -> start', goal['start'])
            time.sleep(HOLD_S)
            node.plan_and_run(f'start -> {name}', goal['ik_joints'])
            time.sleep(HOLD_S)
            node.plan_and_run(f'{name} -> start', goal['start'])
        finally:
            # Also after a failure or a Ctrl-C: the arm may stop in the loaded pose.
            print(f'The arm may be in a loaded pose of {name}: send it to rest before it heats.',
                  flush=True)
        return
    node.plan_and_run('current -> home', HOME)
    node.plan_and_run(f'home -> {name}', goal['ik_joints'], start=HOME)
    time.sleep(HOLD_S)
    node.plan_and_run(f'{name} -> home', HOME, start=goal['ik_joints'])


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goals', required=True, help='the goals.yaml file')
    parser.add_argument('--goal', help='run only this goal (required to move the arm)')
    parser.add_argument('--platform', choices=('arm', 'gazebo'),
                        help='required to move: on the arm the servo temperatures are checked')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--solve-ik', action='store_true',
                      help='print ik_joints for goals.yaml; no motion')
    mode.add_argument('--plan-only', action='store_true',
                      help='plan and print digests; no motion')
    return parser.parse_args(argv)


def prepare(args):
    """Load and check the goals, limits and work box; return (goals, limits) or raise."""
    with open(args.goals, encoding='utf-8') as fh:
        goals = load_goals(fh.read())
    with open(default_urdf(), encoding='utf-8') as fh:
        limits = urdf_arm_limits(fh.read())
    bounds = go_to_point.workspace_bounds(go_to_point.load_scene(go_to_point.scene_file()))
    if args.goal is not None:
        if args.goal not in goals:
            raise ValueError(f"no goal '{args.goal}' in {args.goals}: {', '.join(goals)}")
        goals = {args.goal: goals[args.goal]}
    elif not (args.solve_ik or args.plan_only):
        raise ValueError('give --goal NAME to move the arm: one goal per recorded run')
    if not (args.solve_ik or args.plan_only) and args.platform is None:
        raise ValueError('give --platform arm or gazebo to move: on the arm the servo '
                         'temperatures are checked first')
    problems = check_goals(goals, limits, bounds)
    if problems:
        raise ValueError('\n  '.join(['the goals were refused, nothing sent:'] + problems))
    if not args.solve_ik:
        unsolved = [name for name, goal in goals.items() if goal['ik_joints'] is None]
        if unsolved:
            raise ValueError(f'no ik_joints for {", ".join(unsolved)}: run --solve-ik first')
    return goals, limits


def main(argv=None):
    argv = sys.argv if argv is None else argv
    args = parse_args(argv[1:])
    try:
        goals, limits = prepare(args)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError,
            ElementTree.ParseError) as exc:
        print(f'Refused: {exc}')
        return EXIT_BAD_INPUT

    # No rclpy signal handler: Ctrl-C stays a KeyboardInterrupt, so a cancel can still go out.
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = MoveGroupClient(limits)
    try:
        if args.platform == 'gazebo' and node.context.get_domain_id() == ARM_DOMAIN_ID:
            print(f'Refused, nothing sent: --platform gazebo on domain {ARM_DOMAIN_ID}, the real '
                  "arm's: use --platform arm there.")
            return EXIT_BAD_INPUT
        if args.solve_ik:
            return EXIT_OK if run_solve_ik(node, goals) else EXIT_FAILED
        if args.plan_only:
            return EXIT_OK if run_plan_only(node, goals) else EXIT_FAILED
        required = [obj['id'] for obj in
                    go_to_point.load_scene(go_to_point.scene_file()).get('objects', [])]
        missing = missing_scene_objects(required, node.scene_objects())
        if missing:
            print(f'move_group has no {", ".join(missing)} (#42): is planning_scene.py '
                  'running? Nothing was sent.')
            return EXIT_FAILED
        # Read in Gazebo too: the arm also runs on other domains than 17, so a run given
        # --platform gazebo by mistake is still refused when the arm's servos are hot.
        temperatures = node.temperatures()
        if args.platform == 'arm' or temperatures is not None:
            problem = heat_problem(temperatures)
            if problem:
                print(f'Refused, nothing sent: {problem}. Let the arm cool first.')
                return EXIT_FAILED
            print('Servo temperatures: ' + ', '.join(
                f'{joint} {value}' for joint, value in sorted(temperatures.items())) + ' degC')
        print(f'Moving the arm through {args.goal} with Pilz {PLANNER}. Ctrl-C cancels.',
              flush=True)
        run_goal(node, args.goal, goals[args.goal])
        return EXIT_OK
    except Failed as exc:
        print(f'Stopped: {exc}')
        return EXIT_FAILED
    except KeyboardInterrupt:
        # A Ctrl-C while planning, during the hold, or a second one while a move is being
        # canceled: a move may still be running.
        print('\nInterrupted: a move may still be running. Check the arm is still, or stop it '
              'with the e-stop.')
        return EXIT_FAILED
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
