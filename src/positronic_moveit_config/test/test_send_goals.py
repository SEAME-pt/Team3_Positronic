# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #53: test scripts/send_goals.py without MoveIt. The pure functions with the normal case,
#   the edges (exactly at a limit, just past it, NaN, +-inf, an empty plan) and bad input:
#   goals.yaml, the URDF limits, the plan check, the Pilz requests, the travel report and the
#   digest. Then main() against a fake move_group (/plan_kinematic_path, /compute_ik,
#   /get_planning_scene, /execute_trajectory) in its own rclpy context, as
#   test_go_to_point.py does: a run sends three Pilz PTP requests and runs three plans; a plan
#   too fast, a failed execution or a missing scene object stop it; --plan-only and --solve-ik
#   never execute; no move_group has its own message; Ctrl-C during a move sends the cancel.
#   Then (PR review): the failure paths of the cancel: move_group refuses it, accepts it but
#   the move ends another way, accepts it with no result in time; and a Ctrl-C outside a move
#   does not claim that nothing is running.
# Follow-up prompt (#261):
#   Test a goal's `start`: bad values, at the 10 deg margin and just past it, the travel measured
#   from it, a run and --plan-only from it. And --platform: required to move; on the arm a run
#   starts only with every servo under 55 degC on /diagnostics (54 runs, exactly 55, no
#   reading and one servo with none send nothing); in Gazebo a run goes on without a reading
#   but not with a hot one, and Gazebo on domain 17 is refused. A run from a start ends with a
#   line saying the arm may be in a loaded pose, also when a move fails.
#   Then: from the new rest pose (J3 at -147.04 deg, 2.96 deg from its limit) a plan whose J3
#   moves away from the limit, or stays, is accepted; one whose J3 goes on towards -149 deg is
#   refused; a plan whose first point is clear and a later one enters the margin is refused.
#
# Follow-up prompt (#261 review, round 2):
#   Mirror it at the upper limit (2 deg under it: away accepted, 1 deg nearer refused); a point
#   equal to its start inside the margin is accepted, 1e-6 nearer or past the limit refused.
"""
Check send_goals.py: what it refuses, what it asks MoveIt for, and what it runs.

The fake move_group lives in its own rclpy context, spun in a thread; the script runs main() in
the default context. The service and action names are unique to this process, so a move_group
from another run on the same machine is never found.
"""

import importlib.util
import math
import os
import signal
import sys
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes, RobotTrajectory
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetPositionIK
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(PKG, 'scripts')
SCENE_YAML = os.path.join(PKG, 'config', 'planning_scene.yaml')

PREFIX = f'/test_{os.getpid()}'
ARM = ('joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
       'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6')
DEG = math.pi / 180.0
# Inside every limit by more than 10 deg, J5 moves 30 deg.
GOAL_JOINTS = [20 * DEG, -30 * DEG, -60 * DEG, 20 * DEG, 30 * DEG, 0.0]
CURRENT = [0.02, -0.01, 0.0, 0.01, 0.0, 0.0]  # where the fake arm rests: about 1 deg off home
PLAN_S = 10.0  # how long every fake plan lasts: 60 deg in 10 s is 6 deg/s, under 15 deg/s
PLAN_POINTS = 5
# The fake waits this long for a cancel before it gives up: only a broken cancel reaches it.
CANCEL_WAIT_S = 10.0
# Ctrl-C comes this long after an execution starts, so SIGINT lands while the script waits idle
# for the result, as a person's Ctrl-C does (the same margin as test_go_to_point.py).
SIGINT_DELAY_S = 0.5
# With cancel='slow' the result comes this long after the cancel; the test waits only
# SHORT_CANCEL_S for it, so it sees no result. 1.5 s of margin either way.
SLOW_RESULT_S = 2.0
SHORT_CANCEL_S = 0.5
# The fake publishes the servo temperatures every DIAGNOSTICS_PERIOD_S. A test with a reading
# lets the script wait READ_TEMPS_S for one, 10 periods; the others wait SHORT_READ_S, as most
# fakes publish none (Gazebo) and every run waits the whole time.
DIAGNOSTICS_PERIOD_S = 0.1
READ_TEMPS_S = 1.0
SHORT_READ_S = 0.3
COOL = {name: 40 for name in ARM}
RUN_G1 = ['--goal', 'G1', '--platform', 'gazebo']  # moves G1 in Gazebo
RUN_G1_ARM = ['--goal', 'G1', '--platform', 'arm']

GOALS_TEXT = """
frame: g_base
link: tcp
goals:
  G1:
    position: [0.20, 0.00, 0.10]
    orientation: [1.0, 0.0, 0.0, 0.0]
    ik_joints: [0.3491, -0.5236, -1.0472, 0.3491, 0.5236, 0.0]
  G2:
    position: [0.085, 0.147, 0.07]
    orientation: [0.866025, 0.5, 0.0, 0.0]
    seed: [1.4, -0.2, -2.0, 0.7, 0.0, 0.0]
"""

# A goal from a loaded start: J5 tilts 45 deg from the gripper down (T45 of #261).
START = [0.0, 0.0, -0.7854, -0.7854, 0.0, 0.0]
START_GOALS_TEXT = f"""
frame: g_base
link: tcp
goals:
  T45:
    position: [0.1467, 0.0488, 0.2454]
    orientation: [-0.353549, 0.853554, 0.353557, 0.146443]
    start: {START}
    ik_joints: [0.0, 0.0, -0.7854, -0.7854, 0.7854, 0.0]
"""


def load_script():
    """Import the script as a module, without running its main()."""
    sys.path.insert(0, SCRIPTS)
    spec = importlib.util.spec_from_file_location('send_goals', os.path.join(SCRIPTS,
                                                                             'send_goals.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def script():
    """Load the script, reading the source yaml and talking to this process's names."""
    module = load_script()
    module.PLAN_SERVICE = f'{PREFIX}/plan_kinematic_path'
    module.IK_SERVICE = f'{PREFIX}/compute_ik'
    module.SCENE_SERVICE = f'{PREFIX}/get_planning_scene'
    module.EXECUTE_ACTION = f'{PREFIX}/execute_trajectory'
    module.DIAGNOSTICS_TOPIC = f'{PREFIX}/diagnostics'
    module.READ_TEMPS_S = SHORT_READ_S
    module.SERVER_TIMEOUT_S = 1.0
    module.HOLD_S = 0.0
    module.go_to_point.scene_file = lambda: SCENE_YAML
    yield module
    rclpy.try_shutdown()


@pytest.fixture
def goals_file(tmp_path):
    path = tmp_path / 'goals.yaml'
    path.write_text(GOALS_TEXT)
    return str(path)


@pytest.fixture
def start_goals_file(tmp_path):
    path = tmp_path / 'start_goals.yaml'
    path.write_text(START_GOALS_TEXT)
    return str(path)


@pytest.fixture
def limits(script):
    with open(script.default_urdf(), encoding='utf-8') as fh:
        return script.urdf_arm_limits(fh.read())


def trajectory(start, end, speed=None, names=ARM, points=PLAN_POINTS, duration=PLAN_S):
    """Return a straight-line JointTrajectory, at its average speed unless `speed` is given."""
    traj = JointTrajectory(joint_names=list(names))
    for i in range(points):
        fraction = i / (points - 1)
        point = JointTrajectoryPoint()
        point.positions = [a + fraction * (b - a) for a, b in zip(start, end)]
        point.velocities = ([speed] * len(start) if speed is not None
                            else [(b - a) / duration for a, b in zip(start, end)])
        t = fraction * duration
        point.time_from_start.sec = int(t)
        point.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        traj.points.append(point)
    return traj


# --- goals.yaml ---------------------------------------------------------------------------------

def test_load_goals_reads_every_goal_in_order(script):
    goals = script.load_goals(GOALS_TEXT)
    assert list(goals) == ['G1', 'G2']
    assert goals['G1']['position'] == [0.20, 0.00, 0.10]
    assert goals['G1']['seed'] == [0.0] * 6  # no seed: home
    assert goals['G1']['ik_joints'] == pytest.approx(GOAL_JOINTS, abs=1e-4)
    assert goals['G2']['seed'] == [1.4, -0.2, -2.0, 0.7, 0.0, 0.0]
    assert goals['G2']['ik_joints'] is None


def replace(text, old, new):
    assert old in text
    return text.replace(old, new, 1)


@pytest.mark.parametrize('old, new', [
    ('frame: g_base', 'frame: world'),
    ('link: tcp', 'link: joint6_flange'),
    ('[0.20, 0.00, 0.10]', '[0.20, 0.00]'),
    ('[0.20, 0.00, 0.10]', '[0.20, .nan, 0.10]'),
    ('[0.20, 0.00, 0.10]', '[0.20, .inf, 0.10]'),
    ('[0.20, 0.00, 0.10]', '[0.20, -.inf, 0.10]'),
    ('[0.20, 0.00, 0.10]', '[0.20, true, 0.10]'),
    ('[0.20, 0.00, 0.10]', '[0.20, zero, 0.10]'),
    ('[1.0, 0.0, 0.0, 0.0]', '[1.0, 1.0, 0.0, 0.0]'),
    ('[1.0, 0.0, 0.0, 0.0]', '[1.0011, 0.0, 0.0, 0.0]'),
    ('ik_joints: [0.3491, -0.5236, -1.0472, 0.3491, 0.5236, 0.0]', 'ik_joints: [0.1, 0.2]'),
    ('seed: [1.4, -0.2, -2.0, 0.7, 0.0, 0.0]', 'seed: [1.4, -0.2, -2.0, 0.7, 0.0, .nan]'),
])
def test_load_goals_refuses_bad_input(script, old, new):
    with pytest.raises(ValueError):
        script.load_goals(replace(GOALS_TEXT, old, new))


@pytest.mark.parametrize('text', ['', '[]', 'frame: g_base\nlink: tcp\n',
                                  'frame: g_base\nlink: tcp\ngoals: {}\n',
                                  'frame: g_base\nlink: tcp\ngoals:\n  G1: 3\n'])
def test_load_goals_refuses_a_file_without_goals(script, text):
    with pytest.raises(ValueError):
        script.load_goals(text)


def test_quaternion_just_inside_the_tolerance_is_accepted(script):
    text = replace(GOALS_TEXT, '[1.0, 0.0, 0.0, 0.0]', '[1.0009, 0.0, 0.0, 0.0]')
    assert script.load_goals(text)['G1']['orientation'][0] == 1.0009


# --- limits and the plan check ------------------------------------------------------------------

def test_urdf_limits_cover_the_arm_joints(script, limits):
    assert sorted(limits) == sorted(ARM)
    assert limits['joint3_to_joint2'] == pytest.approx((-2.4434, 2.4434))


def test_urdf_without_an_arm_joint_is_refused(script):
    with pytest.raises(ValueError):
        script.urdf_arm_limits('<robot name="r"><joint name="joint2_to_joint1" type="revolute">'
                               '<limit lower="-1" upper="1"/></joint></robot>')


def test_check_joints_at_the_margin_and_just_past_it(script, limits):
    lower, upper = limits['joint2_to_joint1']
    margin = script.LIMIT_MARGIN
    assert script.check_joints([upper - margin] + [0.0] * 5, limits, 'x') == []
    assert script.check_joints([lower + margin] + [0.0] * 5, limits, 'x') == []
    assert len(script.check_joints([upper - margin + 1e-6] + [0.0] * 5, limits, 'x')) == 1
    assert len(script.check_joints([lower + margin - 1e-6] + [0.0] * 5, limits, 'x')) == 1


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_check_joints_refuses_non_finite_values(script, limits, value):
    assert len(script.check_joints([value] + [0.0] * 5, limits, 'x')) == 1


def test_check_plan_accepts_a_normal_plan(script, limits):
    assert script.check_plan(trajectory([0.0] * 6, GOAL_JOINTS), GOAL_JOINTS, limits) == []


def test_check_plan_accepts_the_joints_in_another_order(script, limits):
    order = list(reversed(ARM))
    plan = trajectory([0.0] * 6, list(reversed(GOAL_JOINTS)), names=order)
    assert script.check_plan(plan, GOAL_JOINTS, limits) == []


def test_check_plan_speed_at_the_limit_and_just_past_it(script, limits):
    at = script.ARM_MAX_SPEED
    assert script.check_plan(trajectory([0.0] * 6, GOAL_JOINTS, speed=at),
                             GOAL_JOINTS, limits) == []
    assert script.check_plan(trajectory([0.0] * 6, GOAL_JOINTS, speed=at + 1e-6),
                             GOAL_JOINTS, limits) != []
    assert script.check_plan(trajectory([0.0] * 6, GOAL_JOINTS, speed=-(at + 1e-6)),
                             GOAL_JOINTS, limits) != []


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_check_plan_refuses_non_finite_values(script, limits, value):
    plan = trajectory([0.0] * 6, GOAL_JOINTS)
    plan.points[2].velocities[1] = value
    assert script.check_plan(plan, GOAL_JOINTS, limits) != []
    plan = trajectory([0.0] * 6, GOAL_JOINTS)
    plan.points[2].positions[1] = value
    assert script.check_plan(plan, GOAL_JOINTS, limits) != []


def test_check_plan_refuses_an_empty_plan_and_other_joints(script, limits):
    assert script.check_plan(JointTrajectory(joint_names=list(ARM)), GOAL_JOINTS, limits) != []
    other = trajectory([0.0] * 6, GOAL_JOINTS, names=ARM[:5] + ('gripper_controller',))
    assert script.check_plan(other, GOAL_JOINTS, limits) != []
    short = trajectory([0.0] * 6, GOAL_JOINTS)
    short.points[1].velocities = [0.0] * 5
    assert script.check_plan(short, GOAL_JOINTS, limits) != []


def test_check_plan_refuses_times_that_do_not_increase(script, limits):
    plan = trajectory([0.0] * 6, GOAL_JOINTS)
    plan.points[2].time_from_start = plan.points[1].time_from_start
    assert script.check_plan(plan, GOAL_JOINTS, limits) != []


def test_check_plan_end_at_the_tolerance_and_just_past_it(script, limits):
    plan = trajectory([0.0] * 6, GOAL_JOINTS)
    target = list(GOAL_JOINTS)
    target[0] += script.END_TOLERANCE * 0.999
    assert script.check_plan(plan, target, limits) == []
    target[0] = GOAL_JOINTS[0] + script.END_TOLERANCE * 1.001
    assert script.check_plan(plan, target, limits) != []


def test_check_plan_margin_applies_after_the_first_point(script, limits):
    """The arm may rest 5 deg from a limit, but no plan may take it there."""
    near = limits['joint2_to_joint1'][1] - 5 * DEG
    start = [near] + [0.0] * 5
    assert script.check_plan(trajectory(start, GOAL_JOINTS), GOAL_JOINTS, limits) == []
    assert script.check_plan(trajectory([0.0] * 6, start), start, limits) != []


REST_J3 = -147.04 * DEG  # J3 of the rest pose (#261): 2.96 deg from its -150 deg limit


def test_check_plan_from_inside_the_margin_moving_away_or_staying(script, limits):
    start = [0.0, 0.0, REST_J3, 0.0, 0.0, 0.0]
    away = [0.0, 0.0, -130 * DEG, 0.0, 0.0, 0.0]
    plan = trajectory(start, away)
    # Point 1 (-142.8 deg) is still inside the 10 deg margin: accepted, further from the limit.
    assert script.check_plan(plan, away, limits) == []
    still = [10 * DEG, 0.0, REST_J3, 0.0, 0.0, 0.0]
    assert script.check_plan(trajectory(start, still), still, limits) == []


def test_check_plan_from_inside_the_margin_towards_the_limit_is_refused(script, limits):
    start = [0.0, 0.0, REST_J3, 0.0, 0.0, 0.0]
    nearer = [0.0, 0.0, -149 * DEG, 0.0, 0.0, 0.0]
    problems = script.check_plan(trajectory(start, nearer), nearer, limits)
    assert problems != []
    assert all('joint4_to_joint3' in problem for problem in problems)


def test_check_plan_from_inside_the_upper_margin_moving_away_or_nearer(script, limits):
    upper = limits['joint2_to_joint1'][1]
    start = [upper - 2 * DEG] + [0.0] * 5
    away = [upper - 5 * DEG] + [0.0] * 5
    assert script.check_plan(trajectory(start, away), away, limits) == []
    nearer = [upper - 1 * DEG] + [0.0] * 5
    assert script.check_plan(trajectory(start, nearer), nearer, limits) != []


def test_check_joints_inside_the_margin_at_the_start_or_just_nearer(script, limits):
    lower = limits['joint4_to_joint3'][0]
    start = [0.0, 0.0, lower + 5 * DEG, 0.0, 0.0, 0.0]
    assert script.check_joints(start, limits, 'point 1', start=start) == []
    nearer = [0.0, 0.0, start[2] - 1e-6, 0.0, 0.0, 0.0]
    assert script.check_joints(nearer, limits, 'point 1', start=start) != []
    past = [0.0, 0.0, lower - 1 * DEG, 0.0, 0.0, 0.0]
    assert script.check_joints(past, limits, 'point 1', start=start) != []


def test_check_plan_into_the_margin_from_a_clear_start_is_refused(script, limits):
    start = [0.0, 0.0, -100 * DEG, 0.0, 0.0, 0.0]
    into = [0.0, 0.0, -145 * DEG, 0.0, 0.0, 0.0]
    assert script.check_plan(trajectory(start, into), into, limits) != []


# --- requests, report, digest -------------------------------------------------------------------

def test_plan_request_is_pilz_ptp_from_an_exact_start(script):
    request = script.plan_request(GOAL_JOINTS, start=[0.0] * 6).motion_plan_request
    assert (request.pipeline_id, request.planner_id) == ('pilz_industrial_motion_planner', 'PTP')
    assert request.group_name == 'arm'
    assert request.max_velocity_scaling_factor == 1.0
    assert request.max_acceleration_scaling_factor == 1.0
    assert not request.start_state.is_diff
    assert list(request.start_state.joint_state.name) == list(ARM)
    assert list(request.start_state.joint_state.position) == [0.0] * 6
    constraints = request.goal_constraints[0].joint_constraints
    assert [c.joint_name for c in constraints] == list(ARM)
    assert [c.position for c in constraints] == pytest.approx(GOAL_JOINTS)


def test_plan_request_without_start_plans_from_the_current_state(script):
    request = script.plan_request(GOAL_JOINTS).motion_plan_request
    assert request.start_state.is_diff
    assert list(request.start_state.joint_state.name) == []


def test_ik_request_asks_for_tcp_in_g_base_from_the_seed(script):
    goal = script.load_goals(GOALS_TEXT)['G2']
    ik = script.ik_request(goal).ik_request
    assert (ik.group_name, ik.ik_link_name) == ('arm', 'tcp')
    assert ik.avoid_collisions
    assert ik.pose_stamped.header.frame_id == 'g_base'
    p, o = ik.pose_stamped.pose.position, ik.pose_stamped.pose.orientation
    assert (p.x, p.y, p.z) == pytest.approx(goal['position'])
    assert (o.x, o.y, o.z, o.w) == pytest.approx(goal['orientation'])
    assert list(ik.robot_state.joint_state.position) == goal['seed']


def test_travel_report_warns_for_long_moves_and_a_still_j5(script):
    goals = script.load_goals(GOALS_TEXT)
    goals['G1']['ik_joints'] = [0.0, 0.0, 2.2, 0.0, 0.0, 0.0]  # 126 deg on J3, J5 still
    lines, warnings = script.travel_report(goals)
    assert len(lines) == 1
    assert any('G1 joint4_to_joint3' in w for w in warnings)
    assert any('J5' in w for w in warnings)
    assert any('G2: no ik_joints' in w for w in warnings)


def test_travel_report_j5_at_the_threshold_is_enough(script):
    goals = script.load_goals(GOALS_TEXT)
    goals['G2']['ik_joints'] = [0.0, 0.0, 0.0, 0.0, script.J5_MIN_TRAVEL, 0.0]
    _, warnings = script.travel_report(goals)
    assert not any('J5' in w for w in warnings)


def test_digest_is_equal_for_equal_plans_and_differs_otherwise(script):
    a = trajectory([0.0] * 6, GOAL_JOINTS)
    b = trajectory([0.0] * 6, GOAL_JOINTS)
    b.points[2].positions[0] += 1e-8  # below the rounding: the same plan
    assert script.plan_digest(a) == script.plan_digest(b)
    b.points[2].positions[0] += 1e-4
    assert script.plan_digest(a) != script.plan_digest(b)


def test_goal_outside_the_work_box_is_refused(script, limits):
    bounds = script.go_to_point.workspace_bounds(script.go_to_point.load_scene(SCENE_YAML))
    goals = script.load_goals(GOALS_TEXT)
    assert script.check_goals(goals, limits, bounds) == []
    goals['G1']['position'] = [bounds['x'][1], 0.0, 0.10]  # on the front wall
    assert len(script.check_goals(goals, limits, bounds)) == 1


# --- servo temperatures -----------------------------------------------------------------------

def diagnostics(temperatures, hardware_id='positronic_arm'):
    """Return a DiagnosticArray with the driver's temperature keys, as the driver sends them."""
    status = DiagnosticStatus(hardware_id=hardware_id, values=[
        KeyValue(key=f'temperature_c/{joint}', value=str(value))
        for joint, value in temperatures.items()])
    return DiagnosticArray(status=[status])


def test_temperatures_from_reads_the_driver_status_only(script):
    assert script.temperatures_from(diagnostics({'j1': 40, 'j5': 52})) == {'j1': 40, 'j5': 52}
    assert script.temperatures_from(diagnostics({'j1': 40}, hardware_id='other')) is None
    message = diagnostics({'j1': 40})
    message.status[0].values.append(KeyValue(key='temperature_c/j2', value='n/a'))
    message.status[0].values.append(KeyValue(key='voltage', value='12'))
    assert script.temperatures_from(message) == {'j1': 40}


def test_heat_problem_at_the_limit_and_just_under(script):
    assert script.heat_problem({**COOL, ARM[4]: 54}) is None
    assert f'{ARM[4]} at 55 degC' in script.heat_problem({**COOL, ARM[4]: 55})
    assert 'no servo temperatures' in script.heat_problem(None)
    assert 'no servo temperatures' in script.heat_problem({})
    assert f'no temperature for {ARM[5]}' in script.heat_problem({j: 40 for j in ARM[:5]})


# --- a goal with a start ------------------------------------------------------------------------

def test_load_goals_reads_a_start(script):
    goals = script.load_goals(START_GOALS_TEXT)
    assert goals['T45']['start'] == pytest.approx(START)
    assert script.load_goals(GOALS_TEXT)['G1']['start'] is None


@pytest.mark.parametrize('new', [
    'start: [0.0, 0.0, -0.7854, -0.7854, 0.0]',  # five values
    'start: [0.0, 0.0, -0.7854, -0.7854, 0.0, x]',  # not a number
    'start: [0.0, 0.0, -0.7854, -0.7854, 0.0, .nan]',
    'start: [0.0, 0.0, -0.7854, -0.7854, 0.0, .inf]',
    'start: [0.0, 0.0, -0.7854, -0.7854, 0.0, -.inf]',
    'start: 0.0',
])
def test_load_goals_refuses_a_bad_start(script, new):
    with pytest.raises(ValueError, match='start'):
        script.load_goals(replace(START_GOALS_TEXT, f'start: {START}', new))


def test_start_at_the_margin_and_just_past_it(script, limits):
    bounds = script.go_to_point.workspace_bounds(script.go_to_point.load_scene(SCENE_YAML))
    goals = script.load_goals(START_GOALS_TEXT)
    upper = limits[ARM[0]][1] - script.LIMIT_MARGIN
    goals['T45']['start'][0] = upper
    assert script.check_goals(goals, limits, bounds) == []
    goals['T45']['start'][0] = upper + 1e-6
    problems = script.check_goals(goals, limits, bounds)
    assert len(problems) == 1 and 'T45 start' in problems[0]


def test_travel_report_measures_from_the_start(script):
    goals = script.load_goals(START_GOALS_TEXT)
    lines, warnings = script.travel_report(goals)
    # From the start only J5 moves, 45 deg; from home J3 and J4 would move 45 deg too.
    assert lines == ['T45:     0.0,     0.0,     0.0,     0.0,    45.0,     0.0 deg from start']
    assert warnings == []


# --- main() against a fake move_group -----------------------------------------------------------

class FakeMoveGroup:
    """
    The four move_group interfaces the script uses, keeping what they receive.

    plan_speed=None answers plans at their average speed; a number sets every velocity.
    execute[i] says how execution i ends ('ok', 'abort', 'until_cancel'); later ones are 'ok'.
    cancel says how a cancel is answered: 'accept' (then the move ends CANCELED), 'reject',
    'finish' (accepted, but the move ends SUCCEEDED) or 'slow' (accepted, result after
    SLOW_RESULT_S).
    ik=None fails every IK request. scene drops the ids in `missing`.
    temperatures={joint: degC} is published on /diagnostics as the driver does; None publishes
    nothing, as in Gazebo.
    """

    def __init__(self, plan_speed=None, execute=(), ik=GOAL_JOINTS, missing=(),
                 cancel='accept', temperatures=None):
        self.plan_speed = plan_speed
        self.steps = list(execute)
        self.ik = ik
        self.missing = set(missing)
        self.plans, self.executions, self.ik_requests = [], [], []
        self.cancels = 0
        self.cancel = cancel
        self.cancel_refused = threading.Event()
        self.context = rclpy.Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('fake_move_group', context=self.context)
        group = ReentrantCallbackGroup()
        self.node.create_service(GetMotionPlan, f'{PREFIX}/plan_kinematic_path', self.on_plan,
                                 callback_group=group)
        self.node.create_service(GetPositionIK, f'{PREFIX}/compute_ik', self.on_ik,
                                 callback_group=group)
        self.node.create_service(GetPlanningScene, f'{PREFIX}/get_planning_scene',
                                 self.on_scene, callback_group=group)
        self.server = ActionServer(
            self.node, ExecuteTrajectory, f'{PREFIX}/execute_trajectory',
            execute_callback=self.on_execute,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self.on_cancel,
            callback_group=group)
        if temperatures is not None:
            publisher = self.node.create_publisher(DiagnosticArray, f'{PREFIX}/diagnostics', 10)
            message = diagnostics(temperatures)
            self.node.create_timer(DIAGNOSTICS_PERIOD_S, lambda: publisher.publish(message),
                                   callback_group=group)
        self.executor = MultiThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def on_plan(self, request, response):
        motion = request.motion_plan_request
        self.plans.append(motion)
        start = CURRENT if motion.start_state.is_diff else list(
            motion.start_state.joint_state.position)
        end = [c.position for c in motion.goal_constraints[0].joint_constraints]
        result = response.motion_plan_response
        result.trajectory = RobotTrajectory(
            joint_trajectory=trajectory(start, end, speed=self.plan_speed))
        result.error_code.val = MoveItErrorCodes.SUCCESS
        return response

    def on_ik(self, request, response):
        self.ik_requests.append(request.ik_request)
        if self.ik is None:
            response.error_code.val = MoveItErrorCodes.NO_IK_SOLUTION
            return response
        response.solution.joint_state.name = list(ARM)
        response.solution.joint_state.position = list(self.ik)
        response.error_code.val = MoveItErrorCodes.SUCCESS
        return response

    def on_scene(self, _, response):
        with open(SCENE_YAML, encoding='utf-8') as fh:
            ids = [obj['id'] for obj in yaml.safe_load(fh)['objects']]
        response.scene.world.collision_objects = [
            CollisionObject(id=i) for i in ids if i not in self.missing]
        return response

    def on_cancel(self, _):
        self.cancels += 1
        if self.cancel == 'reject':
            self.cancel_refused.set()
            return CancelResponse.REJECT
        return CancelResponse.ACCEPT

    def on_execute(self, goal_handle):
        self.executions.append(goal_handle.request.trajectory)
        index = len(self.executions) - 1
        step = self.steps[index] if index < len(self.steps) else 'ok'
        result = ExecuteTrajectory.Result()
        if step == 'until_cancel':
            time.sleep(SIGINT_DELAY_S)
            os.kill(os.getpid(), signal.SIGINT)
            deadline = time.monotonic() + CANCEL_WAIT_S
            while not (goal_handle.is_cancel_requested or self.cancel_refused.is_set()) and \
                    time.monotonic() < deadline:
                time.sleep(0.01)
            if not goal_handle.is_cancel_requested:
                goal_handle.abort()  # refused or never asked: the move goes on, then fails
            elif self.cancel == 'finish':
                goal_handle.succeed()
                result.error_code.val = MoveItErrorCodes.SUCCESS
                return result
            else:
                if self.cancel == 'slow':
                    time.sleep(SLOW_RESULT_S)
                goal_handle.canceled()
            result.error_code.val = MoveItErrorCodes.PREEMPTED
            return result
        if step == 'abort':
            goal_handle.abort()
            result.error_code.val = MoveItErrorCodes.CONTROL_FAILED
            return result
        goal_handle.succeed()
        result.error_code.val = MoveItErrorCodes.SUCCESS
        return result

    def close(self):
        self.executor.shutdown()
        self.server.destroy()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        self.thread.join(timeout=2.0)


@pytest.fixture
def move_group(request):
    fake = FakeMoveGroup(**getattr(request, 'param', {}))
    yield fake
    fake.close()


def starts(fake):
    """Return each plan's start: 'current' or the explicit positions."""
    return ['current' if p.start_state.is_diff else list(p.start_state.joint_state.position)
            for p in fake.plans]


def test_run_goes_home_then_to_the_goal_and_back(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 0
    assert all((p.pipeline_id, p.planner_id) == ('pilz_industrial_motion_planner', 'PTP')
               for p in move_group.plans)
    joints = script.load_goals(GOALS_TEXT)['G1']['ik_joints']
    assert starts(move_group) == ['current', [0.0] * 6, pytest.approx(joints)]
    ends = [[c.position for c in p.goal_constraints[0].joint_constraints]
            for p in move_group.plans]
    assert ends == [[0.0] * 6, pytest.approx(joints), [0.0] * 6]
    assert len(move_group.executions) == 3
    assert capsys.readouterr().out.count(': done') == 3


@pytest.mark.parametrize('move_group', [{'plan_speed': 0.3}], indirect=True)
def test_a_plan_too_fast_is_never_executed(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    assert move_group.executions == []
    assert 'the plan was refused' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'execute': ['ok', 'abort']}], indirect=True)
def test_a_failed_execution_stops_the_run(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    assert len(move_group.executions) == 2
    assert f'MoveIt error {MoveItErrorCodes.CONTROL_FAILED}' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'missing': ['roof']}], indirect=True)
def test_a_missing_scene_object_sends_nothing(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    assert move_group.plans == [] and move_group.executions == []
    assert 'roof' in capsys.readouterr().out


def test_plan_only_executes_nothing_and_prints_the_digests(script, move_group, goals_file,
                                                           tmp_path, capsys):
    path = tmp_path / 'solved.yaml'
    path.write_text(replace(GOALS_TEXT, 'seed: [1.4, -0.2, -2.0, 0.7, 0.0, 0.0]',
                            'ik_joints: [0.3491, -0.5236, -1.0472, 0.3491, 0.5236, 0.0]'))
    assert script.main(['send_goals.py', '--goals', str(path), '--plan-only']) == 0
    assert move_group.executions == []
    assert all(not p.start_state.is_diff for p in move_group.plans)
    lines = [line for line in capsys.readouterr().out.splitlines() if 'digest' in line]
    assert len(lines) == 4
    # G1 and G2 have the same joints here, so their plans and digests are the same.
    assert lines[0].split('digest ')[1] == lines[2].split('digest ')[1]


def test_solve_ik_prints_the_joints_and_never_plans(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file, '--solve-ik']) == 0
    assert move_group.plans == [] and move_group.executions == []
    assert list(move_group.ik_requests[1].robot_state.joint_state.position) == \
        [1.4, -0.2, -2.0, 0.7, 0.0, 0.0]
    out = capsys.readouterr().out
    assert out.count('ik_joints: [0.3491, -0.5236, -1.0472, 0.3491, 0.5236, 0.0000]') == 2


@pytest.mark.parametrize('move_group', [{'ik': None}], indirect=True)
def test_solve_ik_without_a_solution_fails(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file, '--solve-ik']) == 1
    assert 'no IK solution' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'ik': [3.0, 0.0, 0.0, 0.0, 0.5, 0.0]}], indirect=True)
def test_solve_ik_too_close_to_a_limit_fails(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file, '--solve-ik']) == 1
    assert 'too close to a limit' in capsys.readouterr().out


def test_no_move_group_has_its_own_message(script, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    assert 'is move_group running?' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'execute': ['ok', 'until_cancel']}], indirect=True)
def test_ctrl_c_during_a_move_sends_the_cancel(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    assert move_group.cancels == 1
    assert len(move_group.executions) == 2
    assert 'the move was canceled' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'execute': ['ok', 'until_cancel'], 'cancel': 'reject'}],
                         indirect=True)
def test_a_refused_cancel_points_to_the_e_stop(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    assert move_group.cancels == 1
    out = capsys.readouterr().out
    assert 'refused the cancel' in out and 'e-stop' in out
    assert 'the move was canceled' not in out


@pytest.mark.parametrize('move_group', [{'execute': ['ok', 'until_cancel'], 'cancel': 'finish'}],
                         indirect=True)
def test_a_move_that_ends_another_way_is_not_called_canceled(
        script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    out = capsys.readouterr().out
    assert 'not canceled: check the arm is still' in out
    assert 'the move was canceled' not in out


@pytest.mark.parametrize('move_group', [{'execute': ['ok', 'until_cancel'], 'cancel': 'slow'}],
                         indirect=True)
def test_a_cancel_without_a_result_points_to_the_e_stop(script, move_group, goals_file, capsys):
    script.CANCEL_TIMEOUT_S = SHORT_CANCEL_S
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    out = capsys.readouterr().out
    assert 'cancel accepted, but no result' in out and 'e-stop' in out
    assert 'the move was canceled' not in out


def test_a_goal_with_a_start_runs_from_where_the_arm_is(
        script, move_group, start_goals_file, capsys):
    argv = ['send_goals.py', '--goals', start_goals_file, '--goal', 'T45', '--platform', 'gazebo']
    assert script.main(argv) == 0
    assert starts(move_group) == ['current'] * 3
    ends = [[c.position for c in p.goal_constraints[0].joint_constraints]
            for p in move_group.plans]
    goal = script.load_goals(START_GOALS_TEXT)['T45']['ik_joints']
    assert ends == [pytest.approx(START), pytest.approx(goal), pytest.approx(START)]
    assert len(move_group.executions) == 3
    out = capsys.readouterr().out
    assert 'start -> T45: done' in out and 'T45 -> start: done' in out
    assert 'The arm may be in a loaded pose of T45' in out


@pytest.mark.parametrize('move_group', [{'execute': ['ok', 'abort']}], indirect=True)
def test_a_failed_run_from_a_start_still_warns(script, move_group, start_goals_file, capsys):
    argv = ['send_goals.py', '--goals', start_goals_file, '--goal', 'T45', '--platform', 'gazebo']
    assert script.main(argv) == 1
    assert len(move_group.executions) == 2
    out = capsys.readouterr().out
    assert 'Stopped:' in out and 'The arm may be in a loaded pose of T45' in out


def test_plan_only_plans_from_exactly_the_start(script, move_group, start_goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', start_goals_file, '--plan-only']) == 0
    goal = script.load_goals(START_GOALS_TEXT)['T45']['ik_joints']
    assert starts(move_group) == [pytest.approx(START), pytest.approx(goal)]
    assert move_group.executions == []
    assert 'T45 start -> goal' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'temperatures': {**COOL, ARM[4]: 54}}], indirect=True)
def test_on_the_arm_a_run_starts_under_the_limit(script, move_group, goals_file, capsys):
    script.READ_TEMPS_S = READ_TEMPS_S
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1_ARM) == 0
    assert len(move_group.executions) == 3
    assert f'{ARM[4]} 54' in capsys.readouterr().out


@pytest.mark.parametrize('move_group', [{'temperatures': {**COOL, ARM[4]: 55}}], indirect=True)
@pytest.mark.parametrize('run', [RUN_G1_ARM, RUN_G1])  # on the arm, and in Gazebo
def test_a_servo_at_the_limit_sends_nothing(script, move_group, goals_file, run, capsys):
    script.READ_TEMPS_S = READ_TEMPS_S
    assert script.main(['send_goals.py', '--goals', goals_file] + run) == 1
    assert move_group.plans == [] and move_group.executions == []
    assert f'Refused, nothing sent: {ARM[4]} at 55 degC' in capsys.readouterr().out


def test_on_the_arm_no_temperatures_send_nothing(script, move_group, goals_file, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1_ARM) == 1
    assert move_group.plans == [] and move_group.executions == []
    assert 'no servo temperatures' in capsys.readouterr().out


def test_ctrl_c_outside_a_move_does_not_claim_nothing_runs(
        script, move_group, goals_file, monkeypatch, capsys):
    def interrupted(*_):
        raise KeyboardInterrupt
    monkeypatch.setattr(script, 'run_goal', interrupted)
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 1
    out = capsys.readouterr().out
    assert 'a move may still be running' in out and 'e-stop' in out
    assert 'nothing is running' not in out


@pytest.mark.parametrize('args', [
    [],  # moving needs one --goal
    ['--goal', 'G9'],  # no such goal
    ['--goal', 'G2'],  # no ik_joints yet
    ['--goal', 'G1'],  # moving needs --platform
])
def test_bad_arguments_send_nothing(script, goals_file, args, capsys):
    assert script.main(['send_goals.py', '--goals', goals_file] + args) == 2
    assert 'Refused' in capsys.readouterr().out


def test_gazebo_on_the_arm_domain_sends_nothing(script, goals_file, monkeypatch, capsys):
    monkeypatch.setenv('ROS_DOMAIN_ID', '17')
    assert script.main(['send_goals.py', '--goals', goals_file] + RUN_G1) == 2
    assert 'domain 17' in capsys.readouterr().out


def test_a_missing_goals_file_is_refused(script, tmp_path):
    missing = str(tmp_path / 'none.yaml')
    assert script.main(['send_goals.py', '--goals', missing, '--plan-only']) == 2
