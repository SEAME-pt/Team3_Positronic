# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #207: test scripts/go_to_point.py without MoveIt, against a fake /mission/go_to_pose and a
#   fake /compute_fk in their own rclpy context, as test_planning_scene_node.py does. The jog
#   tool goes to its zero, sends one goal per line typed (centimetres from the zero), sends none
#   for a point outside the box, on a face, NaN, +inf, -inf or text, and goes to the joint-zero
#   pose on quit. No server and a goal not accepted each have their own message; Ctrl-C during
#   a goal sends the cancel and the prompt comes back.
"""
Check the go_to_point jog tool: the work box, the input, and the goals it sends.

The fakes live in their own rclpy context, spun in a thread; the script runs main() in the
default context. The action and service names are unique to this process, so a fake or a
mission node from another run on the same machine is never found. What is typed at the prompt
comes from a list, through a patched input().
"""

import copy
import importlib.util
import math
import os
import signal
import threading
import time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK
from positronic_interfaces.action import GoToPose
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(PKG, 'scripts', 'go_to_point.py')
YAML = os.path.join(PKG, 'config', 'planning_scene.yaml')

ACTION = f'/test_{os.getpid()}/mission/go_to_pose'
FK_SERVICE = f'/test_{os.getpid()}/compute_fk'
# What the fake /compute_fk answers for joints at 0: position, orientation (x, y, z, w).
JOINT_ZERO = ((0.0456, -0.0646, 0.4681), (0.0, 0.0, 0.0, 1.0))
# The fake waits this long for a cancel before it gives up: only a broken cancel reaches it.
CANCEL_WAIT_S = 10.0
# Ctrl-C comes this long after a goal starts. The client handles the accept answer in a few ms;
# the margin makes SIGINT land while it waits idle for the result, as a person's Ctrl-C does,
# and not in the middle of that answer (which would lose it). Too short a margin shows as
# 'did not answer the goal', never as a hang.
SIGINT_DELAY_S = 0.5


def load_script():
    """Import the script as a module, without running its main()."""
    spec = importlib.util.spec_from_file_location('go_to_point', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def script():
    """Load the script, reading the source yaml and talking to this process's names."""
    module = load_script()
    module.ACTION = ACTION
    module.FK_SERVICE = FK_SERVICE
    module.scene_file = lambda: YAML
    yield module
    rclpy.try_shutdown()


def typed(monkeypatch, *lines):
    """Make input() return `lines` one by one, then raise EOFError (as Ctrl-D does)."""
    queue = list(lines)

    def fake_input(_):
        if not queue:
            raise EOFError
        line = queue.pop(0)
        if line is KeyboardInterrupt:
            raise KeyboardInterrupt
        return line

    monkeypatch.setattr('builtins.input', fake_input)


class FakeMission:
    """
    A /mission/go_to_pose server and a /compute_fk service that keep what they receive.

    plan[i] says what happens to goal i (goals past the plan end 'ok'): 'ok', 'refuse' (not
    accepted), 'stopped' (ends STOPPED), or 'until_cancel' (runs until a cancel comes, sending
    SIGINT to this process once it runs, as Ctrl-C would). fk=False leaves /compute_fk out.
    """

    def __init__(self, plan=(), fk=True):
        self.plan = list(plan)
        self.goals = []
        self.cancels = 0
        self.fk_requests = []
        self.context = rclpy.Context()
        # No rclpy signal handler, as in the script: SIGINT must reach the script as Ctrl-C.
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('fake_mission', context=self.context)
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            self.node, GoToPose, ACTION,
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=group)
        if fk:
            self.node.create_service(GetPositionFK, FK_SERVICE, self.on_fk, callback_group=group)
        self.executor = MultiThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def step(self, index):
        return self.plan[index] if index < len(self.plan) else 'ok'

    def on_goal(self, goal):
        self.goals.append(goal)
        refuse = self.step(len(self.goals) - 1) == 'refuse'
        return GoalResponse.REJECT if refuse else GoalResponse.ACCEPT

    def on_cancel(self, _):
        self.cancels += 1
        return CancelResponse.ACCEPT

    def on_fk(self, request, response):
        self.fk_requests.append(request)
        stamped = PoseStamped()
        stamped.header.frame_id = request.header.frame_id
        p, o = stamped.pose.position, stamped.pose.orientation
        p.x, p.y, p.z = JOINT_ZERO[0]
        o.x, o.y, o.z, o.w = JOINT_ZERO[1]
        response.pose_stamped = [stamped]
        response.fk_link_names = list(request.fk_link_names)
        response.error_code.val = MoveItErrorCodes.SUCCESS
        return response

    def execute(self, goal_handle):
        result = GoToPose.Result()
        step = self.step(len(self.goals) - 1)
        if step == 'until_cancel':
            time.sleep(SIGINT_DELAY_S)
            os.kill(os.getpid(), signal.SIGINT)
            deadline = time.monotonic() + CANCEL_WAIT_S
            while not goal_handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.code = GoToPose.Result.CANCELED
                return result
            goal_handle.abort()
            result.code = GoToPose.Result.ERROR
            return result
        if step == 'stopped':
            goal_handle.abort()
            result.code = GoToPose.Result.STOPPED
            return result
        goal_handle.succeed()
        result.success = True
        result.code = GoToPose.Result.OK
        return result

    def close(self):
        self.executor.shutdown()
        self.server.destroy()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        self.thread.join(timeout=2.0)


@pytest.fixture
def mission(request):
    plan, fk = getattr(request, 'param', ((), True))
    fake = FakeMission(plan, fk)
    yield fake
    fake.close()


def target(goal):
    """Return the pose a goal aims at: target_pose (mode 0), else the last cartesian_path point."""
    if goal.mode == GoToPose.Goal.MODE_CARTESIAN:
        return goal.cartesian_path[-1]
    return goal.target_pose.pose


def position(goal):
    p = target(goal).position
    return (p.x, p.y, p.z)


def orientation(goal):
    o = target(goal).orientation
    return (o.x, o.y, o.z, o.w)


# --- the work box -------------------------------------------------------------------------------

def test_bounds_come_from_the_planning_scene(script):
    """The faces of today's yaml: x and y within 0.32 m of the centre, z from -0.005 to 0.60."""
    bounds = script.workspace_bounds(script.load_scene(YAML))
    assert bounds['x'] == pytest.approx((-0.32, 0.32))
    assert bounds['y'] == pytest.approx((-0.32, 0.32))
    assert bounds['z'] == pytest.approx((-0.005, 0.60))


def test_bounds_follow_the_yaml(script):
    """Move a wall and raise the roof in the config: the bounds move with them (not copied)."""
    cfg = copy.deepcopy(script.load_scene(YAML))
    for obj in cfg['objects']:
        if obj['id'] == 'wall_front':
            obj['pose']['x'] = 0.25
        if obj['id'] == 'roof':
            obj['pose']['z'] = 0.51
    bounds = script.workspace_bounds(cfg)
    assert bounds['x'][1] == pytest.approx(0.24)
    assert bounds['z'][1] == pytest.approx(0.50)


@pytest.mark.parametrize('change', ['remove_roof', 'rotate_wall', 'other_frame'])
def test_bounds_refuse_a_scene_they_cannot_read(script, change):
    """A missing box, a rotated box or another frame: no bounds rather than wrong ones."""
    cfg = copy.deepcopy(script.load_scene(YAML))
    if change == 'remove_roof':
        cfg['objects'] = [o for o in cfg['objects'] if o['id'] != 'roof']
    elif change == 'rotate_wall':
        cfg['objects'][1]['pose']['qz'] = 0.1
    else:
        cfg['frame_id'] = 'world'
    with pytest.raises(ValueError):
        script.workspace_bounds(cfg)


def test_jog_zero_is_inside_the_box(script):
    bounds = script.workspace_bounds(script.load_scene(YAML))
    assert script.check_point(script.ZERO, bounds) == ''


# --- the input ----------------------------------------------------------------------------------

@pytest.mark.parametrize('text, offset', [
    ('2 4 5', (2.0, 4.0, 5.0)),
    ('2, -4, 5', (2.0, -4.0, 5.0)),
    ('  0.5,-1.25 ,3 ', (0.5, -1.25, 3.0)),
    ('0 0 0', (0.0, 0.0, 0.0)),
])
def test_parse_offset_reads_whole_and_decimal_numbers(script, text, offset):
    assert script.parse_offset(text) == pytest.approx(offset)


@pytest.mark.parametrize('text', ['', '1 2', '1 2 3 4', 'a b c', '1 2 z'])
def test_parse_offset_refuses_what_is_not_three_numbers(script, text):
    with pytest.raises(ValueError):
        script.parse_offset(text)


def test_offset_is_centimetres_from_the_jog_zero(script):
    assert script.point_from_offset((0, 0, 0)) == pytest.approx(script.ZERO)
    x, y, z = script.ZERO
    assert script.point_from_offset((2, 4, 5)) == pytest.approx((x + 0.02, y + 0.04, z + 0.05))


def test_check_point_on_and_next_to_every_face(script):
    """Every face is refused; the nearest double inside it is accepted."""
    bounds = script.workspace_bounds(script.load_scene(YAML))
    centre = [0.0, 0.0, 0.3]
    for i, axis in enumerate('xyz'):
        for face, inward in zip(bounds[axis], (math.inf, -math.inf)):
            on = list(centre)
            on[i] = face
            assert script.check_point(on, bounds), f'{axis} = {face} is on a face'
            inside = list(centre)
            inside[i] = math.nextafter(face, inward)
            assert script.check_point(inside, bounds) == '', f'{axis} = {inside[i]}'


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_check_point_refuses_non_finite_values(script, value):
    bounds = script.workspace_bounds(script.load_scene(YAML))
    for i in range(3):
        point = [0.0, 0.0, 0.3]
        point[i] = value
        assert script.check_point(point, bounds)


def test_make_goal_is_mode_0_in_g_base_with_the_fixed_orientation(script):
    goal = script.make_goal((0.16, -0.03, 0.22))
    assert goal.mode == GoToPose.Goal.MODE_POSE
    assert goal.target_pose.header.frame_id == 'g_base'
    assert position(goal) == pytest.approx((0.16, -0.03, 0.22))
    assert orientation(goal) == pytest.approx(script.ORIENTATION)
    assert math.isclose(math.hypot(*orientation(goal)), 1.0, abs_tol=1e-9)


def test_make_line_goal_is_mode_1_with_one_waypoint(script):
    goal = script.make_line_goal((0.16, -0.03, 0.22))
    assert goal.mode == GoToPose.Goal.MODE_CARTESIAN
    assert len(goal.cartesian_path) == 1
    assert position(goal) == pytest.approx((0.16, -0.03, 0.22))
    assert orientation(goal) == pytest.approx(script.ORIENTATION)


def test_result_names_every_code(script):
    result = GoToPose.Result()
    for code, name in script.CODE_NAMES.items():
        result.code = code
        assert script.describe_result(result) == f'{name} ({code})'


# --- what is sent -------------------------------------------------------------------------------

def test_session_goes_to_zero_jogs_and_ends_at_joint_zero(script, mission, monkeypatch, capsys):
    """Zero first, one goal per line in cm from it, then the /compute_fk pose on quit."""
    typed(monkeypatch, '2 4 5', '', '0 0 0', '-1.5, 0, 2.25', 'q')
    assert script.main(['go_to_point.py']) == 0

    x, y, z = script.ZERO
    # (point, mode): the jog zero and the joint-zero pose are free-planned (mode 0); the three
    # jog points default to a straight line (mode 1).
    pose, line = GoToPose.Goal.MODE_POSE, GoToPose.Goal.MODE_CARTESIAN
    expected = [
        (script.ZERO, pose),
        ((x + 0.02, y + 0.04, z + 0.05), line),
        (script.ZERO, line),
        ((x - 0.015, y, z + 0.0225), line),
        (JOINT_ZERO[0], pose),
    ]
    assert len(mission.goals) == len(expected)
    for goal, (point, mode) in zip(mission.goals, expected):
        assert goal.mode == mode
        assert position(goal) == pytest.approx(point)
    for goal in mission.goals[:-1]:
        assert orientation(goal) == pytest.approx(script.ORIENTATION)
    assert orientation(mission.goals[-1]) == pytest.approx(JOINT_ZERO[1])

    fk = mission.fk_requests[0]
    assert fk.header.frame_id == 'g_base'
    assert list(fk.fk_link_names) == [script.TIP_LINK]
    assert list(fk.robot_state.joint_state.name) == list(script.ARM_JOINTS)
    assert list(fk.robot_state.joint_state.position) == [0.0] * 6
    assert capsys.readouterr().out.count('Result: OK (0)') == len(expected)


def jog_goal_modes(mission):
    """Return the modes of the goals between the two bookends (the jog points)."""
    return [g.mode for g in mission.goals[1:-1]]


def test_jog_defaults_to_straight_line(script, mission, monkeypatch):
    """With no toggle, a jog point is a mode 1 goal; the bookends stay mode 0."""
    typed(monkeypatch, '2 4 5', 'q')
    assert script.main(['go_to_point.py']) == 0
    assert mission.goals[0].mode == GoToPose.Goal.MODE_POSE       # jog zero
    assert mission.goals[-1].mode == GoToPose.Goal.MODE_POSE      # joint zero
    assert jog_goal_modes(mission) == [GoToPose.Goal.MODE_CARTESIAN]


def test_line_off_then_on_switches_the_jog_mode(script, mission, monkeypatch):
    """'line off' makes the next points free-planning (mode 0); 'line on' switches back."""
    typed(monkeypatch, 'line off', '2 4 5', 'line on', '0 0 5', 'q')
    assert script.main(['go_to_point.py']) == 0
    assert jog_goal_modes(mission) == [
        GoToPose.Goal.MODE_POSE, GoToPose.Goal.MODE_CARTESIAN]


def test_line_word_alone_reports_and_sends_nothing(script, mission, monkeypatch, capsys):
    """A bare 'line' prints the mode without sending a jog goal."""
    typed(monkeypatch, 'line', 'q')
    assert script.main(['go_to_point.py']) == 0
    assert jog_goal_modes(mission) == []
    assert 'Path mode' in capsys.readouterr().out


def test_ctrl_d_at_the_prompt_parks_at_joint_zero(script, mission, monkeypatch):
    """Ctrl-D (EOF) is a deliberate quit: the arm parks at the joint-zero pose."""
    typed(monkeypatch)  # no lines: input() raises EOFError at the first prompt
    assert script.main(['go_to_point.py']) == 0
    assert [position(g) for g in mission.goals] == pytest.approx([script.ZERO, JOINT_ZERO[0]])


def test_ctrl_c_at_the_prompt_exits_without_moving(script, mission, monkeypatch, capsys):
    """Ctrl-C at the prompt is an abort: only the jog-zero bookend ran, no joint-zero move."""
    typed(monkeypatch, KeyboardInterrupt)
    assert script.main(['go_to_point.py']) == 0
    assert [position(g) for g in mission.goals] == pytest.approx([script.ZERO])
    assert 'without moving' in capsys.readouterr().out


def test_refused_input_sends_no_goal(script, mission, monkeypatch, capsys):
    """Outside, on each face, NaN, +inf, -inf, text: only the zero and the joint-zero goals."""
    lines = [
        '40 0 0',       # outside, past the front wall
        '5.6 0 0',      # on the front wall: 0.264 + 0.056 = 0.32
        '-58.4 0 0',    # on the back wall
        '0 34.2 0',     # on the left wall
        '0 -29.8 0',    # on the right wall
        '0 0 -22.5',    # on the bench
        '0 0 38',       # on the roof
        'nan 0 0',
        '0 inf 0',
        '0 0 -inf',
        '0 zero 0',
        '1 2',
    ]
    typed(monkeypatch, *lines, 'q')
    assert script.main(['go_to_point.py']) == 0
    assert [position(g) for g in mission.goals] == pytest.approx([script.ZERO, JOINT_ZERO[0]])
    assert capsys.readouterr().out.count('Refused, no goal sent') == len(lines)


def test_no_server_has_its_own_message(script, monkeypatch, capsys):
    script.SERVER_TIMEOUT_S = 0.5
    typed(monkeypatch, 'q')
    assert script.main(['go_to_point.py']) == 1
    out = capsys.readouterr().out
    assert 'No action server' in out
    assert 'Result:' not in out


@pytest.mark.parametrize('mission', [(('refuse',), True)], indirect=True)
def test_goal_not_accepted_has_its_own_message(script, mission, monkeypatch, capsys):
    """The zero refused at acceptance: said as such, not as REJECTED, and nothing more is sent."""
    typed(monkeypatch, '1 1 1', 'q')
    assert script.main(['go_to_point.py']) == 1
    assert len(mission.goals) == 1
    out = capsys.readouterr().out
    assert 'not accepted' in out
    assert 'Result:' not in out
    assert 'REJECTED' not in out


@pytest.mark.parametrize('mission', [(('ok', 'until_cancel'), True)], indirect=True)
def test_ctrl_c_during_a_goal_sends_the_cancel(script, mission, monkeypatch, capsys):
    """SIGINT during a jog goal: it is canceled, the prompt comes back, quit ends at joint zero."""
    typed(monkeypatch, '2 4 5', 'q')
    assert script.main(['go_to_point.py']) == 0
    assert mission.cancels == 1
    assert len(mission.goals) == 3
    out = capsys.readouterr().out
    assert 'Result: CANCELED (3)' in out
    assert '/mission/reset' in out
    assert position(mission.goals[2]) == pytest.approx(JOINT_ZERO[0])


@pytest.mark.parametrize('mission', [(('ok', 'stopped'), True)], indirect=True)
def test_stopped_says_to_reset(script, mission, monkeypatch, capsys):
    typed(monkeypatch, '2 4 5', 'q')
    script.main(['go_to_point.py'])
    out = capsys.readouterr().out
    assert 'Result: STOPPED (4)' in out
    assert '/mission/reset' in out


@pytest.mark.parametrize('mission', [((), False)], indirect=True)
def test_no_fk_service_leaves_the_arm_where_it_is(script, mission, monkeypatch, capsys):
    script.SERVER_TIMEOUT_S = 0.5
    typed(monkeypatch, 'q')
    assert script.main(['go_to_point.py']) == 1
    assert len(mission.goals) == 1
    assert 'Not going to joint zero' in capsys.readouterr().out


def test_scene_file_param_overrides_the_default_box(script, mission, monkeypatch, tmp_path):
    """-p scene_file:=<path> makes the pre-check use that yaml, not the installed one."""
    cfg = yaml.safe_load(open(YAML, encoding='utf-8'))
    for obj in cfg['objects']:  # push the front and back walls out to x = +-0.5
        if obj['id'] == 'wall_front':
            obj['pose']['x'] = 0.5
        if obj['id'] == 'wall_back':
            obj['pose']['x'] = -0.5
    wide = tmp_path / 'wide.yaml'
    wide.write_text(yaml.safe_dump(cfg), encoding='utf-8')

    # x = 0.264 + 0.15 = 0.414 m: past the default front wall (0.32), inside the wide one (0.49).
    typed(monkeypatch, '15 0 0', 'q')
    assert script.main(['go_to_point.py', '--ros-args', '-p', f'scene_file:={wide}']) == 0
    sent = [position(g)[0] for g in mission.goals]
    assert any(abs(x - 0.414) < 1e-6 for x in sent), 'the wide-box point should have been sent'
