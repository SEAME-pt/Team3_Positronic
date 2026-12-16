# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Unit tests for pose_error.py and the pure helpers of run_goals.py (#44): the goal file,
#   the two errors (q and -q, 180 deg, NaN), the typed external measurement, the CSV round
#   trip, and the table (a REJECTED goal shows its code and is left out of the mean and max,
#   a goal not run shows a dash). No ROS.
# Follow-up prompt (part 2): the arm helpers of run_goals.py: the heartbeat state, the servo
#   temperatures from /diagnostics, the closed gripper, and the --max-temp bounds.
# Follow-up prompt (#261): the thermal park moved to 65 degC, so --max-temp goes up to 64, one
#   degree under it: 64 is taken (run() replaced, nothing starts), 65 and 70 are refused.
"""Tests of pose_error.py and of the pure helpers of run_goals.py (no ROS)."""

import math
import os
from types import SimpleNamespace

from pose_error import (error_table, Goal, goal_errors, load_goals, make_row,
                        orientation_error_deg, parse_external_mm, position_error_mm, read_run)
import pytest
from run_goals import (append_row, gripper_problem, heartbeat_problem, heat_problem, hottest,
                       joint_label,
                       main, mean_joints, RESET_COMMAND, select, temperatures_from,
                       temperatures_line)

HERE = os.path.dirname(os.path.abspath(__file__))
GOALS = os.path.join(HERE, '..', 'goals.yaml')
H = math.sqrt(0.5)
DOWN = (1.0, 0.0, 0.0, 0.0)


def write(tmp_path, text, name='goals.yaml'):
    path = tmp_path / name
    path.write_text(text, encoding='utf-8')
    return str(path)


GOOD = """
frame_id: g_base
link: tcp
orientations: {down: [2, 0, 0, 0]}
start: {id: S, position: [0.2, 0.0, 0.2], orientation: down}
goals:
  - {id: A, position: [0.1, 0.0, 0.1], orientation: down}
"""


# --- the goal file --------------------------------------------------------------------------

def test_the_committed_goals_are_20_with_a_start():
    start, goals = load_goals(GOALS)
    assert start.id == 'S'
    assert len(goals) == 20
    assert len({g.id for g in goals}) == 20
    assert {g.orientation_name for g in goals} == {'forward', 'down', 'down_60'}


def test_the_three_goals_of_53_are_in_the_list():
    _, goals = load_goals(GOALS)
    shared = {g.shared: (g.position, g.orientation) for g in goals if g.shared}
    assert shared == {
        '#53 G1 front_mid': ((0.2, 0.0, 0.1), (1.0, 0.0, 0.0, 0.0)),
        '#53 G2 left_low': ((0.085, 0.147, 0.07), pytest.approx((0.8660254, 0.5, 0.0, 0.0))),
        '#53 G3 right_reach': ((0.19, -0.13, 0.07), (1.0, 0.0, 0.0, 0.0)),
    }


def test_a_shared_goal_shows_the_other_issue_in_the_table():
    goal = Goal('G20', (0.2, 0.0, 0.1), DOWN, 'down', '#53 G1 front_mid')
    line = error_table([goal], gazebo_rows={}).splitlines()[2]
    assert line.startswith('| G20 (#53 G1 front_mid) | 0.200, 0.000, 0.100 | down |')


def test_the_start_is_the_jog_zero_of_go_to_point():
    start, _ = load_goals(GOALS)
    assert start.position == (0.264, -0.022, 0.22)
    assert start.orientation == pytest.approx((0.0, H, 0.0, H))


def test_orientations_are_normalised(tmp_path):
    _, goals = load_goals(write(tmp_path, GOOD))
    assert goals[0].orientation == (1.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize('old, new, message', [
    ('frame_id: g_base', 'frame_id: world', 'not in'),
    ('link: tcp', 'link: joint6_flange', 'not'),
    ('orientation: down}\ngoals', 'orientation: up}\ngoals', 'unknown orientation'),
    ('[0.1, 0.0, 0.1]', '[0.1, .nan, 0.1]', 'not finite'),
    ('[0.1, 0.0, 0.1]', '[0.1, 0.0]', 'expected 3'),
    ('{id: A,', '{id: S,', 'repeated ids'),
    ('[2, 0, 0, 0]', '[0, 0, 0, 0]', 'no length'),
    ('orientation: down}\n', 'orientation: down, shared: 53}\n', 'shared must be text'),
])
def test_a_bad_goal_file_is_refused(tmp_path, old, new, message):
    with pytest.raises(ValueError, match=message):
        load_goals(write(tmp_path, GOOD.replace(old, new)))


def test_a_file_without_goals_is_refused(tmp_path):
    text = GOOD.split('goals:')[0] + 'goals: []\n'
    with pytest.raises(ValueError, match='no goals'):
        load_goals(write(tmp_path, text))


# --- the errors -------------------------------------------------------------------------------

def test_position_error_is_in_mm():
    assert position_error_mm((0.1, 0.2, 0.3), (0.1, 0.2, 0.3)) == 0.0
    assert position_error_mm((0.0, 0.0, 0.0), (0.003, 0.004, 0.0)) == pytest.approx(5.0)


def test_orientation_error_of_the_same_rotation_is_zero_even_with_the_sign_flipped():
    assert orientation_error_deg(DOWN, DOWN) == pytest.approx(0.0, abs=1e-6)
    assert orientation_error_deg(DOWN, (-1.0, 0.0, 0.0, 0.0)) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('angle_deg', [0.5, 2.0, 90.0, 179.0, 180.0])
def test_orientation_error_is_the_rotation_angle(angle_deg):
    half = math.radians(angle_deg) / 2
    about_z = (0.0, 0.0, math.sin(half), math.cos(half))
    assert orientation_error_deg((0.0, 0.0, 0.0, 1.0), about_z) == pytest.approx(angle_deg)


def test_orientation_error_does_not_need_unit_quaternions():
    assert orientation_error_deg((0, 0, 0, 2), (0, 0, 0, 1)) == pytest.approx(0.0, abs=1e-6)


# --- the external measurement -----------------------------------------------------------------

@pytest.mark.parametrize('text, expected', [
    ('', None), ('   ', None),
    ('260 -100 120', (260.0, -100.0, 120.0)),
    ('260.5, -99.5, 121', (260.5, -99.5, 121.0)),
])
def test_external_measurement_is_read(text, expected):
    assert parse_external_mm(text) == expected


@pytest.mark.parametrize('text', ['260 -100', '1 2 3 4', 'a b c', 'nan 1 2', 'inf 1 2'])
def test_bad_external_measurement_is_refused(text):
    with pytest.raises(ValueError):
        parse_external_mm(text)


# --- the CSV ----------------------------------------------------------------------------------

def test_rows_round_trip_through_the_csv(tmp_path):
    path = str(tmp_path / 'run.csv')
    pose = ((0.26, -0.1, 0.12), (0.0, H, 0.0, H))
    append_row(path, make_row('G01', 'arm', 'OK', [0.1] * 6, pose, (261.0, -99.0, 118.0), 't'))
    append_row(path, make_row('G02', 'arm', 'REJECTED', stamp='t'))
    rows = read_run(path)
    assert list(rows) == ['G01', 'G02']
    assert rows['G01']['fk_qy'] == f'{H:.6f}'
    assert rows['G01']['ext_z_mm'] == '118.0'
    assert rows['G02']['fk_x'] == ''
    assert open(path, encoding='utf-8').read().count('id,platform') == 1


def test_a_goal_run_twice_keeps_its_last_row(tmp_path):
    path = str(tmp_path / 'run.csv')
    append_row(path, make_row('G01', 'arm', 'REJECTED'))
    append_row(path, make_row('G01', 'arm', 'OK', [0.0] * 6, ((0, 0, 0), (0, 0, 0, 1))))
    assert read_run(path)['G01']['result'] == 'OK'


def test_a_csv_without_the_columns_is_refused(tmp_path):
    with pytest.raises(ValueError, match='missing columns'):
        read_run(write(tmp_path, 'id,result\nG01,OK\n', 'run.csv'))


def test_a_row_needs_six_joints():
    with pytest.raises(ValueError):
        make_row('G01', 'arm', 'OK', [0.0] * 5)


# --- errors of one goal and the table ---------------------------------------------------------

GOAL = Goal('G01', (0.26, -0.10, 0.12), (0.0, 0.0, 0.0, 1.0), 'test')


def row(result='OK', fk=((0.26, -0.10, 0.123), (0.0, 0.0, 0.0, 1.0)), ext=None):
    return make_row('G01', 'arm', result, [0.0] * 6 if fk else None, fk if fk else None, ext)


def test_goal_errors_from_fk_and_external():
    errors = goal_errors(GOAL, row(ext=(260.0, -96.0, 123.0)))
    assert errors.fk_pos_mm == pytest.approx(3.0)
    assert errors.ext_pos_mm == pytest.approx(5.0)
    assert errors.ori_deg == pytest.approx(0.0, abs=1e-6)


def test_goal_errors_of_a_goal_not_run_or_rejected():
    assert goal_errors(GOAL, None).result == ''
    rejected = goal_errors(GOAL, row(result='REJECTED', fk=None))
    assert not rejected.ok and rejected.fk_pos_mm is None


def test_table_has_a_row_per_goal_then_mean_and_max():
    g2 = Goal('G02', (0.26, 0.0, 0.12), (0.0, 0.0, 0.0, 1.0), 'test')
    gazebo = {'G01': row(), 'G02': dict(row(fk=((0.26, 0.0, 0.121), (0, 0, 0, 1))), id='G02')}
    arm = {'G01': row(ext=(260.0, -96.0, 123.0)),
           'G02': dict(row(result='REJECTED', fk=None), id='G02')}
    lines = error_table([GOAL, g2], gazebo, arm).splitlines()
    assert len(lines) == 2 + 2 + 2
    assert lines[2].startswith('| G01 | 0.260, -0.100, 0.120 | test | 3.0 | 0.00 | 5.0 | 3.0 |')
    assert 'REJECTED' in lines[3]
    # Gazebo mean of 3 and 1 mm; the arm's REJECTED goal is left out of its mean and max.
    assert lines[4].startswith('| **Mean** |  |  | 2.0 | 0.00 | 5.0 | 3.0 |')
    assert lines[5].startswith('| **Max** |  |  | 3.0 | 0.00 | 5.0 | 3.0 |')


def test_table_shows_a_dash_where_nothing_was_measured():
    lines = error_table([GOAL], {}, {'G01': row()}).splitlines()
    assert lines[2] == '| G01 | 0.260, -0.100, 0.120 | test | — | — | — | 3.0 | 0.00 |'
    assert lines[3] == '| **Mean** |  |  | — | — | — | 3.0 | 0.00 |'


def test_table_leaves_out_a_platform_not_given():
    lines = error_table([GOAL], gazebo_rows={'G01': row()}).splitlines()
    assert lines[0] == '| Goal | Position (m) | Orientation | Gazebo pos (mm) | Gazebo ori (deg) |'
    assert lines[2] == '| G01 | 0.260, -0.100, 0.120 | test | 3.0 | 0.00 |'


def test_table_needs_a_platform():
    with pytest.raises(ValueError, match='no run'):
        error_table([GOAL])


# --- run_goals helpers ------------------------------------------------------------------------

def test_select_keeps_the_file_order_and_refuses_unknown_ids():
    _, goals = load_goals(GOALS)
    assert [g.id for g in select(goals, 'G11, G05')] == ['G05', 'G11']
    assert len(select(goals, '')) == 20
    with pytest.raises(ValueError, match='G99'):
        select(goals, 'G01,G99')


def test_mean_joints_averages_each_joint_and_needs_all_six():
    names = ('joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
             'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6')
    samples = [dict(zip(names, [0.0] * 6), gripper_controller=0.1),
               dict(zip(names, [0.2] * 6))]
    assert mean_joints(samples) == pytest.approx([0.1] * 6)
    assert mean_joints([]) is None
    assert mean_joints([dict(zip(names[:5], [0.0] * 5))]) is None


# --- run_goals, the arm helpers (part 2) ------------------------------------------------------

def test_only_an_idle_mission_takes_goals():
    assert heartbeat_problem(0) is None
    for state in (3, 4):
        problem = heartbeat_problem(state)
        assert RESET_COMMAND in problem
        assert ('STOPPED' if state == 3 else 'ERROR') in problem
    assert 'configure' in heartbeat_problem(1)
    assert 'MOVING' in heartbeat_problem(2)
    assert 'unknown (9)' in heartbeat_problem(9)


def test_the_reset_command_uses_the_mission_service_type():
    assert RESET_COMMAND.endswith('positronic_interfaces/srv/StateTrigger "{}"')


def diagnostics(hardware_id, pairs):
    values = [SimpleNamespace(key=k, value=v) for k, v in pairs]
    return SimpleNamespace(status=[SimpleNamespace(hardware_id='other', values=[]),
                                   SimpleNamespace(hardware_id=hardware_id, values=values)])


def test_temperatures_are_read_from_the_driver_status_only():
    msg = diagnostics('positronic_arm', [('temperature_c/joint5_to_joint4', '48'),
                                         ('temperature_c/joint3_to_joint2', '41'),
                                         ('temperature_c/joint2_to_joint1', 'n/a'),
                                         ('temperature_reading', '12')])
    assert temperatures_from(msg) == {'joint5_to_joint4': 48, 'joint3_to_joint2': 41}
    assert temperatures_from(diagnostics('someone_else', [])) is None


def test_the_hottest_servo_and_the_line_in_joint_order():
    temps = {'joint5_to_joint4': 48, 'joint3_to_joint2': 41, 'joint2_to_joint1': 36}
    assert hottest(temps) == ('joint5_to_joint4', 48)
    assert hottest({}) is None and hottest(None) is None
    assert temperatures_line(temps) == 'J1 36, J2 41, J4 48 degC'
    assert temperatures_line(None) == 'no temperatures yet'
    assert joint_label('joint6output_to_joint6') == 'J6'
    assert joint_label('gripper_controller') == 'gripper_controller'


@pytest.mark.parametrize('position, closed', [
    (-0.74, True), (-0.7311, True), (-0.725, True), (-0.70, False), (0.15, False),
    (None, False), (float('nan'), False),
])
def test_the_gripper_counts_as_closed_within_two_firmware_steps(position, closed):
    assert (gripper_problem(position) is None) == closed


@pytest.mark.parametrize('limit', ['29', '65', '70'])
def test_max_temp_stays_under_the_thermal_park(limit):
    with pytest.raises(SystemExit):
        main(['--platform', 'arm', '--out', 'x.csv', '--max-temp', limit])


@pytest.mark.parametrize('limit', ['30', '64'])
def test_max_temp_up_to_one_degree_under_the_thermal_park_is_taken(limit, monkeypatch):
    monkeypatch.setitem(main.__globals__, 'run', lambda args: args.max_temp)
    assert main(['--platform', 'arm', '--out', 'x.csv', '--max-temp', limit]) == int(limit)


def test_start_only_needs_no_csv_but_a_platform():
    with pytest.raises(SystemExit):
        main(['--start-only'])
    with pytest.raises(SystemExit):
        main(['--platform', 'arm'])


@pytest.mark.parametrize('temps, ok', [
    ({'joint6_to_joint5': 54}, True), ({'joint6_to_joint5': 55}, False),
    ({'joint6_to_joint5': 40, 'joint5_to_joint4': 58}, False),
    ({}, False), (None, False),
])
def test_a_goal_waits_for_cool_servos_and_for_a_reading(temps, ok):
    assert (heat_problem(temps, 55) is None) == ok


def test_no_reading_is_named_as_such():
    assert 'no servo temperatures' in heat_problem(None, 55)
    assert heat_problem({'joint6_to_joint5': 60}, 55).startswith('J5 at 60 degC')
