# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Unit tests for correct_readings.py (#250): the approach axis of the three orientations of
#   goals.yaml, the correction of a forward and of a down reading, an unreliable goal, a row
#   without a reading, an unknown id, and the whole run on a small CSV. No ROS.
"""Tests of correct_readings.py (no ROS)."""

import csv
import math
import os

from correct_readings import approach_axis, correct_rows, corrected_mm, main
from pose_error import Goal, load_goals, make_row
import pytest
from run_goals import append_row

HERE = os.path.dirname(os.path.abspath(__file__))
GOALS = os.path.join(HERE, '..', 'goals.yaml')
H = math.sqrt(0.5)
FORWARD = (0.0, H, 0.0, H)
DOWN = (1.0, 0.0, 0.0, 0.0)
DOWN_60 = (0.8660254, 0.5, 0.0, 0.0)


@pytest.mark.parametrize('quaternion, axis', [
    (FORWARD, (1.0, 0.0, 0.0)),
    (DOWN, (0.0, 0.0, -1.0)),
    (DOWN_60, (0.0, 0.0, -1.0)),
    ((0.0, 0.0, 0.0, 2.0), (0.0, 0.0, 1.0)),
])
def test_approach_axis(quaternion, axis):
    assert approach_axis(quaternion) == pytest.approx(axis, abs=1e-6)


def test_a_forward_reading_moves_back_along_x():
    # Read 220 on the sheet at the tip: tcp is at 220 + 55 - 18.
    assert corrected_mm((220.0, -110.0, 120.0), FORWARD) == pytest.approx((257.0, -110.0, 120.0))


def test_a_down_reading_moves_up_along_z():
    # The tip is below tcp when the gripper points down.
    assert corrected_mm((135.0, -130.0, 50.0), DOWN) == pytest.approx((190.0, -130.0, 68.0))


def test_the_offsets_can_be_changed():
    assert corrected_mm((0.0, 0.0, 0.0), DOWN, base_front_mm=0.0, tip_mm=0.0) == (0.0, 0.0, 0.0)


GOAL_MAP = {'G01': Goal('G01', (0.26, -0.1, 0.12), FORWARD, 'forward'),
            'G14': Goal('G14', (0.085, 0.147, 0.07), DOWN_60, 'down_60')}


def test_rows_are_corrected_and_an_unreliable_goal_loses_its_reading():
    rows = [make_row('G01', 'arm', 'OK', [0.1] * 6, ((0.26, -0.1, 0.12), FORWARD),
                     (220.0, -110.0, 120.0)),
            make_row('G14', 'arm', 'OK', [0.2] * 6, ((0.085, 0.141, 0.064), DOWN_60),
                     (40.0, 60.0, 110.0))]
    out = correct_rows(rows, GOAL_MAP, unreliable={'G14'})
    first = (out[0]['ext_x_mm'], out[0]['ext_y_mm'], out[0]['ext_z_mm'])
    assert first == ('257.0', '-110.0', '120.0')
    assert out[1]['ext_x_mm'] == out[1]['ext_y_mm'] == out[1]['ext_z_mm'] == ''
    assert out[1]['fk_y'] == rows[1]['fk_y'] and out[1]['j1'] == rows[1]['j1']
    assert rows[0]['ext_x_mm'] == '220.0'  # the input is not changed


def test_a_row_without_a_reading_is_copied():
    row = make_row('G01', 'arm', 'REJECTED')
    assert correct_rows([row], GOAL_MAP) == [row]


def test_an_unknown_goal_is_refused():
    with pytest.raises(ValueError, match='G99'):
        correct_rows([make_row('G99', 'arm', 'OK')], GOAL_MAP)


def test_the_whole_run(tmp_path):
    readings = str(tmp_path / 'readings.csv')
    out = str(tmp_path / 'out.csv')
    _, goals = load_goals(GOALS)
    down = {g.id: g for g in goals}['G15']
    append_row(readings, make_row('G15', 'arm', 'OK', [0.0] * 6,
                                  (down.position, down.orientation), (135.0, -130.0, 50.0)))
    assert main(['--goals', GOALS, readings, out]) == 0
    row = next(csv.DictReader(open(out, encoding='utf-8')))
    assert (row['ext_x_mm'], row['ext_y_mm'], row['ext_z_mm']) == ('190.0', '-130.0', '68.0')
    assert main(['--goals', GOALS, str(tmp_path / 'none.csv'), out]) == 2
