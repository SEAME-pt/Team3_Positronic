# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Unit tests for check_goals.py (#44): the forward kinematics against the flange positions
#   Gazebo gave for the 5 goals of moveit_on_the_arm, the work box against go_to_point.py's,
#   an IK round trip, a pose out of reach, and the 180 deg case of the rotation vector. No ROS.
"""Tests of check_goals.py: python3 -m pytest docs/03_verification/pose_error/tools."""

import math

from check_goals import (Chain, check, DEFAULT_SCENE, DEFAULT_URDF, failures, placement,
                         quaternion_matrix, rotation_vector, smallest_singular_value, solve_ik,
                         workspace_box)
import numpy as np
from pose_error import Goal
import pytest
import yaml


@pytest.fixture(scope='module')
def chain():
    return Chain(DEFAULT_URDF)


@pytest.fixture(scope='module')
def box():
    with open(DEFAULT_SCENE, encoding='utf-8') as fh:
        return workspace_box(yaml.safe_load(fh))


def test_the_chain_has_the_six_arm_joints(chain):
    assert chain.names == ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
                           'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']


# Joints (deg) and g_base -> joint6_flange (m) from tf2_echo in Gazebo, the 5 goals of
# docs/03_verification/moveit_on_the_arm. Gazebo stops each joint a little off the goal, so
# 3 mm, not exact.
GAZEBO_FLANGE = [
    ((110, 50, 50, -30, -30, 60), (0.163, -0.189, 0.307)),
    ((0, 15, 15, 30, 30, -50), (-0.119, -0.043, 0.449)),
    ((-90, -50, 0, 75, 45, 0), (-0.032, -0.155, 0.402)),
    ((120, -80, 65, 100, 0, 60), (0.023, 0.088, 0.353)),
    ((0, 0, 0, 0, 0, 0), (0.046, -0.064, 0.468)),
]


@pytest.mark.parametrize('joints_deg, flange', GAZEBO_FLANGE)
def test_forward_kinematics_matches_gazebo(chain, joints_deg, flange):
    q = np.radians(joints_deg)
    assert np.linalg.norm(chain.fk(q, 'joint6_flange')[:3, 3] - flange) < 0.003


def test_tcp_is_0_1205_m_ahead_of_the_flange_with_the_flange_axes(chain):
    frames = chain.frames(np.radians((10, 20, 30, 40, 50, 60)))
    flange, tcp = frames['joint6_flange'], frames['tcp']
    local = flange[:3, :3].T @ (tcp[:3, 3] - flange[:3, 3])
    assert local == pytest.approx((0.0, -0.008, 0.1205), abs=1e-4)
    assert flange[:3, :3] == pytest.approx(tcp[:3, :3], abs=1e-4)


def test_a_wrong_joint_count_is_refused(chain):
    with pytest.raises(ValueError):
        chain.fk(np.zeros(5))


def test_the_box_is_the_one_go_to_point_uses(box):
    # go_to_point.py README: x -58.4..5.6, y -29.8..34.2, z -22.5..38 cm from (0.264, -0.022, 0.22)
    assert box['x'] == pytest.approx((-0.32, 0.32))
    assert box['y'] == pytest.approx((-0.32, 0.32))
    assert box['z'] == pytest.approx((-0.005, 0.60))


def test_ik_finds_back_a_pose_made_by_fk(chain):
    q = np.radians((20, -30, 60, -20, 30, 10))
    pose = chain.fk(q)
    rng = np.random.default_rng(0)
    for _ in range(20):
        found = solve_ik(chain, pose[:3, 3], pose[:3, :3], rng.uniform(chain.lower, chain.upper))
        if found is not None:
            break
    assert found is not None
    assert np.linalg.norm(chain.fk(found)[:3, 3] - pose[:3, 3]) < 1e-4


def test_a_pose_out_of_reach_has_no_solution(chain, box):
    far = Goal('far', (0.25, 0.0, 1.0), (1.0, 0.0, 0.0, 0.0), 'down')
    near = Goal('S', (0.264, -0.022, 0.22), (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5)), 'fwd')
    rows = check(chain, near, [far], box, restarts=5)
    assert rows[1][1] is None
    assert failures(rows)['far'] == 'no IK solution'


FORWARD = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))


def test_the_old_g12_is_refused_as_near_a_singularity(chain, box):
    # REJECTED by MoveIt in Gazebo on 2026-12-09; its replacement passes.
    start = Goal('S', (0.264, -0.022, 0.22), FORWARD, 'forward')
    old = Goal('old_G12', (0.23, -0.05, 0.18), FORWARD, 'forward')
    new = Goal('G12', (0.26, -0.05, 0.18), FORWARD, 'forward')
    rows = check(chain, start, [old, new], box, restarts=40)
    assert rows[1][4] < 0.03 <= rows[2][4]
    failed = failures(rows)
    assert list(failed) == ['old_G12']
    assert failed['old_G12'].startswith('near a singularity')


def test_joint_zero_is_a_singularity(chain):
    # J4 and J6 in line with the arm upright: a direction tcp cannot move in.
    assert smallest_singular_value(chain, np.zeros(6)) == pytest.approx(0.0, abs=1e-6)


def test_placement_refuses_an_arm_below_the_clearance(chain, box):
    lowest, ok = placement(chain, np.zeros(6), box, clearance=0.04)
    assert ok and lowest > 0.15
    _, ok = placement(chain, np.zeros(6), box, clearance=1.0)
    assert not ok


@pytest.mark.parametrize('q', [(1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)])
def test_rotation_vector_of_0_and_180_deg(q):
    vector = rotation_vector(quaternion_matrix(q))
    expected = 0.0 if q[3] == 1 else math.pi
    assert np.linalg.norm(vector) == pytest.approx(expected)
