#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #44: before any run, check offline that each of the 20 pose goals (goals.yaml) and the start
#   pose can be reached by tcp with the arm's joint limits, from the URDF the launches use
#   (mycobot_280_jn_gripper_camera.urdf), and that the joint origins stay inside the box of
#   planning_scene.yaml with a margin above the bench. numpy only, no ROS: forward kinematics
#   from the URDF and a numeric IK with restarts. Print one table row per goal. This picks the
#   goals; MoveIt in Gazebo is still the real check (collisions with the meshes are not here).
#   After G12 was REJECTED in Gazebo: also refuse a goal whose every solution is near a
#   singularity, where KDL (Jacobian-based, 50 ms a try) does not converge. Print one progress
#   line per goal on stderr: the check takes about a minute.
"""
Offline reachability check of the #44 goals, from the URDF (no ROS, numpy only).

    python3 check_goals.py                      # repo defaults
    python3 check_goals.py --goals ../goals.yaml --urdf <path> --scene <path>

For each goal: is there an IK solution inside the joint limits whose joint origins are inside
the work box and at least --clearance above the bench, and far enough from a singularity? The
solution shown is the one closest to the start pose's, the way MoveIt's KDL seeds from the
current state. Exit code 1 if any goal fails.

Far from a singularity: the smallest singular value of the geometric Jacobian of tcp, at the best
of the solutions found, is at least --min-singular. Near a singularity a Jacobian-based IK, like
MoveIt's KDL with 50 ms a try, does not converge: G12 at (0.23, -0.05, 0.18) forward, 0.011 to
0.022, was REJECTED in Gazebo, while every goal at 0.036 or more passed.
"""

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from pose_error import load_goals
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..', '..', '..'))
DEFAULT_GOALS = os.path.join(HERE, '..', 'goals.yaml')
DEFAULT_URDF = os.path.join(REPO, 'src', 'positronic_description', 'urdf',
                            'mycobot_280_jn_sim', 'mycobot_280_jn_gripper_camera.urdf')
DEFAULT_SCENE = os.path.join(REPO, 'src', 'positronic_moveit_config', 'config',
                             'planning_scene.yaml')

BASE = 'g_base'
TIP = 'tcp'
# Joint origins checked against the box: from the elbow out to tcp. Origins only: the meshes
# around them are MoveIt's to check, in Gazebo.
CHECKED_LINKS = ('joint3', 'joint4', 'joint5', 'joint6', 'joint6_flange', 'gripper_base', 'tcp')

POSITION_TOL_M = 1e-4          # an IK solution is within 0.1 mm ...
ORIENTATION_TOL_RAD = 1e-3     # ... and 0.06 deg of the goal
DEFAULT_CLEARANCE_M = 0.04     # lowest checked origin above the bench top
DEFAULT_RESTARTS = 40
# Smallest singular value of the 6 x 6 Jacobian (m and rad mixed: a proxy, compared between goals
# of this arm only). 0.03 sits between the REJECTED G12 (0.022 at best) and the goals that passed
# in Gazebo (0.036 and more).
DEFAULT_MIN_SINGULAR = 0.03
SEED = 44


def rpy_matrix(roll, pitch, yaw):
    """URDF rpy: rotation about fixed x, then y, then z."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_angle_matrix(axis, angle):
    """Rotation of `angle` rad about the unit vector `axis` (Rodrigues)."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def quaternion_matrix(q):
    """Rotation matrix of the quaternion (x, y, z, w)."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_vector(m):
    """Axis times angle (rad) of the rotation matrix `m`."""
    angle = math.acos(max(-1.0, min(1.0, (np.trace(m) - 1.0) / 2.0)))
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        # Near 180 deg the formula below divides by ~0: take the axis from m + I instead.
        column = np.argmax(np.diag(m))
        axis = (m[:, column] + np.eye(3)[:, column])
        return angle * axis / np.linalg.norm(axis)
    axis = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
    return angle * axis / (2.0 * math.sin(angle))


def _floats(text, default):
    return [float(v) for v in (text or default).split()]


class Chain:
    """The serial chain from g_base to a tip link, read from a URDF."""

    def __init__(self, urdf_path, tip=TIP):
        root = ET.parse(urdf_path).getroot()
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        joints = []
        link = tip
        while link != BASE:
            if link not in by_child:
                raise ValueError(f'{urdf_path}: no chain from {BASE} to {tip}')
            joint = by_child[link]
            joints.append(joint)
            link = joint.find('parent').get('link')
        self.steps = []          # (child link, fixed 4x4, axis or None)
        self.lower, self.upper, self.names = [], [], []
        for joint in reversed(joints):
            origin = joint.find('origin')
            fixed = np.eye(4)
            if origin is not None:
                fixed[:3, :3] = rpy_matrix(*_floats(origin.get('rpy'), '0 0 0'))
                fixed[:3, 3] = _floats(origin.get('xyz'), '0 0 0')
            axis = None
            if joint.get('type') in ('revolute', 'continuous'):
                axis = np.array(_floats(joint.find('axis').get('xyz'), '1 0 0'))
                axis = axis / np.linalg.norm(axis)
                limit = joint.find('limit')
                self.lower.append(float(limit.get('lower', -math.pi)))
                self.upper.append(float(limit.get('upper', math.pi)))
                self.names.append(joint.get('name'))
            elif joint.get('type') != 'fixed':
                raise ValueError(
                    f"joint {joint.get('name')}: type {joint.get('type')} not handled")
            self.steps.append((joint.find('child').get('link'), fixed, axis))
        self.lower = np.array(self.lower)
        self.upper = np.array(self.upper)

    @property
    def dof(self):
        return len(self.names)

    def frames(self, q):
        """Return {link: 4x4 pose in g_base} for every link of the chain at joints `q` (rad)."""
        if len(q) != self.dof:
            raise ValueError(f'expected {self.dof} joint values, got {len(q)}')
        pose = np.eye(4)
        out = {}
        i = 0
        for link, fixed, axis in self.steps:
            pose = pose @ fixed
            if axis is not None:
                turn = np.eye(4)
                turn[:3, :3] = axis_angle_matrix(axis, q[i])
                pose = pose @ turn
                i += 1
            out[link] = pose
        return out

    def fk(self, q, link=TIP):
        """4x4 pose of `link` in g_base at joints `q` (rad)."""
        return self.frames(q)[link]


def pose_error(pose, position, rotation):
    """[position (m), rotation vector (rad)] from `pose` to the goal, both in g_base."""
    return np.concatenate([position - pose[:3, 3], rotation_vector(rotation @ pose[:3, :3].T)])


def jacobian(chain, frames):
    """Geometric Jacobian of tcp in g_base (6 x dof) from the link frames of one configuration."""
    tip = frames[TIP][:3, 3]
    columns = []
    for link, _, axis in chain.steps:
        if axis is None:
            continue
        z = frames[link][:3, :3] @ axis
        columns.append(np.concatenate([np.cross(z, tip - frames[link][:3, 3]), z]))
    return np.array(columns).T


def solve_ik(chain, position, rotation, seed, iterations=300):
    """
    Damped least squares from `seed`, joints kept inside the limits.

    Returns the joints (rad) of a solution within the tolerances, or None.
    """
    q = np.clip(np.asarray(seed, dtype=float), chain.lower, chain.upper)
    damping = 1e-4
    max_step = 0.3  # rad per iteration, so a far seed does not jump across a limit
    for _ in range(iterations):
        frames = chain.frames(q)
        e = pose_error(frames[TIP], position, rotation)
        if np.linalg.norm(e[:3]) < POSITION_TOL_M and np.linalg.norm(e[3:]) < ORIENTATION_TOL_RAD:
            return q
        jac = jacobian(chain, frames)
        delta = jac.T @ np.linalg.solve(jac @ jac.T + damping * np.eye(6), e)
        largest = np.abs(delta).max()
        if largest > max_step:
            delta *= max_step / largest
        q = np.clip(q + delta, chain.lower, chain.upper)
    return None


def workspace_box(scene):
    """Return {'x': (low, high), 'y': ..., 'z': ...}: inner wall faces, bench top, roof bottom."""
    boxes = {o['id']: o for o in scene.get('objects', []) if o.get('type') == 'box'}

    def face(obj_id, axis, sign):
        obj = boxes[obj_id]
        return float(obj['pose'].get(axis, 0.0)) + sign * float(obj['size']['xyz'.index(axis)]) / 2

    return {
        'x': (face('wall_back', 'x', 1), face('wall_front', 'x', -1)),
        'y': (face('wall_right', 'y', 1), face('wall_left', 'y', -1)),
        'z': (face('bench', 'z', 1), face('roof', 'z', -1)),
    }


def placement(chain, q, box, clearance):
    """Return (lowest origin height above the bench top, all origins inside the box)."""
    frames = chain.frames(q)
    points = np.array([frames[link][:3, 3] for link in CHECKED_LINKS])
    inside = all(
        ((points[:, i] > box[a][0]) & (points[:, i] < box[a][1])).all()
        for i, a in enumerate('xyz'))
    lowest = float(points[:, 2].min() - box['z'][0])
    return lowest, inside and lowest >= clearance


def solutions(chain, goal, box, clearance, rng, restarts):
    """Every IK solution of `goal` that is placed well: [(joints, lowest origin height)]."""
    position = np.array(goal.position)
    rotation = quaternion_matrix(goal.orientation)
    found = []
    for _ in range(restarts):
        seed = rng.uniform(chain.lower * 0.95, chain.upper * 0.95)
        q = solve_ik(chain, position, rotation, seed)
        if q is None:
            continue
        lowest, ok = placement(chain, q, box, clearance)
        if ok:
            found.append((q, lowest))
    return found


def smallest_singular_value(chain, q):
    """Smallest singular value of the geometric Jacobian of tcp at `q`: 0 at a singularity."""
    return float(np.linalg.svd(jacobian(chain, chain.frames(q)), compute_uv=False)[-1])


def check(chain, start, goals, box, clearance=DEFAULT_CLEARANCE_M, restarts=DEFAULT_RESTARTS,
          seed=SEED, progress=None):
    """
    Check the start and every goal. Return [(goal, joints, lowest, margin, singular)].

    joints is the solution closest to the start's (the start's own: closest to all zeros), None
    when there is no solution (and then the other three are None too). lowest is the height of
    the lowest checked origin above the bench top (m), margin the smallest distance of a joint to
    its limit (rad), both for that solution. singular is the largest, over all the solutions
    found, of the smallest singular value of the Jacobian: how far the best of them is from a
    singularity. progress(goal id), when given, is called as each goal starts.
    """
    rng = np.random.default_rng(seed)
    rows = []
    reference = np.zeros(chain.dof)
    for goal in [start] + list(goals):
        if progress is not None:
            progress(goal.id)
        found = solutions(chain, goal, box, clearance, rng, restarts)
        if not found:
            rows.append((goal, None, None, None, None))
            continue
        q, lowest = min(found, key=lambda s: np.linalg.norm(s[0] - reference))
        margin = float(np.minimum(q - chain.lower, chain.upper - q).min())
        singular = max(smallest_singular_value(chain, s[0]) for s in found)
        rows.append((goal, q, lowest, margin, singular))
        if goal is start:
            reference = q
    return rows


def failures(rows, min_singular=DEFAULT_MIN_SINGULAR):
    """Return {goal id: why} for the rows that fail: no solution, or near a singularity."""
    out = {}
    for goal, q, _, _, singular in rows:
        if q is None:
            out[goal.id] = 'no IK solution'
        elif singular < min_singular:
            out[goal.id] = f'near a singularity ({singular:.3f} < {min_singular})'
    return out


def report(rows, min_singular=DEFAULT_MIN_SINGULAR):
    """Markdown table of check()'s rows."""
    failed = failures(rows, min_singular)
    lines = ['| Goal | Position (m) | Orientation | OK | IK solution, J1..J6 (deg) '
             '| Lowest origin above bench (mm) | Closest to a limit (deg) '
             '| Smallest singular value |',
             '|---|---|---|---|---|---|---|---|']
    for goal, q, lowest, margin, singular in rows:
        position = ', '.join(f'{v:.3f}' for v in goal.position)
        ok = '**no**' if goal.id in failed else 'yes'
        if q is None:
            lines.append(f'| {goal.id} | {position} | {goal.orientation_name} | {ok} | | | | |')
            continue
        joints = ', '.join(f'{math.degrees(v):.0f}' for v in q)
        lines.append(f'| {goal.id} | {position} | {goal.orientation_name} | {ok} | {joints} '
                     f'| {lowest * 1000:.0f} | {math.degrees(margin):.0f} | {singular:.3f} |')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goals', default=DEFAULT_GOALS)
    parser.add_argument('--urdf', default=DEFAULT_URDF)
    parser.add_argument('--scene', default=DEFAULT_SCENE)
    parser.add_argument('--clearance', type=float, default=DEFAULT_CLEARANCE_M,
                        help='lowest joint origin above the bench top, m (default %(default)s)')
    parser.add_argument('--restarts', type=int, default=DEFAULT_RESTARTS)
    parser.add_argument('--min-singular', type=float, default=DEFAULT_MIN_SINGULAR,
                        help='smallest singular value of the Jacobian accepted '
                             '(default %(default)s)')
    args = parser.parse_args(argv)
    try:
        start, goals = load_goals(args.goals)
        chain = Chain(args.urdf)
        with open(args.scene, encoding='utf-8') as fh:
            box = workspace_box(yaml.safe_load(fh))
    except (OSError, KeyError, ValueError, ET.ParseError, yaml.YAMLError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    total = len(goals) + 1
    done = []

    def progress(goal_id):
        done.append(goal_id)
        print(f'checking {goal_id} ({len(done)}/{total})...', file=sys.stderr, flush=True)

    rows = check(chain, start, goals, box, args.clearance, args.restarts, progress=progress)
    print(report(rows, args.min_singular))
    failed = failures(rows, args.min_singular)
    print()
    for goal_id, why in failed.items():
        print(f'{goal_id}: {why}')
    if not failed:
        print(f'All {len(rows)} poses pass (start + {len(goals)} goals).')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
