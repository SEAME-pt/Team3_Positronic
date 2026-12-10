#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #44: the pose error of 20 Cartesian goals sent through MoveIt, in Gazebo and on the arm.
#   Only where the move ends counts: how far tcp ends from where each goal asked, in mm and
#   degrees. Read the goal list (goals.yaml) and the CSV files the runner writes, one per
#   platform, and print one Markdown table, one row per goal: position and orientation error in
#   Gazebo and on the arm, with the mean and the max. On the arm the position comes from an
#   external measurement (ruler or caliper) and the orientation from the forward kinematics of
#   the measured joints. Pure functions, no ROS, unit-tested.
"""
Pose error of the #44 goals: one Markdown table from the runner's CSV files.

    python3 pose_error.py --goals ../goals.yaml --gazebo ../data/gazebo.csv --arm ../data/arm.csv

Position error is the distance from the goal position to where tcp ended, in mm. Orientation
error is the angle of the rotation from the goal orientation to the one tcp ended with, in deg.
"""

import argparse
import csv
import math
import sys

import yaml

FRAME = 'g_base'
LINK = 'tcp'
JOINTS = 6

# The runner's CSV columns, in this order. Joints in rad, fk_* in m and quaternion (x, y, z, w),
# ext_* in mm: the external measurement of tcp in g_base, empty when not measured.
FIELDS = (
    'id', 'platform', 'result',
    'j1', 'j2', 'j3', 'j4', 'j5', 'j6',
    'fk_x', 'fk_y', 'fk_z', 'fk_qx', 'fk_qy', 'fk_qz', 'fk_qw',
    'ext_x_mm', 'ext_y_mm', 'ext_z_mm',
    'stamp',
)
RESULT_OK = 'OK'
NO_VALUE = '—'


class Goal:
    """
    One pose goal: an id, a position (m) and a unit quaternion (x, y, z, w), in g_base.

    `shared` names the same goal in another issue (e.g. '#53 G1 front_mid'), or is empty.
    """

    def __init__(self, goal_id, position, orientation, orientation_name='', shared=''):
        self.id = goal_id
        self.position = position
        self.orientation = orientation
        self.orientation_name = orientation_name
        self.shared = shared

    @property
    def label(self):
        """The id, with the other issue's name of the goal when it is shared."""
        return f'{self.id} ({self.shared})' if self.shared else self.id


def _finite_numbers(values, count, what):
    """Return `values` as a tuple of `count` finite floats, or raise ValueError."""
    if not isinstance(values, (list, tuple)) or len(values) != count:
        raise ValueError(f'{what}: expected {count} numbers, got {values!r}')
    out = []
    for value in values:
        if isinstance(value, bool):
            raise ValueError(f'{what}: {value!r} is not a number')
        number = float(value)
        if not math.isfinite(number):
            raise ValueError(f'{what}: {value!r} is not finite')
        out.append(number)
    return tuple(out)


def normalise(quaternion):
    """Return `quaternion` scaled to unit length. A zero quaternion raises ValueError."""
    norm = math.sqrt(sum(c * c for c in quaternion))
    if norm < 1e-9:
        raise ValueError(f'quaternion {quaternion!r} has no length')
    return tuple(c / norm for c in quaternion)


def _goal(entry, orientations, what):
    if not isinstance(entry, dict) or 'id' not in entry:
        raise ValueError(f'{what}: needs an id')
    name = entry.get('orientation')
    if name not in orientations:
        raise ValueError(f"{what} {entry['id']}: unknown orientation {name!r}")
    position = _finite_numbers(entry.get('position'), 3, f"{what} {entry['id']} position")
    shared = entry.get('shared') or ''
    if not isinstance(shared, str):
        raise ValueError(f"{what} {entry['id']}: shared must be text, got {shared!r}")
    return Goal(str(entry['id']), position, orientations[name], name, shared)


def load_goals(path):
    """
    Read goals.yaml and return (start, goals), both Goal, goals in file order.

    Raises ValueError when the file is not in g_base, does not place tcp, names an orientation
    it does not define, or repeats an id.
    """
    with open(path, encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)
    if not isinstance(cfg, dict):
        raise ValueError(f'{path}: not a goal list')
    if cfg.get('frame_id') != FRAME:
        raise ValueError(f"goals are in {cfg.get('frame_id')!r}, not in {FRAME!r}")
    if cfg.get('link') != LINK:
        raise ValueError(f"goals place {cfg.get('link')!r}, not {LINK!r}")
    orientations = {
        name: normalise(_finite_numbers(q, 4, f'orientation {name}'))
        for name, q in (cfg.get('orientations') or {}).items()
    }
    start = _goal(cfg.get('start'), orientations, 'start')
    goals = [_goal(entry, orientations, 'goal') for entry in cfg.get('goals') or []]
    if not goals:
        raise ValueError(f'{path}: no goals')
    ids = [g.id for g in goals] + [start.id]
    repeated = sorted({i for i in ids if ids.count(i) > 1})
    if repeated:
        raise ValueError(f'repeated ids: {", ".join(repeated)}')
    return start, goals


def position_error_mm(goal_m, reached_m):
    """Distance between two points given in metres, in millimetres."""
    return 1000.0 * math.dist(goal_m, reached_m)


def orientation_error_deg(goal_q, reached_q):
    """
    Angle of the rotation from `goal_q` to `reached_q`, in degrees, 0 to 180.

    q and -q are the same orientation: the absolute value of the dot product takes care of it.
    """
    a = normalise(goal_q)
    b = normalise(reached_q)
    dot = min(1.0, abs(sum(x * y for x, y in zip(a, b))))
    return math.degrees(2.0 * math.acos(dot))


def parse_external_mm(text):
    """
    Read an external measurement typed as 'x y z' in mm (spaces or commas).

    Returns a tuple of three floats, or None for an empty line (not measured). Anything else
    raises ValueError.
    """
    words = text.replace(',', ' ').split()
    if not words:
        return None
    if len(words) != 3:
        raise ValueError(f'type three numbers, x y z in mm: got {len(words)} values')
    try:
        values = tuple(float(w) for w in words)
    except ValueError:
        raise ValueError(f'{text!r} is not three numbers') from None
    if not all(math.isfinite(v) for v in values):
        raise ValueError('the values must be finite')
    return values


def make_row(goal_id, platform, result, joints=None, fk_pose=None, external_mm=None, stamp=''):
    """Return one CSV row as a dict of FIELDS. Missing parts are empty strings."""
    row = {field: '' for field in FIELDS}
    row.update(id=goal_id, platform=platform, result=result, stamp=stamp)
    if joints is not None:
        if len(joints) != JOINTS:
            raise ValueError(f'expected {JOINTS} joint values, got {len(joints)}')
        row.update({f'j{i + 1}': f'{q:.6f}' for i, q in enumerate(joints)})
    if fk_pose is not None:
        (x, y, z), (qx, qy, qz, qw) = fk_pose
        row.update(fk_x=f'{x:.6f}', fk_y=f'{y:.6f}', fk_z=f'{z:.6f}',
                   fk_qx=f'{qx:.6f}', fk_qy=f'{qy:.6f}', fk_qz=f'{qz:.6f}', fk_qw=f'{qw:.6f}')
    if external_mm is not None:
        row.update(ext_x_mm=f'{external_mm[0]:.1f}', ext_y_mm=f'{external_mm[1]:.1f}',
                   ext_z_mm=f'{external_mm[2]:.1f}')
    return row


def _floats(row, keys):
    """Return the values of `keys` in `row` as floats, or None if any of them is empty."""
    values = [row.get(k, '') for k in keys]
    if any(v is None or str(v).strip() == '' for v in values):
        return None
    return tuple(float(v) for v in values)


def read_run(path):
    """
    Read a runner CSV and return {goal id: row}. A goal run twice keeps its last row.

    Raises ValueError when a column of FIELDS is missing.
    """
    with open(path, encoding='utf-8', newline='') as fh:
        reader = csv.DictReader(fh)
        missing = [f for f in FIELDS if f not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f'{path}: missing columns {", ".join(missing)}')
        return {row['id']: row for row in reader}


class Errors:
    """The errors of one goal on one platform. None where there is nothing to compute."""

    def __init__(self, result='', fk_pos_mm=None, ext_pos_mm=None, ori_deg=None):
        self.result = result
        self.fk_pos_mm = fk_pos_mm
        self.ext_pos_mm = ext_pos_mm
        self.ori_deg = ori_deg

    @property
    def ok(self):
        return self.result == RESULT_OK


def goal_errors(goal, row):
    """Return the Errors of `goal` from its CSV `row` (None when the goal was not run)."""
    if row is None:
        return Errors()
    if row.get('result') != RESULT_OK:
        return Errors(result=row.get('result', ''))
    errors = Errors(result=RESULT_OK)
    fk_position = _floats(row, ('fk_x', 'fk_y', 'fk_z'))
    fk_orientation = _floats(row, ('fk_qx', 'fk_qy', 'fk_qz', 'fk_qw'))
    external = _floats(row, ('ext_x_mm', 'ext_y_mm', 'ext_z_mm'))
    if fk_position is not None:
        errors.fk_pos_mm = position_error_mm(goal.position, fk_position)
    if fk_orientation is not None:
        errors.ori_deg = orientation_error_deg(goal.orientation, fk_orientation)
    if external is not None:
        errors.ext_pos_mm = position_error_mm(goal.position, tuple(v / 1000.0 for v in external))
    return errors


def _cell(value, result='', digits=1):
    if value is not None:
        return f'{value:.{digits}f}'
    if result and result != RESULT_OK:
        return result
    return NO_VALUE


def _stats(values):
    """Return (mean, max) of the values that are not None, or (None, None)."""
    present = [v for v in values if v is not None]
    if not present:
        return None, None
    return sum(present) / len(present), max(present)


# (header, platform, attribute) of every error column. Gazebo position is the FK of the Gazebo
# joints. On the arm, the external measurement is the position error; the FK of the measured
# joints is shown next to it, so the part due to the joints alone shows.
COLUMNS = (
    ('Gazebo pos (mm)', 'gazebo', 'fk_pos_mm'),
    ('Gazebo ori (deg)', 'gazebo', 'ori_deg'),
    ('Arm pos, external (mm)', 'arm', 'ext_pos_mm'),
    ('Arm pos, FK of joints (mm)', 'arm', 'fk_pos_mm'),
    ('Arm ori, FK of joints (deg)', 'arm', 'ori_deg'),
)


def error_table(goals, gazebo_rows=None, arm_rows=None):
    """
    Return the Markdown table: one row per goal, then the mean and the max of each column.

    Only the columns of the platforms given (not None) are in the table. A goal that did not end
    OK shows its result code instead of numbers and is left out of the mean and the max. A value
    that was not measured shows as a dash.
    """
    runs = {p: rows for p, rows in (('gazebo', gazebo_rows), ('arm', arm_rows))
            if rows is not None}
    if not runs:
        raise ValueError('no run given: a Gazebo or an arm CSV is needed')
    shown = [c for c in COLUMNS if c[1] in runs]
    header = ['Goal', 'Position (m)', 'Orientation'] + [c[0] for c in shown]
    lines = ['| ' + ' | '.join(header) + ' |', '|' + '---|' * len(header)]
    columns = {c[0]: [] for c in shown}
    for goal in goals:
        errors = {p: goal_errors(goal, rows.get(goal.id)) for p, rows in runs.items()}
        position = ', '.join(f'{v:.3f}' for v in goal.position)
        cells = [goal.label, position, goal.orientation_name]
        for title, platform, attribute in shown:
            value = getattr(errors[platform], attribute)
            columns[title].append(value)
            digits = 2 if attribute == 'ori_deg' else 1
            cells.append(_cell(value, errors[platform].result, digits))
        lines.append('| ' + ' | '.join(cells) + ' |')
    for label, index in (('**Mean**', 0), ('**Max**', 1)):
        cells = [label, '', '']
        for title, _, attribute in shown:
            digits = 2 if attribute == 'ori_deg' else 1
            cells.append(_cell(_stats(columns[title])[index], digits=digits))
        lines.append('| ' + ' | '.join(cells) + ' |')
    return '\n'.join(lines)


def ok_count(goals, rows):
    """Return how many of `goals` ended OK in `rows`."""
    return sum(1 for g in goals if (rows or {}).get(g.id, {}).get('result') == RESULT_OK)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goals', required=True, help='goals.yaml')
    parser.add_argument('--gazebo', help='CSV of the Gazebo run')
    parser.add_argument('--arm', help='CSV of the arm run')
    args = parser.parse_args(argv)
    try:
        _, goals = load_goals(args.goals)
        gazebo = read_run(args.gazebo) if args.gazebo else None
        arm = read_run(args.arm) if args.arm else None
        table = error_table(goals, gazebo, arm)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    print(table)
    print()
    counts = [f'{name} {ok_count(goals, rows)}/{len(goals)}'
              for name, rows in (('Gazebo', gazebo), ('arm', arm)) if rows is not None]
    print('OK: ' + ', '.join(counts))
    return 0


if __name__ == '__main__':
    sys.exit(main())
