#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #250: on the arm the team typed what they read, not tcp in g_base: x on the grid sheet,
#   whose edge touches the front of the base (55 mm from g_base, half the 110 mm footprint),
#   and every coordinate at the end of the fingertips, not between the pads (tcp). Turn the
#   readings CSV the runner wrote into the CSV pose_error.py reads: add 55 mm to x, and move
#   the point from the fingertip end back to tcp, 18 mm along the approach axis (tcp z) of each
#   goal's orientation. A goal listed as unreliable keeps its row without the external
#   measurement. Pure functions, no ROS, unit-tested.
"""
Turn the arm readings into tcp in g_base, for pose_error.py.

    python3 correct_readings.py --goals ../goals.yaml --unreliable G14
        ../data/2026-12-10_arm_readings.csv ../data/2026-12-10_arm.csv

What was read, for each goal:
  - x on the grid sheet, whose edge touches the front of the base: g_base x is 55 mm more
    (the base footprint is 110 mm along x, g_base is at its centre);
  - the point at the end of the fingertips, not between the pads: tcp is 18 mm back along the
    approach axis (tcp z), from the gripper's collision meshes with the gripper closed.
Everything else in each row (joints, FK, result) is copied as it is.
"""

import argparse
import csv
import math
import sys

from pose_error import FIELDS, load_goals

BASE_FRONT_MM = 55.0   # front edge of the base from g_base: half the 110 mm footprint along x
# Fingertip end beyond tcp along tcp z, gripper closed (-0.74 rad): 18.2 mm (gripper_left1) and
# 18.6 mm (gripper_right1) in the collision meshes. tcp itself is an estimate from the mesh (#200).
TIP_MM = 18.0


def approach_axis(quaternion):
    """Return the z axis of the orientation `quaternion` (x, y, z, w), in g_base, unit length."""
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = (c / norm for c in (x, y, z, w))
    return (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y))


def corrected_mm(reading_mm, quaternion, base_front_mm=BASE_FRONT_MM, tip_mm=TIP_MM):
    """
    Return tcp in g_base (mm) from one reading (mm): x from the sheet's edge, point at the tip.

    tcp = reading + (base_front, 0, 0) - tip * approach axis of the goal's orientation.
    """
    axis = approach_axis(quaternion)
    shifted = (reading_mm[0] + base_front_mm, reading_mm[1], reading_mm[2])
    return tuple(shifted[i] - tip_mm * axis[i] for i in range(3))


def correct_rows(rows, goals, unreliable=(), base_front_mm=BASE_FRONT_MM, tip_mm=TIP_MM):
    """
    Return the rows with ext_* as tcp in g_base. Rows without a reading are copied as they are.

    `goals` maps an id to its Goal (for the orientation). An id in `unreliable` keeps its row,
    joints and FK, with ext_* emptied. An id not in `goals` raises ValueError.
    """
    out = []
    for row in rows:
        row = dict(row)
        goal_id = row.get('id', '')
        if goal_id not in goals:
            raise ValueError(f'row for {goal_id!r}: not a goal of the goal file')
        keys = ('ext_x_mm', 'ext_y_mm', 'ext_z_mm')
        if goal_id in unreliable:
            row.update({k: '' for k in keys})
        elif all(str(row.get(k, '')).strip() for k in keys):
            reading = tuple(float(row[k]) for k in keys)
            tcp = corrected_mm(reading, goals[goal_id].orientation, base_front_mm, tip_mm)
            row.update({k: f'{v:.1f}' for k, v in zip(keys, tcp)})
        out.append(row)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goals', required=True)
    parser.add_argument('readings', help='the CSV the runner wrote, with the readings as typed')
    parser.add_argument('out', help='the CSV for pose_error.py, tcp in g_base')
    parser.add_argument('--unreliable', default='',
                        help='comma list of goal ids whose external reading is left out')
    parser.add_argument('--base-front', type=float, default=BASE_FRONT_MM)
    parser.add_argument('--tip', type=float, default=TIP_MM)
    args = parser.parse_args(argv)
    try:
        _, goals = load_goals(args.goals)
        with open(args.readings, encoding='utf-8', newline='') as fh:
            reader = csv.DictReader(fh)
            missing = [f for f in FIELDS if f not in (reader.fieldnames or [])]
            if missing:
                raise ValueError(f'{args.readings}: missing columns {", ".join(missing)}')
            rows = list(reader)
        unreliable = {w.strip() for w in args.unreliable.split(',') if w.strip()}
        rows = correct_rows(rows, {g.id: g for g in goals}, unreliable, args.base_front,
                            args.tip)
    except (OSError, ValueError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    with open(args.out, 'w', encoding='utf-8', newline='') as fh:
        writer = csv.DictWriter(fh, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(f'{len(rows)} rows written to {args.out}.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
