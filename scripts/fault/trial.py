# Copyright 2026 Positronic
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


# AI-generated (Claude, Anthropic).
# Reviewed, and some parts updated by hand.
# Prompt:
#   #52: the arithmetic of the fault scripts, without ROS so it is unit-tested: the move and
#   J1's limits, at rest, how far J1 went, how a run ended, the NaN held, pids from /proc.
#   After the runs on the arm of 4 Dec 2026: the routes missing after the cut.
"""
What the fault scripts of #52 compute, without ROS, so it is unit-tested (test_trial.py).

The move, when the arm counts as at rest, how far it went, and how a run ended. common.py
feeds it the /joint_states messages it receives and the instant of the fault.
"""

import math
import os
from typing import NamedTuple, Optional, Sequence
from xml.etree import ElementTree

JOINTS = ('joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
          'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6')
# The move of every case: J1 out and back, slow, long enough for the fault to land on the way.
MOVE_DEG = 20.0
MOVE_SPEED_DEG_S = 5.0
MOVE_S = MOVE_DEG / MOVE_SPEED_DEG_S
# At rest: every arm joint under REST_RAD_S for REST_SAMPLES messages in a row, as in
# docs/03_verification/safety_supervisor/tools/halt_latency.py.
REST_RAD_S = 0.02
REST_SAMPLES = 3
# /joint_states comes at 30 Hz: this long without one and the driver stopped publishing.
SILENT_S = 0.5
# Two servo steps: the reading's own noise, allowed on both sides of "held".
HELD_DEG = 0.18


class Sample(NamedTuple):
    """One /joint_states message: when it arrived, its stamp, the six arm joints."""

    at: float  # arrival, on this machine's clock, s
    stamp: float  # the header stamp, on the clock of the machine that sent it, s
    positions: list[float]  # rad, in JOINTS order
    velocities: list[float]  # rad/s, in JOINTS order


def arm_values(names: Sequence[str], values: Sequence[float]) -> Optional[list[float]]:
    """Return `values` of the six arm joints in JOINTS order, or None when one is missing."""
    by_name = dict(zip(names, values))
    if len(values) != len(names) or any(joint not in by_name for joint in JOINTS):
        return None
    return [by_name[joint] for joint in JOINTS]


def limits_from_urdf(xml: str) -> dict[str, tuple[float, float]]:
    """Return {arm joint: (lower, upper)} in rad from the <limit> of each joint of a URDF."""
    limits = {}
    for joint in ElementTree.fromstring(xml).iter('joint'):
        name, limit = joint.get('name'), joint.find('limit')
        if name not in JOINTS or limit is None:
            continue
        lower, upper = limit.get('lower'), limit.get('upper')
        if lower is not None and upper is not None:
            limits[name] = (float(lower), float(upper))
    return limits


def move_fits(j1_rad: float, lower: float, upper: float) -> bool:
    """Return whether J1 can go MOVE_DEG up from `j1_rad` without passing its limits."""
    return lower <= j1_rad and j1_rad + math.radians(MOVE_DEG) <= upper


def out_and_back(pose: Sequence[float]) -> list[tuple[list[float], float]]:
    """Return the two points of the move: (positions, seconds from the start) of each."""
    out = list(pose)
    out[0] += math.radians(MOVE_DEG)
    return [(out, MOVE_S), (list(pose), 2 * MOVE_S)]


def largest(values: Sequence[float]) -> float:
    """Return the largest value, or NaN when one is NaN (max() would depend on the order)."""
    return math.nan if any(math.isnan(value) for value in values) else max(values)


def fastest_deg_s(velocities: Sequence[float]) -> float:
    """Return the speed of the fastest joint, deg/s."""
    return math.degrees(largest([abs(velocity) for velocity in velocities]))


def travel_deg(before: Sequence[float], after: Sequence[float]) -> float:
    """Return how far the joint that moved most went from `before` to `after`, deg."""
    return math.degrees(largest([abs(two - one) for one, two in zip(before, after)]))


def at_rest(velocities: Sequence[float]) -> bool:
    """Return whether every joint is under REST_RAD_S (a NaN is not at rest)."""
    return all(abs(velocity) < REST_RAD_S for velocity in velocities)


def silent(last_at: float, fault_at: float, now: float) -> bool:
    """Return whether no /joint_states came for SILENT_S, counted from the fault at the most."""
    return now - max(last_at, fault_at) >= SILENT_S


def outcome(samples: Sequence[Sample], fault_at: float,
            now: float) -> tuple[str, Optional[Sample]]:
    """
    Return how the run ended and the sample its time is read from.

    'at rest' with the first sample of the rest the samples end in, when it has REST_SAMPLES
    after the fault (a slow turn of the move, with J1 moving again after it, is no stop); 'still
    moving' with the last sample; 'driver silent' when /joint_states stopped, with the last
    sample, or None when none came after the fault.
    """
    rest = []
    for sample in reversed(samples):
        if sample.at < fault_at or not at_rest(sample.velocities):
            break
        rest.append(sample)
    if len(rest) >= REST_SAMPLES:
        return 'at rest', rest[-1]
    last = samples[-1]
    if not silent(last.at, fault_at, now):
        return 'still moving', last
    return 'driver silent', last if last.at >= fault_at else None


def held(end_deg: float, at_fault_deg: float) -> bool:
    """
    Return whether J1 held after the NaN: it ends between where it was then and the command.

    Both are from the last good command, deg; HELD_DEG is allowed on either side.
    """
    low, high = sorted((at_fault_deg, 0.0))
    return low - HELD_DEG <= end_deg <= high + HELD_DEG


def refused(lines: Sequence[tuple[float, int, str, str]], fault_at: float) -> bool:
    """
    Return whether the driver said "Command refused" at or after the fault.

    `lines` are the /rosout lines common.py keeps: (arrival, level, node, text).
    """
    return any(at >= fault_at and text.startswith('Command refused')
               for at, _, _, text in lines)


def pids_named(name: str, proc: str = '/proc') -> list[int]:
    """Return the pids of the processes called `name` (the kernel keeps 15 characters)."""
    found = []
    for entry in os.listdir(proc):
        if not entry.isdigit():
            continue
        try:
            with open(os.path.join(proc, entry, 'comm')) as comm:
                if comm.read().strip() == name[:15]:
                    found.append(int(entry))
        except OSError:
            pass  # the process ended while the list was read
    return found


def missing_routes(before: str, now: str) -> list[str]:
    """
    Return the destinations of `before` that `now` lacks, sorted.

    Both are outputs of `ip -4 route show dev INTERFACE`, whose lines start with the
    destination (`default`, `10.20.0.0/16`).
    """
    def destinations(table):
        return {line.split()[0] for line in table.splitlines() if line.strip()}
    return sorted(destinations(before) - destinations(now))


def halt_problems(reason: int, want_reason: int, stopped: bool, want_stopped: bool) -> list[str]:
    """
    Return what differs from the halt the case expects: 'reason', 'hardware', both or none.

    `reason` and `stopped` are the supervisor's last REASON_ and hardware_stopped, `want_reason`
    and `want_stopped` the case's (no confirmation when the driver was killed, #236).
    """
    problems = []
    if reason != want_reason:
        problems.append('reason')
    if stopped != want_stopped:
        problems.append('hardware')
    return problems
