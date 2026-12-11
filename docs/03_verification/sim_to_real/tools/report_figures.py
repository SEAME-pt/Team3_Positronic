#!/usr/bin/env python3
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
# Prompt:
#   #53: the report should be visual, not only tables. Write report_figures.py next to
#   compare_runs.py: from the goal runs in runs/ (<goal>_sim_<n>, <goal>_real_<n>, _FAILED
#   skipped), using compare_runs.py's per-move comparison, write four PNGs, one question each:
#   an overview heatmap of the max real - sim gap per goal and joint; per goal and joint, bars of
#   the real - sim gap next to the two noise floors (sim vs sim, real vs real); tracking error
#   against joint speed for Gazebo and the arm, with the lag fitted as the slope; a histogram of
#   real - sim per joint. Gazebo is always blue and the arm orange. Without real runs, write only
#   what Gazebo can show. Pure functions tested without ROS 2 or bags.
"""Make the figures of the #53 sim-to-real report from the goal runs' bags.

  python3 report_figures.py --runs runs --out docs/03_verification/sim_to_real/figures

Reads runs/<goal>_sim_<n> and runs/<goal>_real_<n> (a _FAILED run is skipped). The first run of
each world is the baseline. Writes 53_overview_heatmap.png, 53_gap_vs_noise.png,
53_error_vs_speed.png and 53_difference_histogram.png, and prints each run's fitted lag.
Without real runs, writes only the Gazebo parts (error vs speed, the sim noise floor).
Run it inside the ROS 2 container, where rosbag2_py exists. Exit code 0 on success, 1 otherwise.
"""

import argparse
import glob
import math
import os
import re
import sys

import compare_runs as compare
import numpy as np

HOME = [0.0] * 6
GOALS = ('G1', 'G2', 'G3')
WORLDS = ('sim', 'real')
ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3', 'joint5_to_joint4',
              'joint6_to_joint5', 'joint6output_to_joint6']
MOVING = math.radians(0.1)  # rad/s: slower samples (holds) are not used to fit the lag
FLOOR = math.radians(0.001)  # rad: the gap figure's log axis starts here

# Light-surface palette of the dataviz reference instance: categorical slots 1 to 3 pass the
# all-pairs colour-blindness checks, so they are safe in a scatter. The entity keeps its colour
# in every figure: Gazebo blue, the arm orange, real - sim aqua.
COLOURS = {'sim': '#257de0', 'real': '#f47230', 'gap': '#00b894'}
LABELS = {'sim': 'Gazebo', 'real': 'Real arm'}
TEXT = '#191919'
TEXT_SECONDARY = '#666666'
GRID = '#e5e5e5'
SEQUENTIAL = ['#cce3fd', '#9dc8f7', '#6aabf1', '#338ced', '#2370cd', '#1757ac', '#0e3d7e']


def find_runs(runs_dir, goal, world):
    """Return the run folders of one goal and world, sorted by run number, _FAILED skipped."""
    pattern = re.compile(rf'^{re.escape(goal)}_{world}_(\d+)$')
    found = []
    for path in glob.glob(os.path.join(runs_dir, f'{goal}_{world}_*')):
        match = pattern.match(os.path.basename(path))
        if match and os.path.isdir(path):
            found.append((int(match.group(1)), path))
    return [path for _, path in sorted(found)]


def worst_per_joint(baseline, others):
    """Return {joint: max abs (rad)} of every other run - baseline, worst run and move."""
    worst = {name: 0.0 for name in baseline.joint_names}
    for other in others:
        for _, _, _, per_joint in compare.compare_moves(baseline, other, HOME):
            for name, values in per_joint.items():
                worst[name] = max(worst[name], values['max abs'])
    return worst


def differences(baseline, others):
    """Return every sample of other - baseline (rad), per move lined up, stacked: (n, joints)."""
    pieces = [difference for other in others
              for _, _, difference, _ in compare.compare_moves(baseline, other, HOME)]
    return np.vstack(pieces) if pieces else np.empty((0, len(baseline.joint_names)))


def speed_and_error(run):
    """Return (reference speed, feedback - reference), both (n, joints), in rad/s and rad."""
    run = compare.increasing(run)
    seconds = (run.stamp_ns - run.stamp_ns[0]) / compare.NS_PER_S
    return np.gradient(run.reference, seconds, axis=0), run.feedback - run.reference


def fit_lag(speed, error, moving=MOVING):
    """Return (lag s, offset rad) of error = -lag * speed + offset, fitted where it moves.

    A pure delay of d seconds gives error = -d * speed; a joint that stops short adds an
    offset. The first d seconds of a move are already fast but the error is still building, so
    the line is fitted twice: the second time without the samples more than 3 times the median
    residual off the first line. Returns (nan, nan) when the joint never moves faster than
    `moving`.
    """
    mask = np.abs(speed) > moving
    if np.count_nonzero(mask) < 2:
        return math.nan, math.nan
    speed, error = speed[mask], error[mask]
    slope, offset = np.polyfit(speed, error, 1)
    residual = np.abs(error - (slope * speed + offset))
    keep = residual <= 3.0 * np.median(residual) + 1e-12
    if np.count_nonzero(keep) >= 2:
        slope, offset = np.polyfit(speed[keep], error[keep], 1)
    return float(-slope), float(offset)


def gather(runs_dir, goals=GOALS, read=None):
    """Read every goal's runs and return what the figures need.

    {goal: {'sim': [Run], 'real': [Run], 'sim_noise': {joint: rad}, 'real_noise': ...,
    'gap': {joint: rad}, 'gap_samples': array}}; a missing world gives empty lists and dicts.
    """
    read = read or compare.read_bag
    data = {}
    for goal in goals:
        entry = {world: [read(path) for path in find_runs(runs_dir, goal, world)]
                 for world in WORLDS}
        for world in WORLDS:
            runs = entry[world]
            entry[f'{world}_noise'] = worst_per_joint(runs[0], runs[1:]) if len(runs) > 1 else {}
        if entry['sim'] and entry['real']:
            entry['gap'] = worst_per_joint(entry['sim'][0], entry['real'])
            entry['gap_samples'] = differences(entry['sim'][0], entry['real'])
        else:
            entry['gap'], entry['gap_samples'] = {}, None
        if entry['sim'] or entry['real']:
            data[goal] = entry
    return data


def joint_names(data):
    """Return the joint names of the first run found."""
    for entry in data.values():
        for world in WORLDS:
            if entry[world]:
                return entry[world][0].joint_names
    raise ValueError('no runs found')


def short(name):
    """Return J1 ... J6 for joint2_to_joint1 ... joint6output_to_joint6."""
    return f'J{ARM_JOINTS.index(name) + 1}' if name in ARM_JOINTS else name


# --- Figures (matplotlib, imported inside so the functions above need none) ---------------

def pyplot():
    """Return matplotlib.pyplot with the Agg backend and the report's recessive style."""
    import matplotlib
    matplotlib.use('Agg')  # no display in the container
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        'axes.edgecolor': GRID, 'axes.labelcolor': TEXT_SECONDARY, 'axes.titlecolor': TEXT,
        'xtick.color': TEXT_SECONDARY, 'ytick.color': TEXT_SECONDARY, 'text.color': TEXT,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
        'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False,
        'font.size': 9,
    })
    return plt


def save(figure, path):
    """Write the figure and close it."""
    figure.tight_layout()
    figure.savefig(path, dpi=110, facecolor='white')
    print(f'Figure: {path}')


def overview_heatmap(data, path):
    """Goals x joints, colour and number = max |real - sim| in degrees."""
    plt = pyplot()
    from matplotlib.colors import LinearSegmentedColormap
    goals = [goal for goal, entry in data.items() if entry['gap']]
    joints = joint_names(data)
    values = np.array([[math.degrees(data[goal]['gap'][name]) for name in joints]
                       for goal in goals])
    figure, axes = plt.subplots(figsize=(7.5, 0.7 * len(goals) + 1.6))
    image = axes.imshow(values, cmap=LinearSegmentedColormap.from_list('seq', SEQUENTIAL),
                        vmin=0.0, aspect='auto')
    axes.grid(False)
    axes.set_xticks(range(len(joints)), [short(name) for name in joints])
    axes.set_yticks(range(len(goals)), goals)
    middle = (values.max() if values.size else 0.0) / 2.0
    for row, goal in enumerate(goals):
        for column in range(len(joints)):
            value = values[row, column]
            axes.text(column, row, f'{value:.2f}', ha='center', va='center',
                      color='white' if value > middle else TEXT)
    bar = figure.colorbar(image, ax=axes)
    bar.set_label('max |real - sim|, deg')
    axes.set_title('Largest real - sim gap per goal and joint (worst run and move)', loc='left')
    save(figure, path)
    plt.close(figure)


def gap_vs_noise(data, path):
    """Per goal (rows), per joint: the real - sim gap next to the two noise floors."""
    plt = pyplot()
    goals = list(data)
    joints = joint_names(data)
    series = [('sim_noise', 'Gazebo vs Gazebo', COLOURS['sim']),
              ('real_noise', 'Real vs real', COLOURS['real']),
              ('gap', 'Real vs Gazebo', COLOURS['gap'])]
    series = [item for item in series if any(data[goal][item[0]] for goal in goals)]
    figure, axes = plt.subplots(len(goals), 1, figsize=(8.0, 2.2 * len(goals) + 0.6),
                                sharex=True, sharey=True, squeeze=False)
    width = 0.8 / len(series)
    positions = np.arange(len(joints))
    for row, goal in enumerate(goals):
        axis = axes[row][0]
        for number, (key, label, colour) in enumerate(series):
            # Log axis: a 0 (a joint that does not move) is drawn at the floor.
            values = [math.degrees(max(data[goal][key].get(name, math.nan), FLOOR))
                      for name in joints]
            axis.bar(positions + (number - (len(series) - 1) / 2) * width, values, width * 0.9,
                     color=colour, label=label)
        axis.set_ylabel(f'{goal}\nmax abs, deg')
        axis.set_yscale('log')
        axis.grid(axis='x', visible=False)
    axes[-1][0].set_xticks(positions, [short(name) for name in joints])
    handles, labels = axes[0][0].get_legend_handles_labels()
    figure.suptitle('A gap means something only where it is taller than both noise floors '
                    '(log scale)', x=0.01, y=0.995, ha='left', color=TEXT)
    figure.legend(handles, labels, ncol=len(series), loc='upper left',
                  bbox_to_anchor=(0.01, 0.965))
    figure.tight_layout(rect=(0.0, 0.0, 1.0, 0.93))
    figure.savefig(path, dpi=110, facecolor='white')
    print(f'Figure: {path}')
    plt.close(figure)


def error_vs_speed(data, path, step=3):
    """Per joint: tracking error against reference speed, Gazebo and the arm, with the fit."""
    plt = pyplot()
    joints = joint_names(data)
    figure, axes = plt.subplots(2, 3, figsize=(10.0, 5.6), squeeze=False)
    lags = {}
    for world in WORLDS:
        runs = [run for entry in data.values() for run in entry[world]]
        if not runs:
            continue
        pairs = [speed_and_error(run) for run in runs]
        speed = np.vstack([pair[0] for pair in pairs])
        error = np.vstack([pair[1] for pair in pairs])
        for j, name in enumerate(joints):
            axis = axes[j // 3][j % 3]
            lag, offset = fit_lag(speed[:, j], error[:, j])
            lags[(world, name)] = lag
            label = LABELS[world] + ('' if math.isnan(lag) else f', lag {lag:.2f} s')
            axis.scatter(np.degrees(speed[::step, j]), np.degrees(error[::step, j]), s=6,
                         color=COLOURS[world], alpha=0.35, linewidths=0, label=label)
            if not math.isnan(lag):
                # 1st to 99th percentile: a few spikes of the reference (the move to home)
                # would stretch the line far past the data.
                ends = np.percentile(speed[:, j], [1.0, 99.0])
                axis.plot(np.degrees(ends), np.degrees(-lag * ends + offset), '--',
                          color=COLOURS[world], linewidth=2)
    for j, name in enumerate(joints):
        axis = axes[j // 3][j % 3]
        axis.set_title(short(name), loc='left')
        axis.axhline(0.0, color=TEXT_SECONDARY, linewidth=0.8)
        axis.axvline(0.0, color=TEXT_SECONDARY, linewidth=0.8)
        axis.set_xlabel('reference speed, deg/s')
        axis.set_ylabel('feedback - reference, deg')
        handles, _ = axis.get_legend_handles_labels()
        if handles:
            axis.legend(fontsize=7, loc='upper right', markerscale=2)
    figure.suptitle('Tracking error against speed: the slope is the lag, the offset at 0 is '
                    'where the arm stops', x=0.01, ha='left', color=TEXT)
    save(figure, path)
    plt.close(figure)
    return lags


def difference_histogram(data, path, bins=60):
    """Per joint: the distribution of real - sim over every goal, run and move."""
    plt = pyplot()
    joints = joint_names(data)
    samples = np.vstack([entry['gap_samples'] for entry in data.values()
                         if entry['gap_samples'] is not None])
    figure, axes = plt.subplots(2, 3, figsize=(10.0, 5.0), squeeze=False)
    for j, name in enumerate(joints):
        axis = axes[j // 3][j % 3]
        values = np.degrees(samples[:, j])
        axis.hist(values, bins=bins, color=COLOURS['gap'], edgecolor='white', linewidth=0.5)
        axis.axvline(0.0, color=TEXT_SECONDARY, linewidth=0.8)
        axis.set_title(f'{short(name)}   mean {values.mean():+.2f}, SD {values.std():.2f} deg',
                       loc='left')
        axis.set_xlabel('real - sim, deg')
        axis.grid(axis='x', visible=False)
    figure.suptitle('Real - sim, every sample of every goal, run and move: a shifted peak is a '
                    'bias, a wide one is noise', x=0.01, ha='left', color=TEXT)
    save(figure, path)
    plt.close(figure)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--runs', default='runs', help='folder with the run folders')
    parser.add_argument('--out', default='.', help='folder for the PNGs')
    parser.add_argument('--goals', nargs='+', default=list(GOALS))
    args = parser.parse_args(argv)
    try:
        data = gather(args.runs, args.goals)
        if not data:
            raise ValueError(f'no goal runs in {args.runs}')
        os.makedirs(args.out, exist_ok=True)
        lags = error_vs_speed(data, os.path.join(args.out, '53_error_vs_speed.png'))
        gap_vs_noise(data, os.path.join(args.out, '53_gap_vs_noise.png'))
        if any(entry['gap'] for entry in data.values()):
            overview_heatmap(data, os.path.join(args.out, '53_overview_heatmap.png'))
            difference_histogram(data, os.path.join(args.out, '53_difference_histogram.png'))
        else:
            print('note: no real runs, so no heatmap and no histogram')
        for (world, name), lag in sorted(lags.items()):
            text = 'does not move' if math.isnan(lag) else f'{lag:.3f} s'
            print(f'lag {LABELS[world]:9s} {short(name)}: {text}')
    except (ValueError, RuntimeError) as error:  # RuntimeError: rosbag2 cannot open a bag
        print(f'ERROR: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
