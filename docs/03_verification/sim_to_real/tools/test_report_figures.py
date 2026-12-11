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
#   A pytest suite for report_figures.py that needs no ROS 2 and no bags: fake goal runs
#   (home -> goal, hold, goal -> home) built with numpy, a lag and an offset on the feedback,
#   read through gather()'s read hook. Cover: finding the run folders (sorted by number, _FAILED
#   and other goals skipped), the lag fit (a pure delay, an offset, a joint that never moves,
#   NaN-free), the worst gap per joint and the noise floors, gather() with and without real runs,
#   and main() writing the PNGs (all four with real runs, two without) or failing on no runs.

"""Unit tests for the #53 report figures (no ROS 2 needed)."""

import math

import compare_runs as compare
import numpy as np
import pytest
import report_figures as figures

JOINTS = figures.ARM_JOINTS
GOAL = np.array([0.35, -0.2, -1.0, 0.5, 0.3, 0.0])
SPEED = 0.35 / 4.0  # rad/s of joint 1 while it moves


def goal_run(name, lag_s=0.0, offset=0.0, back_s=9.0, rate_hz=30.0, length_s=16.0):
    """Return a goal run: out in 4 s from 1 s, back in 4 s from back_s; feedback lags lag_s."""
    seconds = np.arange(0.0, length_s, 1.0 / rate_hz)

    def reference(at):
        out = np.clip((at - 1.0) / 4.0, 0.0, 1.0)
        back = np.clip((at - back_s) / 4.0, 0.0, 1.0)
        return np.outer(out - back, GOAL)

    stamps = ((100.0 + seconds) * compare.NS_PER_S).astype(np.int64)
    return compare.Run(name, list(JOINTS), stamps, reference(seconds),
                       reference(seconds - lag_s) + offset)


def make_folders(tmp_path, names):
    for name in names:
        (tmp_path / name).mkdir()
    return str(tmp_path)


def reader(runs):
    """Return a read hook: folder path -> the fake run named like its folder."""
    return lambda path: runs[path.rstrip('/').split('/')[-1]]


def test_find_runs_sorts_by_number_and_skips_failed_and_other_goals(tmp_path):
    runs_dir = make_folders(tmp_path, ['G1_sim_10', 'G1_sim_2', 'G1_sim_3_FAILED', 'G2_sim_1',
                                       'G1_real_1', 'G1_sim_x', 'G11_sim_1'])
    found = figures.find_runs(runs_dir, 'G1', 'sim')
    assert [path.split('/')[-1] for path in found] == ['G1_sim_2', 'G1_sim_10']


def test_find_runs_of_a_missing_world_is_empty(tmp_path):
    assert figures.find_runs(make_folders(tmp_path, ['G1_sim_1']), 'G1', 'real') == []


def test_fit_lag_of_a_pure_delay():
    speed, error = figures.speed_and_error(goal_run('a', lag_s=0.3))
    lag, offset = figures.fit_lag(speed[:, 0], error[:, 0])
    assert lag == pytest.approx(0.3, abs=0.005)  # 0.290 with one plain fit
    assert offset == pytest.approx(0.0, abs=1e-3)


def test_fit_lag_sees_an_offset_apart_from_the_lag():
    speed, error = figures.speed_and_error(goal_run('a', lag_s=0.1, offset=0.02))
    lag, offset = figures.fit_lag(speed[:, 0], error[:, 0])
    assert lag == pytest.approx(0.1, abs=0.02)
    assert offset == pytest.approx(0.02, abs=2e-3)


def test_fit_lag_of_a_joint_that_never_moves_is_nan():
    speed, error = figures.speed_and_error(goal_run('a', lag_s=0.3))
    lag, offset = figures.fit_lag(speed[:, 5], error[:, 5])  # GOAL[5] == 0
    assert math.isnan(lag) and math.isnan(offset)


def test_fit_lag_just_above_the_threshold_uses_the_samples():
    speed = np.array([0.0, figures.MOVING * 1.01, -figures.MOVING * 1.01])
    lag, _ = figures.fit_lag(speed, -0.2 * speed)
    assert lag == pytest.approx(0.2)


def test_fit_lag_exactly_at_the_threshold_is_not_moving():
    speed = np.array([figures.MOVING, -figures.MOVING, 0.0])
    assert math.isnan(figures.fit_lag(speed, speed)[0])


def test_worst_per_joint_is_the_offset():
    worst = figures.worst_per_joint(goal_run('a'), [goal_run('b', offset=0.01),
                                                    goal_run('c', offset=-0.03)])
    assert worst['joint2_to_joint1'] == pytest.approx(0.03)


def test_worst_per_joint_without_others_is_zero():
    assert set(figures.worst_per_joint(goal_run('a'), []).values()) == {0.0}


def test_differences_stack_both_moves():
    samples = figures.differences(goal_run('a'), [goal_run('b', offset=0.01)])
    assert samples.shape[1] == 6
    assert np.allclose(samples, 0.01)


def test_gather_with_both_worlds(tmp_path):
    names = ['G1_sim_1', 'G1_sim_2', 'G1_real_1', 'G1_real_2']
    runs = {'G1_sim_1': goal_run('G1_sim_1', lag_s=0.3),
            'G1_sim_2': goal_run('G1_sim_2', lag_s=0.3),
            'G1_real_1': goal_run('G1_real_1', lag_s=0.2, offset=0.02),
            'G1_real_2': goal_run('G1_real_2', lag_s=0.2, offset=0.025)}
    data = figures.gather(make_folders(tmp_path, names), ['G1', 'G2'], read=reader(runs))
    assert list(data) == ['G1']  # G2 has no runs
    entry = data['G1']
    assert entry['sim_noise']['joint2_to_joint1'] == pytest.approx(0.0, abs=1e-9)
    assert entry['real_noise']['joint2_to_joint1'] == pytest.approx(0.005, abs=1e-6)
    assert entry['gap']['joint2_to_joint1'] > 0.02
    assert entry['gap_samples'].shape[1] == 6


def test_gather_without_real_runs(tmp_path):
    runs = {'G1_sim_1': goal_run('G1_sim_1'), 'G1_sim_2': goal_run('G1_sim_2')}
    data = figures.gather(make_folders(tmp_path, list(runs)), ['G1'], read=reader(runs))
    assert data['G1']['gap'] == {} and data['G1']['gap_samples'] is None
    assert data['G1']['real_noise'] == {}


def test_short_names():
    assert [figures.short(name) for name in JOINTS] == ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
    assert figures.short('gripper') == 'gripper'


def run_main(tmp_path, monkeypatch, runs):
    runs_dir = make_folders(tmp_path, list(runs))
    monkeypatch.setattr(compare, 'read_bag', reader(runs))
    out = tmp_path / 'figures'
    return figures.main(['--runs', runs_dir, '--out', str(out), '--goals', 'G1', 'G2']), out


def test_main_writes_four_figures_with_real_runs(tmp_path, monkeypatch, capsys):
    pytest.importorskip('matplotlib')
    runs = {f'{goal}_{world}_{n}': goal_run(f'{goal}_{world}_{n}',
                                            lag_s=0.3 if world == 'sim' else 0.2,
                                            offset=0.0 if world == 'sim' else 0.01 * n)
            for goal in ('G1', 'G2') for world in ('sim', 'real') for n in (1, 2)}
    code, out = run_main(tmp_path, monkeypatch, runs)
    assert code == 0
    written = sorted(path.name for path in out.iterdir())
    assert written == ['53_difference_histogram.png', '53_error_vs_speed.png',
                       '53_gap_vs_noise.png', '53_overview_heatmap.png']
    for path in out.iterdir():
        assert path.read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'
    printed = capsys.readouterr().out
    assert 'lag Gazebo    J1: 0.3' in printed and 'J6: does not move' in printed


def test_main_without_real_runs_writes_the_gazebo_figures(tmp_path, monkeypatch, capsys):
    pytest.importorskip('matplotlib')
    runs = {f'G1_sim_{n}': goal_run(f'G1_sim_{n}', lag_s=0.3) for n in (1, 2)}
    code, out = run_main(tmp_path, monkeypatch, runs)
    assert code == 0
    written = sorted(path.name for path in out.iterdir())
    assert written == ['53_error_vs_speed.png', '53_gap_vs_noise.png']
    assert 'no real runs' in capsys.readouterr().out


def test_main_without_runs_fails(tmp_path, monkeypatch, capsys):
    code, _ = run_main(tmp_path, monkeypatch, {})
    assert code == 1
    assert 'no goal runs' in capsys.readouterr().err
