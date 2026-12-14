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
#   #259: does a ros2 command started next to an active supervisor still halt the arm on
#   CycloneDDS? Write the smallest tooling for the arm session: a runner that runs
#   `ros2 topic echo /joint_states --once`, `ros2 lifecycle get /safety_supervisor` and
#   `ros2 node list` five times each on one machine, with a pause and a timestamp per trial,
#   and an analysis that reads the bag of record_session.py and prints the halts and the
#   largest /dynamic_joint_states gap of each trial. Unit tests without ROS or the arm: the
#   normal case, the failure paths and the edges, no timing-dependent asserts.
#   After review: --no-daemon on each command, the session recorder as a fourth command, only
#   on CycloneDDS, and only trials that exited 0 inside the bag count.
"""Tests for run_commands.py, no ROS needed (python3 -m pytest on this folder)."""

import csv
import io
import os
import subprocess

import pytest
import run_commands as rc

CYCLONE = {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}


class Done:
    """What subprocess.run returns, reduced to the exit code."""

    def __init__(self, returncode):
        self.returncode = returncode


def ticking(*times):
    """Return a clock that gives `times` in turn."""
    values = iter(times)
    return lambda: next(values)


def test_every_command_five_times_in_rounds():
    order = rc.trials()
    assert len(order) == rc.ROUNDS * len(rc.COMMANDS) == 20
    assert order[:len(rc.COMMANDS)] == list(rc.COMMANDS)
    assert all(order.count(command) == rc.ROUNDS for command in rc.COMMANDS)
    assert all('--no-daemon' in command for command in rc.COMMANDS[:3])


def test_run_one_returns_the_times_and_the_exit_code():
    calls = []

    def run(command, **kwargs):
        calls.append((command, kwargs['timeout'], os.path.isdir(kwargs['cwd']),
                      kwargs['stdin'] is subprocess.DEVNULL))
        return Done(0)

    assert rc.run_one(('ros2', 'node', 'list'), run, ticking(100.0, 102.5)) == (100.0, 102.5, 0)
    assert calls == [(('ros2', 'node', 'list'), rc.TIMEOUT_S, True, True)]


def test_run_one_deletes_the_folder_the_command_ran_in():
    folders = []

    def run(command, **kwargs):
        folders.append(kwargs['cwd'])
        open(os.path.join(kwargs['cwd'], 'bag.mcap'), 'w').close()
        return Done(0)

    rc.run_one(('ros2', 'bag', 'record'), run, ticking(1.0, 2.0))
    assert len(folders) == 1 and not os.path.exists(folders[0])


def test_a_failed_command_keeps_its_exit_code():
    assert rc.run_one(('false',), lambda command, **_: Done(1), ticking(1.0, 2.0))[2] == 1


def test_a_command_past_the_timeout_says_timeout():
    def run(command, **kwargs):
        raise subprocess.TimeoutExpired(command, kwargs['timeout'])

    assert rc.run_one(('ros2', 'topic', 'echo'), run, ticking(5.0, 35.0)) == (5.0, 35.0,
                                                                              'timeout')


def test_row_joins_the_command_and_keeps_microseconds():
    row = rc.row('nano', 3, ('ros2', 'node', 'list'), 1765650000.1234567, 1765650002.0, 0)
    assert row == ['nano', 3, 'ros2 node list', '1765650000.123457', '1765650002.000000', 0]


def test_main_waits_for_enter_then_prints_a_header_and_a_row_per_trial():
    out, slept, asked = io.StringIO(), [], []
    clock = iter(float(second) for second in range(100))
    code = rc.main(run=lambda command, **_: Done(0), clock=lambda: next(clock),
                   sleep=slept.append, ask=lambda: asked.append(True), out=out, env=CYCLONE)
    rows = list(csv.reader(io.StringIO(out.getvalue())))
    count = len(rc.trials())
    assert code == 0 and asked == [True]
    assert rows[0] == list(rc.COLUMNS)
    assert len(rows) == 1 + count
    assert [row[1] for row in rows[1:]] == [str(trial) for trial in range(1, count + 1)]
    assert rows[1][2:] == ['ros2 topic echo /joint_states --once --no-daemon', '0.000000',
                           '1.000000', '0']
    assert slept == [rc.PAUSE_S] * count


@pytest.mark.parametrize('env', [{}, {'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}])
def test_main_refuses_any_rmw_but_cyclonedds(env, capsys):
    ran, asked = [], []
    code = rc.main(run=lambda command, **_: ran.append(command), ask=lambda: asked.append(True),
                   out=io.StringIO(), env=env)
    assert code == 2 and ran == [] and asked == []
    assert 'rmw_cyclonedds_cpp' in capsys.readouterr().err


def test_main_runs_nothing_when_enter_is_interrupted():
    ran = []

    def interrupted():
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        rc.main(run=lambda command, **_: ran.append(command), ask=interrupted,
                out=io.StringIO(), env=CYCLONE)
    assert ran == []
