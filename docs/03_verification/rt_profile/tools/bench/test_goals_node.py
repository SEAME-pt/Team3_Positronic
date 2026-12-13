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
#   Write a pytest suite for goals_node.py (#293) against a fake arm_controller action server
#   run in its own process, on a domain of its own and on localhost only. The fake server
#   succeeds, aborts the second goal, rejects, or keeps the goal running until it is canceled
#   while it publishes feedback at 1 kHz (or refuses the cancel), and writes each goal and
#   cancel it sees to a file.
#   Cover: every goal succeeds and the exit code is 0; an aborted goal stops the loop with exit 1
#   and no goal after it; a rejected goal exits 1; a goal still running at the timeout is
#   canceled, the server's answer is in the log, and it exits 1; Ctrl+C (SIGINT) while a goal
#   runs cancels it and exits 130; SIGTERM between two goals sends no further goal and exits
#   130; a cancel the server refuses is logged as refused, not accepted; Ctrl+C while it waits
#   for a server that never comes exits 130 within a second. Run it in the dev container:
#   python3 -m pytest -q docs/03_verification/rt_profile/tools/bench

"""Tests for goals_node.py (#293) against a fake arm_controller, in another process."""

import itertools
import os
import signal
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
GOALS_NODE = os.path.join(HERE, 'goals_node.py')
T2 = os.path.join(HERE, '..', '..', '..', 'jtc_on_the_arm', 'trajectories', 'T2.yaml')
# Generous: the fake server and goals_node each start rclpy and discover each other.
START_TIMEOUT = 20.0
# Domains 30 to 99, never 17 (the arm's), inside the 0 to 101 ROS 2 gives as safe on Linux. The
# start depends on the pid, eight apart for the eight tests, so two runs don't meet.
DOMAINS = itertools.count(30 + os.getpid() % 8 * 8)


def serve(mode, events_path):
    """Run the fake /arm_controller/follow_joint_trajectory server until killed."""
    import threading

    from control_msgs.action import FollowJointTrajectory
    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor

    lock = threading.Lock()
    count = [0]

    def event(line):
        with lock, open(events_path, 'a', buffering=1) as events:
            events.write(line + '\n')

    def on_goal(_request):
        if mode == 'reject':
            event('rejected')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_cancel(_handle):
        event('cancel')
        return CancelResponse.REJECT if mode == 'refuse-cancel' else CancelResponse.ACCEPT

    def execute(handle):
        with lock:
            count[0] += 1
            n = count[0]
        event(f'goal {n}')
        if mode in ('hang', 'refuse-cancel'):
            # Feedback as fast as it goes: a Ctrl+C then lands while rclpy takes a message.
            feedback = FollowJointTrajectory.Feedback()
            while not handle.is_cancel_requested:
                handle.publish_feedback(feedback)
                time.sleep(0.001)
            handle.canceled()
            event(f'canceled {n}')
        elif mode == 'abort-2' and n == 2:
            handle.abort()
            event(f'aborted {n}')
        else:
            time.sleep(0.1)
            handle.succeed()
            event(f'succeeded {n}')
        return FollowJointTrajectory.Result()

    rclpy.init()
    node = rclpy.create_node('fake_arm_controller')
    ActionServer(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
                 execute_callback=execute, goal_callback=on_goal, cancel_callback=on_cancel,
                 callback_group=ReentrantCallbackGroup())
    event('ready')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()


@pytest.fixture
def ros_env():
    """Return an environment on a domain no other test uses, discovery on localhost only."""
    # A domain per test: a killed fake server stays discoverable for a while on its domain.
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(next(DOMAINS))
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['POSITRONIC_DDS_INTERFACE'] = 'lo'
    return env


def events(path):
    """Return the lines the fake server wrote so far."""
    if not os.path.exists(path):
        return []
    with open(path) as handle:
        return handle.read().split('\n')[:-1]


def wait_for(path, line, timeout=START_TIMEOUT):
    """Wait until the fake server wrote this line; fail the test after the timeout."""
    end = time.monotonic() + timeout
    while line not in events(path):
        assert time.monotonic() < end, f'no "{line}" from the fake server: {events(path)}'
        time.sleep(0.05)


@pytest.fixture
def server(tmp_path, ros_env):
    """Start the fake server in the mode given to the returned function, stop it at the end."""
    processes = []

    def start(mode):
        path = str(tmp_path / 'events.txt')
        process = subprocess.Popen([sys.executable, __file__, mode, path], env=ros_env)
        processes.append(process)
        wait_for(path, 'ready')
        return path

    yield start
    for process in processes:
        process.kill()
        process.wait()


@pytest.fixture
def goals_node(tmp_path, ros_env):
    """Start goals_node.py on T2 with the given arguments, kill it at the end if it still runs."""
    processes = []

    def start(*extra):
        log = str(tmp_path / 'goals.txt')
        command = [sys.executable, GOALS_NODE, '--trajectory', T2, '--log', log, *extra]
        processes.append(subprocess.Popen(command, env=ros_env))
        return processes[-1], log

    yield start
    for process in processes:
        process.kill()
        process.wait()


def log_lines(path):
    """Return the lines of the goals_node log."""
    with open(path) as handle:
        return handle.read().split('\n')[:-1]


def statuses(path):
    """Return (goal number, status) for each result line of the log."""
    return [(int(line.split()[1]), line.split()[3])
            for line in log_lines(path) if line.startswith('result ')]


def test_every_goal_succeeds_and_exits_0(server, goals_node):
    """Check three goals that succeed are all sent and logged, exit code 0."""
    path = server('succeed')
    process, log = goals_node('--period', '0.5', '--duration', '1.5')
    assert process.wait(timeout=START_TIMEOUT + 10) == 0
    assert statuses(log) == [(1, 'succeeded'), (2, 'succeeded'), (3, 'succeeded')]
    assert log_lines(log)[-1] == 'goals_node end goals 3'
    assert [line for line in events(path) if line.startswith('goal ')] == [
        'goal 1', 'goal 2', 'goal 3']


def test_an_aborted_goal_stops_the_loop(server, goals_node):
    """Check the goal after an aborted one is never sent, exit code 1."""
    path = server('abort-2')
    process, log = goals_node('--period', '0.5', '--duration', '2.0')
    assert process.wait(timeout=START_TIMEOUT + 10) == 1
    assert statuses(log) == [(1, 'succeeded'), (2, 'aborted')]
    assert log_lines(log)[-1] == 'goals_node end goals 2'
    time.sleep(1.0)  # two periods: a third goal would have reached the server by now
    assert 'goal 3' not in events(path)


def test_a_rejected_goal_stops_the_loop(server, goals_node):
    """Check a rejected goal stops the loop at goal 1, exit code 1."""
    path = server('reject')
    process, log = goals_node('--period', '0.5', '--duration', '2.0')
    assert process.wait(timeout=START_TIMEOUT + 10) == 1
    assert statuses(log) == [(1, 'rejected')]
    assert events(path).count('rejected') == 1


def test_a_goal_still_running_at_the_timeout_is_canceled(server, goals_node):
    """Check the goal is canceled when no result comes within --timeout, exit code 1."""
    path = server('hang')
    process, log = goals_node('--period', '0.5', '--duration', '2.0', '--timeout', '1.0')
    assert process.wait(timeout=START_TIMEOUT + 10) == 1
    assert statuses(log) == [(1, 'timeout')]
    assert any(line.startswith('cancel 1 accepted ') for line in log_lines(log))
    wait_for(path, 'canceled 1', timeout=5.0)
    assert 'goal 2' not in events(path)


def test_ctrl_c_cancels_the_running_goal(server, goals_node):
    """Check SIGINT while a goal runs cancels it before exiting with code 130."""
    path = server('hang')
    process, log = goals_node('--period', '0.5', '--duration', '2.0')
    wait_for(path, 'goal 1')
    process.send_signal(signal.SIGINT)
    assert process.wait(timeout=15) == 130
    lines = log_lines(log)
    assert lines[-3].startswith('cancel 1 accepted ')
    assert lines[-2:] == ['goals_node interrupted at goal 1', 'goals_node end goals 1']
    wait_for(path, 'canceled 1', timeout=5.0)


def test_sigterm_between_goals_sends_no_further_goal(server, goals_node):
    """Check SIGTERM after goal 1 ended stops the loop before goal 2, exit code 130."""
    path = server('succeed')
    process, log = goals_node('--period', '3.0', '--duration', '9.0')
    # The client's own result line, not the server's: the signal must land after send() returned.
    end = time.monotonic() + START_TIMEOUT
    while not os.path.exists(log) or (1, 'succeeded') not in statuses(log):
        assert time.monotonic() < end, 'goal 1 never succeeded'
        time.sleep(0.05)
    process.send_signal(signal.SIGTERM)
    assert process.wait(timeout=15) == 130
    assert statuses(log) == [(1, 'succeeded')]
    assert log_lines(log)[-2:] == ['goals_node interrupted at goal 1', 'goals_node end goals 1']
    time.sleep(3.0)  # one period: goal 2 would have reached the server by now
    assert 'goal 2' not in events(path)


def test_a_refused_cancel_is_logged_as_refused(server, goals_node):
    """Check a cancel the server refuses is logged as refused, the goal may still run."""
    server('refuse-cancel')
    process, log = goals_node('--period', '0.5', '--duration', '2.0', '--timeout', '1.0')
    assert process.wait(timeout=START_TIMEOUT + 10) == 1
    assert statuses(log) == [(1, 'timeout')]
    cancel = [line for line in log_lines(log) if line.startswith('cancel 1 ')]
    assert len(cancel) == 1 and 'refused' in cancel[0] and 'may still run' in cancel[0]


def test_ctrl_c_while_waiting_for_the_server_exits_at_once(goals_node):
    """Check SIGINT before any server shows up exits 130 in under a second, no goal sent."""
    process, log = goals_node('--period', '0.5', '--duration', '2.0')
    time.sleep(2.0)  # rclpy started and waiting for the server
    assert process.poll() is None
    start = time.monotonic()
    process.send_signal(signal.SIGINT)
    assert process.wait(timeout=5) == 130
    assert time.monotonic() - start < 1.0  # was up to 15 s, the end of wait_for_server
    assert not os.path.exists(log)


if __name__ == '__main__':
    serve(sys.argv[1], sys.argv[2])
