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

"""Run the four ros2 commands of #259 five times each, one CSV row per trial."""

# On one machine (the Jetson container, or `make shell` on a laptop), with the supervisor active:
#
#     python3 run_commands.py | tee bags/259_<machine>.csv
#
# It waits for Enter, then runs each command, waits PAUSE_S, and goes on. A row is printed as
# soon as its command ends, so a Ctrl+C keeps the rows already run. Columns:
#
#   machine    the host name
#   trial      1 to 20, in the order run
#   command    the command, as typed
#   start_s    when the command started, epoch seconds on this machine's clock
#   end_s      when it ended
#   exit_code  the command's exit code, or 'timeout' when it ran longer than TIMEOUT_S
#
# halts_and_gaps.py reads these rows next to the bag of record_session.py. The command's own
# output is not printed: only when it ran matters.

import csv
import os
import socket
import subprocess
import sys
import tempfile
import time

# --no-daemon: every trial starts a DDS participant of its own. Through a running ros2 daemon,
# `ros2 node list` starts none. The last one is the session recorder of every arm session,
# stopped by the SIGINT of `timeout`: it closes its bag and exits 0, in run_one's folder.
# Every command gets no input: `timeout` runs it in the background, and there `ros2 bag record`
# stops as soon as it sets up its keyboard controls on a terminal.
COMMANDS = (
    ('ros2', 'topic', 'echo', '/joint_states', '--once', '--no-daemon'),
    ('ros2', 'lifecycle', 'get', '/safety_supervisor', '--no-daemon'),
    ('ros2', 'node', 'list', '--no-daemon'),
    ('timeout', '--preserve-status', '-s', 'INT', '10', 'ros2', 'run', 'positronic_bringup',
     'record_session.py', '--issue', '259', '--who', 'run_commands', '--what', 'trial'),
)
ROUNDS = 5
# After each command, before the next. Its first halts_and_gaps.AFTER_S belong to the command,
# the rest is the comparison without a command.
PAUSE_S = 10.0
# A command still running after this is killed and its row says 'timeout'.
TIMEOUT_S = 30.0
COLUMNS = ('machine', 'trial', 'command', 'start_s', 'end_s', 'exit_code')


def trials():
    """Return the commands in the order run: every command once per round."""
    return [command for _ in range(ROUNDS) for command in COMMANDS]


def run_one(command, run=subprocess.run, clock=time.time):
    """Run `command` in a folder deleted after it, return (start_s, end_s, code or 'timeout')."""
    with tempfile.TemporaryDirectory() as folder:
        start = clock()
        try:
            code = run(command, cwd=folder, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=TIMEOUT_S).returncode
        except subprocess.TimeoutExpired:
            code = 'timeout'
        return start, clock(), code


def row(machine, trial, command, start, end, code):
    """Return the CSV row of one trial, times with microseconds."""
    return [machine, trial, ' '.join(command), f'{start:.6f}', f'{end:.6f}', code]


def main(run=subprocess.run, clock=time.time, sleep=time.sleep, ask=input, out=sys.stdout,
         env=os.environ):
    """Wait for Enter, then run every trial and print its row."""
    # On stderr: stdout is the CSV, often piped into a file.
    if env.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp':
        print('run_commands: RMW_IMPLEMENTATION is not rmw_cyclonedds_cpp, run in make shell',
              file=sys.stderr)
        return 2
    print('Supervisor active, arm at rest, bench clear, a hand on the plug? Enter to start.',
          file=sys.stderr)
    ask()
    writer = csv.writer(out)
    writer.writerow(COLUMNS)
    machine = socket.gethostname()
    for trial, command in enumerate(trials(), start=1):
        writer.writerow(row(machine, trial, command, *run_one(command, run, clock)))
        out.flush()
        sleep(PAUSE_S)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
