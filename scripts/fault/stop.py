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

"""
Fault 1 of #52: the stop command while the arm moves.

    python3 scripts/fault/stop.py

Run it on the laptop, from /ws, with supervised.launch.py on the Jetson and the mission node
active. It calls /safety_supervisor/stop with J1 on its way and prints the time from the call
to zero velocity and the supervisor's final state. See common.py.
"""

from common import FaultRun, launch
from positronic_interfaces.msg import SafetyStatus


def run(node: FaultRun) -> None:
    """Move J1, call the stop service on the way and report how the arm stopped."""
    node.wait_monitoring()
    node.confirm('Case: stop command mid-motion.')
    node.start_move()
    node.call_stop()
    node.report(SafetyStatus.REASON_STOP_SERVICE)


if __name__ == '__main__':
    launch('stop', run)
