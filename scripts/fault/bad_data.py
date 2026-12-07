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
# Reviewed, and some parts updated by hand.
# Prompt:
#   #52: fault 4, bad data on /forward_position_controller/commands while the script moves J1:
#   one command past J1's upper limit, which the driver must refuse, or NaN, which the
#   controller must drop. Give the arm back to arm_controller at the end.
"""
Fault 4 of #52: bad data on the command topic while the arm moves.

    python3 scripts/fault/bad_data.py limit     J1 PAST_LIMIT_DEG past its upper limit
    python3 scripts/fault/bad_data.py nan       J1 = NaN

Run it on the laptop, from /ws, with supervised.launch.py (the real arm or backend:=fake: the
Gazebo plugin has no limit check). See common.py.

The command topic is /forward_position_controller/commands: the script loads that controller,
swaps it with arm_controller and moves J1 with small steps at RATE_HZ. Then:

limit  one command with J1 past its upper limit. The driver refuses it and halts the arm (#34);
       its controllers go down with it, so /joint_states stops: the script prints the time
       from the bad command to the driver's "Command refused" line and to the last
       /joint_states, not to zero velocity. Without that line within REFUSE_S the script
       stops the arm itself and the case fails.
nan    J1 = NaN for HOLD_S. It never reaches the driver: forward_position_controller drops
       every message with a value that is not finite (its WARN "Non-finite value received.
       Dropping message"), so the arm holds the last good command and nothing halts. The script
       prints the time to that WARN line and where J1 ends: held is between where it was at the
       NaN and the last good command (a servo stops short of its target). The case passes when
       the NaN was dropped, J1 held and the supervisor is still MONITORING.

At the end, whatever ended the run, the script gives the arm back to arm_controller when the
supervisor is still MONITORING (otherwise its resume does), and unloads
forward_position_controller, so the controllers are left as the launch started them.
"""

import argparse
import math
import sys
import time

from common import FaultRun, launch, SETTLE_S, uninterrupted, WAIT_S
from controller_manager_msgs.srv import (
    ConfigureController, ListControllers, LoadController, SwitchController, UnloadController)
from positronic_interfaces.msg import SafetyStatus
from std_msgs.msg import Float64MultiArray
from trial import held, JOINTS, MOVE_DEG, MOVE_S, MOVE_SPEED_DEG_S, refused

ARM = 'arm_controller'
FORWARD = 'forward_position_controller'
RATE_HZ = 30.0
PAST_LIMIT_DEG = 5.0
# The NaN is sent this long, at RATE_HZ: the arm must hold through all of it.
HOLD_S = 1.0
# The driver's "Command refused" came 9 to 38 ms after the bad command on 3 and 4 Dec 2026,
# from the Jetson over Wi-Fi. Without it by then, the arm goes for the bad target.
REFUSE_S = 0.5


def call(node, service, name, request):
    """Call /controller_manager/<name> and return its answer, or exit."""
    client = node.create_client(service, f'/controller_manager/{name}')
    if not client.wait_for_service(timeout_sec=WAIT_S):
        sys.exit(f'{client.srv_name} is not there')
    answer = node.result_of(client.call_async(request))
    if answer is None:
        sys.exit(f'{client.srv_name} did not answer')
    return answer


def controller_states(node):
    """Return {controller name: state} from the controller manager, or exit."""
    listed = call(node, ListControllers, 'list_controllers', ListControllers.Request())
    return {controller.name: controller.state for controller in listed.controller}


def load_forward(node):
    """Load and configure FORWARD, which the launch does not spawn, unless it already is."""
    states = controller_states(node)
    if FORWARD not in states:
        if not call(node, LoadController, 'load_controller',
                    LoadController.Request(name=FORWARD)).ok:
            sys.exit(f'cannot load {FORWARD}')
    if states.get(FORWARD, 'unconfigured') == 'unconfigured':
        if not call(node, ConfigureController, 'configure_controller',
                    ConfigureController.Request(name=FORWARD)).ok:
            sys.exit(f'cannot configure {FORWARD}')


def swap(node, on, off):
    """Activate controller `on` in the place of `off`, or exit."""
    request = SwitchController.Request(
        activate_controllers=[on], deactivate_controllers=[off],
        strictness=SwitchController.Request.STRICT)
    if not call(node, SwitchController, 'switch_controller', request).ok:
        sys.exit(f'cannot put {on} in the place of {off}')
    node.say(f'{on} active in the place of {off}')


def restore(node):
    """Give the arm back to ARM and unload FORWARD, as far as they are not already."""
    try:
        states = controller_states(node)
        # Still MONITORING: no bad command went out, or the NaN was dropped. Otherwise the
        # halt deactivated FORWARD and the resume brings ARM back.
        if states.get(FORWARD) == 'active' and node.monitoring():
            swap(node, ARM, FORWARD)
        if FORWARD in states:
            unloaded = call(node, UnloadController, 'unload_controller',
                            UnloadController.Request(name=FORWARD)).ok
            node.say(f'{FORWARD} unloaded' if unloaded else f'cannot unload {FORWARD}')
    except SystemExit as error:
        # Said here, so the first error, the one that ended the run, is not hidden.
        node.say(f'{error}: put {ARM} back and unload {FORWARD} by hand')


def step_then_bad(node, commands, bad, text):
    """
    Move J1 by small steps until the fault is due, then publish the bad command.

    The NaN is published for HOLD_S, a position past the limit once. Return J1's last good
    command, rad.
    """
    if not node.spin_until(lambda: commands.get_subscription_count() > 0, WAIT_S):
        sys.exit(f'{FORWARD} does not listen: nothing was sent')
    # The first command goes to the driver as it is, at its own speed: the pose must be now.
    node.check_move()
    # Every message moves all six joints: the pose as it is, with J1 one step further.
    command = list(node.samples[-1].positions)
    step = math.radians(MOVE_SPEED_DEG_S) / RATE_HZ
    begin = time.time()
    node.say(f'J1 moving by steps of {math.degrees(step):.2f} deg at {RATE_HZ:.0f} Hz')
    while not node.fault_due(begin):
        if time.time() - begin >= MOVE_S:
            sys.exit(f'J1 is not moving after {MOVE_DEG:.0f} deg of steps: no bad command sent')
        command[0] += step
        commands.publish(Float64MultiArray(data=command))
        node.spin(1.0 / RATE_HZ)
    last_good = command[0]
    command[0] = bad
    node.fault(f'{text} published')
    end = time.time() + (HOLD_S if math.isnan(bad) else 0.0)
    while True:
        commands.publish(Float64MultiArray(data=command))
        if time.time() >= end:
            return last_good
        node.spin(1.0 / RATE_HZ)


def report_nan(node, last_good):
    """Wait for the arm to settle; say whether the NaN was dropped, J1 held, nothing halted."""
    node.spin(SETTLE_S)
    # The controller's WARN when it drops a message, for this NaN only.
    dropped = [at for at, _, name, text in node.lines
               if at >= node.fault_at and name == FORWARD and 'Non-finite' in text]
    if dropped:
        node.say(f'NaN -> dropped by {FORWARD}: {node.since_fault(dropped[0])} ms')
    else:
        node.say(f'NO "Non-finite value" WARN from {FORWARD}: the NaN was not dropped there')
    last = node.samples[-1]
    end = math.degrees(last.positions[0] - last_good)
    at_fault = math.degrees(node.before().positions[0] - last_good)
    node.say(f'J1 ends {end:+.2f} deg from the last good command, it was {at_fault:+.2f} deg '
             'at the NaN')
    # A pose from before the NaN says nothing about how the arm took it.
    fresh = last.at > node.fault_at
    if not fresh:
        node.say('no /joint_states after the NaN: where J1 ended is not known')
    node.failed = not (dropped and fresh and held(end, at_fault) and node.monitoring())
    node.say('RESULT: NOT HELD' if node.failed else 'RESULT: held')
    node.end()


def check_refused(node):
    """Fail the case without the driver's "Command refused": something else halted the arm."""
    if not refused(node.lines, node.fault_at):
        node.say('NO "Command refused" line from the driver after the bad command: '
                 'RESULT: FAILED')
        node.failed = True


def run(node: FaultRun, kind: str) -> None:
    """Move J1 by small steps, publish the bad command and report what became of it."""
    commands = node.create_publisher(Float64MultiArray, f'/{FORWARD}/commands', 10)
    node.wait_monitoring()
    upper = node.limits[JOINTS[0]][1]
    if kind == 'nan':
        bad, text = math.nan, 'J1 = NaN'
    else:
        bad = upper + math.radians(PAST_LIMIT_DEG)
        text = f'J1 = {math.degrees(bad):+.1f} deg (upper limit {math.degrees(upper):+.1f} deg)'
    node.confirm(f'Case: bad data mid-motion, {text}.')
    try:
        load_forward(node)
        swap(node, FORWARD, ARM)
        last_good = step_then_bad(node, commands, bad, text)
        if kind == 'nan':
            report_nan(node, last_good)
        else:
            # Without a refusal the arm goes for the bad target: stop it now, not after WAIT_S.
            if not node.spin_until(lambda: refused(node.lines, node.fault_at), REFUSE_S):
                node.halt_now()
            # The driver halts itself, so the supervisor stops for the data it lost.
            node.report(SafetyStatus.REASON_FAULT_DATA_LOST)
            check_refused(node)
    finally:
        with uninterrupted():
            restore(node)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('kind', choices=['limit', 'nan'])
    chosen = parser.parse_args().kind
    launch(f'bad_data_{chosen}', lambda node: run(node, chosen))
