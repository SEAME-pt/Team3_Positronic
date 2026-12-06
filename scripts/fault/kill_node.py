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
Faults 2 and 5 of #52, and the driver of #236: a node killed (kill -9) while the arm moves.

    python3 scripts/fault/kill_node.py NODE

Run it where NODE runs, from /ws, in the same container: it needs the node's pid. On the
Jetson, with supervised.launch.py running in `make nano-shell`: `make nano-sync` from the
laptop, then `docker exec -it positronic-arm bash` there. Start it BEFORE activating the
supervisor: a ros2 process starting on the Jetson can halt the arm by itself. See common.py.

mission_node       (laptop) Its heartbeat stops and the supervisor halts the arm
                   (HEARTBEAT_LOST).
move_group         (laptop) The move is this script's own goal to arm_controller, not one
                   move_group sent: the case shows that nothing reacts when move_group dies,
                   and that a goal already in the controller goes on (an action server does
                   not cancel a goal when its client dies). The script prints the arm's speed
                   STOP_AFTER_S after the kill, then calls the stop service. The time printed
                   is from that stop to zero velocity. An arm that did not go on fails the
                   case.
safety_supervisor  (Jetson) The driver gets no heartbeat for supervisor_timeout_ms (500),
                   halts the arm and latches fault 4 (#136). Its controllers go down with it,
                   so /joint_states stops: the time printed is to the driver's fault line and
                   to the last /joint_states, not to zero velocity.
ros2_control_node  (Jetson) The driver (#236). Nothing is left to send a stop. The supervisor
                   halts on FAULT_DATA_LOST, but its requests go to a controller manager that
                   is gone, so the hardware never confirms the halt: the case expects that.
                   The arm goes on to the target of the last send_angles, about 1.4 deg ahead
                   of J1 at 5 deg/s, and stops short of it. /joint_states stops with the
                   driver: where the arm ended is read with pymycobot after the run.

At the end the script says how to bring the node back.
"""

import argparse
import os
import signal

from common import FaultRun, launch, MOVING_DEG_S, pid_of
from positronic_interfaces.msg import SafetyStatus
from trial import fastest_deg_s

STOP_AFTER_S = 1.0
BACK = {
    'mission_node': 'start mission.launch.py again and activate the mission node, before the '
                    'supervisor',
    'move_group': 'start move_group.launch.py again',
    'safety_supervisor': 'start the supervisor again and activate it',
    'ros2_control_node': 'stop supervised.launch.py (Ctrl+C: its supervisor still runs), start '
                         'it again and activate the supervisor',
}
# What the supervisor must halt for. A killed supervisor halts nothing: the driver does.
REASON = {'mission_node': SafetyStatus.REASON_HEARTBEAT_LOST,
          'move_group': SafetyStatus.REASON_STOP_SERVICE,
          'ros2_control_node': SafetyStatus.REASON_FAULT_DATA_LOST}


def run(node: FaultRun, name: str) -> None:
    """Move J1, kill `name` on the way and report how the arm stopped."""
    node.wait_monitoring()
    plug = (' Nothing in software stops the arm after the kill: one person at the plug, one '
            'ready to hold the arm when the plug is pulled, hands off while it moves.'
            if name == 'ros2_control_node' else '')
    node.confirm(f'Case: {name} killed mid-motion.{plug}')
    # Looked up last: the node may have been started again while the script waited.
    pid = pid_of(name)
    node.say(f'{name} is pid {pid}')
    node.start_move(STOP_AFTER_S if name == 'move_group' else 0.0)
    node.fault(f'kill -9 {name}')
    os.kill(pid, signal.SIGKILL)
    if name == 'ros2_control_node':
        # The goal died with arm_controller: a cancel at the end would wait WAIT_S for no
        # answer. The warning comes now.
        node.sending = None
        node.driver_killed = True
        node.say('nothing in software can stop the arm now: if it still moves after a second, '
                 'hold it and pull the plug')
    if name == 'move_group':
        node.spin(STOP_AFTER_S)
        speed = fastest_deg_s(node.samples[-1].velocities)
        went_on = 'nothing stopped it' if speed >= MOVING_DEG_S else 'it did NOT go on'
        node.say(f'{STOP_AFTER_S:.0f} s after the kill the arm moves at {speed:.1f} deg/s: '
                 f'{went_on}')
        # The case is that the arm goes on: one that stopped by itself is no pass.
        node.failed = speed < MOVING_DEG_S
        node.call_stop()
    if name == 'safety_supervisor':
        # A supervisor that was killed cannot say its final state.
        node.report(final='killed by this script')
    else:
        node.report(REASON[name])
    node.say(f'{name} was killed. To come back: {BACK[name]}.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('node', choices=list(BACK))
    killed = parser.parse_args().node
    launch(f'kill_{killed}', lambda node: run(node, killed))
