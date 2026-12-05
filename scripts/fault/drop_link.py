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
#   #52: fault 3, the laptop's interface to the Jetson down for 5 s while J1 moves, and always
#   up again, also after Ctrl+C. After the runs on the arm of 4 Dec 2026: say which routes are
#   missing when nothing comes back from the Jetson.
"""
Fault 3 of #52: the link between the laptop and the Jetson dropped while the arm moves.

    python3 scripts/fault/drop_link.py INTERFACE

INTERFACE is the laptop's network interface to the Jetson (`ip -br addr` names them). Run it on
the laptop, from /ws, with the mission node on the laptop too. The script runs
`sudo ip link set INTERFACE down`, which needs the iproute2 package and, in a container,
NET_ADMIN:

    docker compose run --rm --cap-add NET_ADMIN dev bash
    sudo apt-get install -y iproute2

The link is down for DOWN_S, then up again, also after Ctrl+C. The supervisor loses the mission
heartbeat and halts the arm (HEARTBEAT_LOST). Nothing reaches the laptop while the link is
down, so the script cannot see the arm stop. When the link is back it prints:

- cut -> supervisor STOPPED, from the stamp of the status. That stamp is on the Jetson's clock:
  it is aligned with this one from the /joint_states stamps received before the cut, so it is
  late by the shortest trip of a message.
- how far the arm went after the cut, and the supervisor's final state.

The time to zero velocity is on the Jetson: run halt_latency.py there (rest_ms). Give the
laptop a fixed address: a new one after the cut and the Jetson is not found again. The script
keeps the routes of INTERFACE from before the cut (none: it is not the link, nothing is sent).
When nothing comes back from the Jetson, it checks them: on 4 Dec 2026 the Wi-Fi joined again
after the cut, NetworkManager could not configure the default route and ssh to the Jetson said
"Network is unreachable" for 12 min, until the connection was brought up by hand. With a route
missing the script says so, and that what the arm did is not known from the laptop.
With everything on one machine no link is cut and the run ends with exit code 2.
See common.py.
"""

import argparse
import subprocess
import sys

from common import FaultRun, launch, uninterrupted
from positronic_interfaces.msg import SafetyStatus
from trial import missing_routes

DOWN_S = 5.0
# The network needs a while to come back after `ip link set up`.
BACK_S = 30.0


def link(interface, state):
    """Set the interface up or down; return the error text, empty when it worked."""
    done = subprocess.run(['sudo', '-n', 'ip', 'link', 'set', interface, state],
                          capture_output=True, text=True)
    return (done.stderr.strip() or f'exit code {done.returncode}') if done.returncode else ''


def routes(interface):
    """Return the IPv4 routes of the interface as `ip -4 route show` gives them, or ''."""
    done = subprocess.run(['ip', '-4', 'route', 'show', 'dev', interface],
                          capture_output=True, text=True)
    return done.stdout if done.returncode == 0 else ''


def run(node: FaultRun, interface: str) -> None:
    """Move J1, drop the link on the way and report what the supervisor did meanwhile."""
    # Up on an interface that is up changes nothing, and fails here if `down` would fail.
    error = link(interface, 'up')
    if error:
        sys.exit(f'cannot set {interface}: {error}')
    before = routes(interface)
    if not before.strip():
        sys.exit(f'no IPv4 route on {interface}: not the link to the Jetson, nothing was sent')
    node.wait_monitoring()
    node.confirm(f'Case: {interface} down for {DOWN_S:.0f} s mid-motion.')
    node.start_move()
    # This clock minus the Jetson's, plus the shortest trip of a message.
    offset = min(sample.at - sample.stamp for sample in node.samples)
    try:
        # Marked before the cut, as in the other scripts: the time includes sudo and ip.
        node.fault(f'ip link set {interface} down')
        error = link(interface, 'down')
        if error:
            sys.exit(f'cannot set {interface} down: {error}')
        node.spin(DOWN_S)
    finally:
        # A second Ctrl+C, a kill or a closed terminal must not stop the link coming back up.
        with uninterrupted():
            error = link(interface, 'up')
        if error:
            sys.exit(f'{interface} is NOT up again ({error}): run sudo ip link set {interface} up')
    node.say(f'{interface} up again')

    seen = len(node.samples)
    # A message that arrived a second into the cut: the link to the Jetson was never down.
    if node.samples[-1].at >= node.fault_at + 1.0:
        node.say(f'/joint_states kept coming: {interface} is not the link to the Jetson')
        node.halt_now()
    elif not node.spin_until(lambda: len(node.samples) > seen
                             and node.mode_is(SafetyStatus.MODE_STOPPED), BACK_S):
        missing = missing_routes(before, routes(interface))
        if missing:
            # The stop service cannot be reached either: the supervisor on the Jetson is alone.
            node.say(f'{interface} came back without its routes {", ".join(missing)}: the laptop '
                     'cannot reach the Jetson, so what the arm did is not known from here. Watch '
                     'the arm, use the plug if it moves. On the host: nmcli device connect '
                     f'{interface}, then look at the supervisor on the Jetson')
            node.failed = True
            node.end('not known: the laptop has no route to the Jetson')
            return
        node.say(f'nothing from the Jetson, or no halt, {BACK_S:.0f} s after the link came back')
        node.halt_now()
    elif node.status is not None:
        stamp = node.status.stamp.sec + node.status.stamp.nanosec * 1e-9
        node.say(f'cut -> supervisor STOPPED: {node.since_fault(stamp + offset)} ms')
        node.check_halt(SafetyStatus.REASON_HEARTBEAT_LOST)
    node.end()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('interface')
    chosen = parser.parse_args().interface
    launch('drop_link', lambda node: run(node, chosen))
