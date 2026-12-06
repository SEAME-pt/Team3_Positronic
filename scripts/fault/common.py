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
#   #52: what every fault script shares: a node that waits for the supervisor and for Enter,
#   moves J1 20 deg at 5 deg/s, injects the fault from inside, times the halt from /joint_states
#   and /rosout, stops the arm itself when the fault did not, and logs every line with its time.
"""
What the fault scripts of #52 share: the move, the instant of the fault, how the arm stopped.

Every script is one node that starts before the move and stays alive until the end: the fault
is injected from inside it, because a ros2 process starting next to the supervisor can halt the
arm by itself. Start the script first, then activate the supervisor: the script waits for it.

Times are arrival times on the machine the script runs on, so they include the network when
the script runs on the laptop. Run the scripts from /ws, in a terminal (the move waits for
Enter): every line they say goes to the terminal and to log/fault_<case>_<date>.log with its
time. Exit code 0 when the case passed, 1 when the run ended early, 2 when the case failed (the
script had to stop the arm itself, the supervisor halted for another reason, the hardware did
not confirm the halt or did when the driver was killed, or the NaN was not held): a series of
runs must not go on after a 1 or a 2.

"Zero velocity" is the velocity of /joint_states, which the driver filters: at 5 deg/s the
filter adds about 30 to 200 ms to the time the arm really took to stop. The arithmetic is in
trial.py, unit-tested without ROS.
"""

import contextlib
import datetime
import math
import os
import signal
import sys
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from positronic_interfaces.msg import SafetyStatus
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from trial import (arm_values, fastest_deg_s, halt_problems, JOINTS, limits_from_urdf, MOVE_DEG,
                   move_fits, MOVE_S, MOVE_SPEED_DEG_S, out_and_back, outcome, pids_named,
                   Sample, SILENT_S, travel_deg)

ACTION = '/arm_controller/follow_joint_trajectory'
STOP = '/safety_supervisor/stop'
# The fault comes this long into the move, once J1 is faster than MOVING_DEG_S.
FAULT_AFTER_S = 1.5
MOVING_DEG_S = 2.0
WAIT_S = 5.0
# After the stop, before the travel is read: the arm settles.
SETTLE_S = 1.0
ENDED = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
# The goal had ended before the cancel came: nothing is left to cancel.
GONE = (CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID, CancelGoal.Response.ERROR_GOAL_TERMINATED)
# Ctrl+C, a kill and a closed terminal: each ends the run early.
SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


def names(prefix):
    """Return {value: name} of the constants of SafetyStatus whose name starts with `prefix`."""
    return {getattr(SafetyStatus, name): name[len(prefix):] for name in dir(SafetyStatus)
            if name.startswith(prefix)}


MODES, REASONS = names('MODE_'), names('REASON_')


@contextlib.contextmanager
def uninterrupted():
    """
    Ignore SIGNALS while a cleanup runs: the goal cancelled, the controllers put back.

    A second Ctrl+C, a kill after the terminal was closed: without this they end the cleanup
    half way and the arm goes on with its move. A cleanup ends by itself, on its timeouts.
    """
    for number in SIGNALS:
        signal.signal(number, signal.SIG_IGN)
    try:
        yield
    finally:
        for number in SIGNALS:
            signal.signal(number, signal.default_int_handler)


def pid_of(name):
    """Return the pid of the one process called `name` here, which this script may signal."""
    found = pids_named(name)
    if len(found) != 1:
        sys.exit(f'{len(found)} processes called {name} here: run this where {name} runs')
    try:
        # Signal 0 sends nothing: it only asks whether a kill would be allowed.
        os.kill(found[0], 0)
    except PermissionError:
        sys.exit(f'cannot signal {name} (pid {found[0]}): run this as its user')
    return found[0]


class FaultRun(Node):
    """The arm's pose, the supervisor's status and the log lines, each with its time."""

    def __init__(self, case):
        """Subscribe, create the clients and open the log of this run."""
        super().__init__(f'fault_{case}')
        self.samples: list[Sample] = []
        self.limits: dict[str, tuple[float, float]] = {}
        self.status: Optional[SafetyStatus] = None
        # (arrival, level, node, first line) of every /rosout line from WARN up.
        self.lines: list[tuple[float, int, str, str]] = []
        self.sending = None
        # No fault yet: every sample is before it.
        self.fault_at = math.inf
        # The case failed: the exit code says so.
        self.failed = False
        # The driver was killed (#236): no stop can reach the arm and no halt can be confirmed.
        self.driver_killed = False
        date = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        os.makedirs('log', exist_ok=True)
        self.log = open(os.path.join('log', f'fault_{case}_{date}.log'), 'w')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 50)
        self.create_subscription(String, '/robot_description', self._on_description, latched)
        self.create_subscription(SafetyStatus, '/safety_supervisor/status', self._on_status,
                                 latched)
        # Not latched: the lines from before this script do not count.
        self.create_subscription(Log, '/rosout', self._on_rosout, 100)
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)
        self.stop = self.create_client(Trigger, STOP)

    def say(self, text):
        """Print one line and write it to the log, with the time."""
        line = f'{datetime.datetime.now():%H:%M:%S.%f}'[:-3] + f'  {text}'
        # A closed terminal must not stop the line reaching the log.
        with contextlib.suppress(OSError):
            print(line, flush=True)
        self.log.write(line + '\n')
        self.log.flush()

    def _on_joint_states(self, message):
        positions = arm_values(message.name, message.position)
        velocities = arm_values(message.name, message.velocity)
        if positions is None or velocities is None:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.samples.append(Sample(time.time(), stamp, positions, velocities))

    def _on_description(self, message):
        self.limits = limits_from_urdf(message.data)

    def _on_status(self, message):
        self.status = message
        self.say(f'supervisor: {self.supervisor()}')

    def _on_rosout(self, message):
        if message.level >= Log.WARN:
            # The first line: the controller manager's errors run over many.
            text = message.msg.split('\n')[0]
            self.lines.append((time.time(), message.level, message.name, text))
            if message.level >= Log.ERROR:
                self.say(f'{message.name}: {text}')

    def supervisor(self):
        """Return the last status of the supervisor as text."""
        status = self.status
        if status is None:
            return 'no status'
        stopped = 'yes' if status.hardware_stopped else 'no'
        return (f'{MODES.get(status.mode, status.mode)}, '
                f'reason {REASONS.get(status.reason, status.reason)}, '
                f'fault code {status.fault_code:.0f}, hardware stopped {stopped}')

    def mode_is(self, mode):
        """Return whether the supervisor's last status is in `mode`."""
        return self.status is not None and self.status.mode == mode

    def monitoring(self):
        """Return whether the supervisor watches the arm, so the arm may move."""
        return self.mode_is(SafetyStatus.MODE_MONITORING)

    def spin_until(self, done, timeout_s):
        """Spin until done() is true; return whether that came within timeout_s."""
        end = time.time() + timeout_s
        while not done():
            left = end - time.time()
            if left <= 0.0:
                return False
            # Never past the end: with a full 0.01 s, spin(1 / 30) lasts up to 0.043 s and the
            # steps of bad_data.py come slower than its RATE_HZ. Never negative: rclpy would
            # wait for ever.
            rclpy.spin_once(self, timeout_sec=min(0.01, left))
        return True

    def spin(self, seconds):
        """Spin for `seconds`."""
        self.spin_until(lambda: False, seconds)

    def result_of(self, future):
        """Spin until `future` is done, WAIT_S at most; return its result, or None."""
        rclpy.spin_until_future_complete(self, future, timeout_sec=WAIT_S)
        return future.result() if future.done() else None

    def wait_monitoring(self):
        """Wait for the supervisor to be activated, then for the arm. Exit if one is away."""
        if not self.spin_until(lambda: self.status is not None, WAIT_S):
            sys.exit(f'no /safety_supervisor/status within {WAIT_S:.0f} s: is '
                     'supervised.launch.py running?')
        if not self.monitoring():
            self.say('waiting for: ros2 lifecycle set /safety_supervisor activate')
            self.spin_until(self.monitoring, math.inf)
        # After a driver fault /joint_states only comes back with the resume: a pose from now.
        now = time.time()
        if not self.spin_until(lambda: JOINTS[0] in self.limits and bool(self.samples)
                               and self.samples[-1].at >= now, WAIT_S):
            sys.exit(f'no /joint_states or no limit of J1 in /robot_description within '
                     f'{WAIT_S:.0f} s of the supervisor MONITORING')
        if not self.stop.wait_for_service(timeout_sec=WAIT_S):
            sys.exit(f'{STOP} is not there')

    def check_move(self):
        """Exit unless the supervisor watches the arm, the pose is fresh and J1 has room."""
        if not self.monitoring():
            sys.exit('the supervisor is not MONITORING any more: nothing was sent')
        if time.time() - self.samples[-1].at > SILENT_S:
            sys.exit('/joint_states is not coming: nothing was sent')
        j1 = self.samples[-1].positions[0]
        if not move_fits(j1, *self.limits[JOINTS[0]]):
            sys.exit(f'J1 would move from {math.degrees(j1):+.1f} to '
                     f'{math.degrees(j1) + MOVE_DEG:+.1f} deg, past its limits: start nearer to 0')

    def confirm(self, plan):
        """Print the plan and wait for Enter, then check the move against the arm as it is."""
        self.check_move()
        self.say(plan)
        self.say(f'The move: J1 from {math.degrees(self.samples[-1].positions[0]):+.1f} deg, '
                 f'up to {MOVE_DEG:+.0f} deg at {MOVE_SPEED_DEG_S:.0f} deg/s.')
        # A person answers, not a pipe: an `echo |` would move the arm with nobody asked.
        if not sys.stdin.isatty():
            sys.exit('no terminal to confirm on: nothing was sent')
        input('Bench clear, one person at the plug? Enter starts, Ctrl+C gives up. ')
        # Nothing was listened to during the question: the queued messages come first, with
        # the time they are read, not the time they were sent.
        self.say('lines that came during the question, if any:')
        self.spin(0.5)
        # The queued /joint_states got the time they were read: only one after them is live.
        drained = time.time()
        if not self.spin_until(lambda: self.samples[-1].at > drained, SILENT_S):
            sys.exit('/joint_states is not coming: nothing was sent')
        self.check_move()

    def fault_due(self, begin):
        """Return whether the fault can come: FAULT_AFTER_S after `begin` and J1 moving."""
        return (time.time() - begin >= FAULT_AFTER_S
                and abs(self.samples[-1].velocities[0]) >= math.radians(MOVING_DEG_S))

    def start_move(self, after_s=0.0):
        """
        Send J1 out MOVE_DEG and back, from where the arm stands, and wait until it moves.

        Exit if it never does with a second of the way out left. `after_s` is how long the
        script waits after the fault before it stops the arm: that too must end before J1
        turns back, where its velocity passes through zero.
        """
        if not self.client.wait_for_server(timeout_sec=WAIT_S):
            sys.exit(f'{ACTION} is not there: is arm_controller active?')
        # Only the samples of this move are kept.
        del self.samples[:-1]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        for positions, at_s in out_and_back(self.samples[-1].positions):
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=positions, time_from_start=Duration(seconds=at_s).to_msg()))
        self.sending = self.client.send_goal_async(goal)
        handle = self.result_of(self.sending)
        if handle is None or not handle.accepted:
            sys.exit('arm_controller did not accept the goal')
        self.say('move sent')
        begin = time.time()
        if not self.spin_until(lambda: self.fault_due(begin), MOVE_S - 1.0 - after_s):
            sys.exit('J1 is not moving: no fault was injected')

    def fault(self, text):
        """Mark now as the instant of the fault: the times and the travel count from here."""
        self.fault_at = time.time()
        self.say(f'FAULT: {text}')

    def before(self):
        """Return the last sample that came before the fault."""
        return [sample for sample in self.samples if sample.at <= self.fault_at][-1]

    def since_fault(self, at):
        """Return the time from the fault to `at`, in ms."""
        return round((at - self.fault_at) * 1000.0)

    def request_stop(self):
        """Call the supervisor's stop service and say its answer; without one, use the plug."""
        answer = self.result_of(self.stop.call_async(Trigger.Request()))
        if answer is not None and answer.success:
            self.say(f'{STOP}: {answer.message}')
        else:
            reply = f'no answer in {WAIT_S:.0f} s' if answer is None else answer.message
            self.say(f'{STOP} FAILED ({reply}): watch the arm, use the plug if it moves')

    def call_stop(self):
        """Mark the fault and call the supervisor's stop service."""
        self.fault(f'{STOP} called')
        self.request_stop()

    def halt_now(self):
        """
        Nothing stopped the arm: cancel the goal and ask the supervisor to halt, now.

        The stop also covers a command that is not a goal (bad_data.py): the halt deactivates
        every controller that writes to the arm.
        """
        self.failed = True
        if self.driver_killed:
            self.say('nothing in software can stop the arm: hold it and pull the plug')
            return
        self.say('nothing stopped the arm: the script stops it')
        self.cancel()
        self.request_stop()

    def check_halt(self, reason):
        """
        Fail the case unless the supervisor halted for `reason`, as the case expects.

        Confirmed by the hardware, but when the driver was killed: then no confirmation can come.
        """
        status = self.status
        if status is None:  # both callers call this after a STOPPED: not expected
            self.say('no status from the supervisor: THE ARM MAY STILL MOVE, use the plug if '
                     'it does')
            self.failed = True
            return
        problems = halt_problems(status.reason, reason, status.hardware_stopped,
                                 not self.driver_killed)
        if 'reason' in problems:
            self.say(f'halted for {REASONS.get(status.reason, status.reason)}, not for '
                     f'{REASONS[reason]}')
        if 'hardware' in problems and not self.driver_killed:
            self.say('the hardware component did not confirm the halt: THE ARM MAY STILL MOVE, '
                     'use the plug if it does')
        elif 'hardware' in problems:
            self.say('the hardware component confirmed a halt with the driver killed: which '
                     'driver answered?')
        elif self.driver_killed:
            self.say('no confirmation from the hardware, as this case expects: nothing in '
                     'software stops the arm, it goes to the last target sent')
        self.failed = self.failed or bool(problems)

    def report(self, reason=None, final=None):
        """
        Wait for the stop, then print how the arm stopped, the error lines and the travel.

        `reason` is the REASON_ of SafetyStatus the supervisor must halt for. `final` is the
        supervisor's final state when this script killed it, so it cannot say.
        """
        if not self.spin_until(
                lambda: outcome(self.samples, self.fault_at, time.time())[0] != 'still moving',
                WAIT_S):
            self.halt_now()
        self.spin(SETTLE_S)
        # The supervisor ends its halt after the arm is at rest.
        if final is None:
            if self.spin_until(lambda: self.mode_is(SafetyStatus.MODE_STOPPED), WAIT_S):
                self.check_halt(reason)
            else:
                self.say('THE SUPERVISOR DID NOT HALT THE ARM')
                self.halt_now()
        result, seen = outcome(self.samples, self.fault_at, time.time())
        after_ms = None if seen is None else self.since_fault(seen.at)
        if result == 'at rest':
            self.say(f'fault -> zero velocity: {after_ms} ms')
        elif result == 'still moving':
            self.say(f'NOT AT REST {after_ms} ms after the fault: '
                     f'{fastest_deg_s(self.samples[-1].velocities):.1f} deg/s')
            self.halt_now()
        else:
            found = ('no /joint_states after the fault' if after_ms is None
                     else f'fault -> last /joint_states: {after_ms} ms')
            self.say(f'{found}. The driver stopped publishing: the stop itself is not seen '
                     'from ROS.')
        if self.failed:
            self.say('RESULT: FAILED, see the lines above')
        for at, level, _, text in self.lines:
            if at >= self.fault_at and level >= Log.ERROR:
                self.say(f'fault -> error line: {self.since_fault(at)} ms: {text}')
        self.end(final)

    def end(self, final=None):
        """Print the speed at the fault, the travel after it and the supervisor's last state."""
        before, last = self.before(), self.samples[-1]
        # No message after the fault: the travel was not seen, which is not zero.
        travel = ('not seen' if last.at < self.fault_at
                  else f'{travel_deg(before.positions, last.positions):.2f} deg')
        self.say(f'speed at the fault {fastest_deg_s(before.velocities):.1f} deg/s, '
                 f'travel after it: {travel}')
        self.say(f'supervisor at the end: {final or self.supervisor()}')

    def cancel(self):
        """Cancel the goal that is out, if one is, and say whether the controller confirmed."""
        if self.sending is None:
            return
        rclpy.spin_until_future_complete(self, self.sending, timeout_sec=WAIT_S)
        # The goal's status is updated only while this node spins.
        self.spin(0.2)
        handle = self.sending.result() if self.sending.done() else None
        self.sending = None
        if handle is not None and (not handle.accepted or handle.status in ENDED):
            return
        answer = None if handle is None else self.result_of(handle.cancel_goal_async())
        if answer is not None and answer.goals_canceling:
            self.say('goal cancelled: arm_controller holds the arm where it is')
        elif answer is not None and answer.return_code in GONE:
            self.say('the goal had already ended: nothing to cancel')
        else:
            code = 'no answer' if answer is None else f'return code {answer.return_code}'
            self.say(f'the cancel was NOT confirmed ({code}): watch the arm, use the plug if '
                     'it moves')


def launch(case, run):
    """Run one case, run(node), and exit with its code. A goal still out is cancelled."""
    # Without rclpy's own handler Ctrl+C is a KeyboardInterrupt and the context stays alive,
    # so the goal can still be cancelled. A kill or a closed terminal ends the run the same way.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    node = FaultRun(case)
    try:
        run(node)
    except BaseException as reason:
        # Ctrl+C, a signal, an exit or an error: said and logged, the goal cancelled below.
        with contextlib.suppress(OSError):
            print()
        node.say(f'stopped early: {str(reason) or "Ctrl+C or a signal"}')
        if isinstance(reason, Exception):
            raise
        sys.exit(1)
    finally:
        # A goal still out is cancelled; one that ended is left alone.
        with uninterrupted():
            node.cancel()
            node.log.close()
            node.destroy_node()
            rclpy.shutdown()
    sys.exit(2 if node.failed else 0)
