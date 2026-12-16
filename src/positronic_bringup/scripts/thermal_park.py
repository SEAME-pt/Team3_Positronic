#!/usr/bin/env python3
# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Park the arm when a servo gets hot, before the driver's cut.

The driver publishes each servo's temperature on /diagnostics, once a second, as
"temperature_c/<joint>" in its "positronic_arm" status. The status repeats the last reading
until a new one comes; "temperature_reading", its number, tells a repeat, which does not count
(#243). When one servo stays at or above warn_c (65 degC) in new readings for hot_for_s (1 s),
this node sends all six joints to the rest pose with one trajectory on
/arm_controller/joint_trajectory, slowly. The gripper is left as it is. The rest pose is one
the arm keeps with its servos released (it settles about 3 deg onto the sponge), so a driver
cut there does not drop it. This node does not release them: after the park the arm holds with
torque (#309 will release and lock).

driver.launch.py starts it next to the driver (thermal_park:=false to leave it out), so every
way of bringing the arm up, supervised.launch.py included, has it, on the same machine as the
driver: no network between the temperatures and the park.

No collision check: the trajectory goes joint by joint in a straight line, so keep the path
to the rest pose clear. It skips MoveIt on purpose, for now: the workcell model of the
planning scene refuses poses that are free on the real bench (START_STATE_IN_COLLISION).
Once that model is fixed, this can plan through move_group again.

Once the trajectory's time is over and the arm is at the rest pose (or after a timeout), the
node calls the safety supervisor's stop (/safety_supervisor/stop): earlier, the halt would
freeze the arm short of the rest pose. The driver is deactivated, the arm holds its pose with
torque, and no goal moves it until someone activates it again, which the driver allows only
once every servo is under the cut minus 10 degC (60 degC with the default cut). The driver's
cut (70 degC) works while deactivated too: a servo that still gets there powers the arm off
where it stands. Without a supervisor (driver.launch.py alone) there is no stop: the arm stays
parked, active. With a supervisor that is not monitoring (stopped, resuming, halting),
arm_controller is not active and would drop the trajectory: the node sends nothing, counts
nothing, and tries again on the next hot second.

A blocked path is not detected: the arm pushes against the obstacle until the move time plus
arrive_margin_s, then the stop. A long or blocked park can still reach the cut and fall.

One park per hot spell: the node parks again only after every servo went under
rearm_below_c, or after a new activate (the supervisor back to MONITORING).

Idle park (#208): with idle_park_s above 0, the same park runs when nothing has moved the arm
for idle_park_s. Motion is a goal of arm_controller's follow_joint_trajectory action that is
accepted or executing (MoveIt, RViz), a trajectory on /arm_controller/joint_trajectory until
its last point is due, or the mission node in MOVING (a GoToPose goal). The idle time does not
run while the supervisor is not monitoring, and starts again from 0 when it is. One park per
idle spell: a park that went out, or one that could not (no valid /joint_states), is not tried
again until the next motion. 0, the default, is off.

From just before a park goes out (hot or idle) until the supervisor's stop has answered (at once
when no stop is made), /thermal_park/parking (std_msgs/Bool, latched) is true, and the mission
node refuses GoToPose goals (#208). Goals sent straight to arm_controller (RViz,
the tools) do not go through the mission node and are not refused: they replace the park
trajectory, and the stop still comes at the rest pose or at the park's deadline.
"""

import math
import sys

from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from diagnostic_msgs.msg import DiagnosticArray
from positronic_interfaces.msg import Heartbeat, SafetyStatus
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

TEMPERATURE_KEY_PREFIX = 'temperature_c/'
# The number of the reading the temperatures come from (positronic_hardware.hpp, #243).
TEMPERATURE_READING_KEY = 'temperature_reading'

# The joints of arm_controller, in its order (positronic_bringup/config/*_controllers.yaml).
ARM_JOINTS = [
    'joint2_to_joint1',
    'joint3_to_joint2',
    'joint4_to_joint3',
    'joint5_to_joint4',
    'joint6_to_joint5',
    'joint6output_to_joint6',
]

# The rest pose, rad, set on the arm on 16 Dec 2026 (degrees: -29.70, 85.60, -147.04, -22.00,
# -2.02, 15.55). With the servos released the arm holds it, settling about 3 deg onto the
# sponge. Same values as the "rest" group_state of positronic.srdf.
REST_POSITIONS = [-0.5184, 1.4940, -2.5663, -0.3840, -0.0353, 0.2714]

# Shortest park, s: a trajectory point the controller reaches at once would be a jump.
MIN_PARK_S = 2.0

# A mission MOVING heartbeat older than this, s, is a mission that went away. The heartbeat is
# 25 Hz; gaps on the Wi-Fi reach about 300 ms.
HEARTBEAT_STALE_S = 1.0

# The lowest per-joint speed limit in joint_limits.yaml, rad/s (J4 and J5, 15 deg/s, #307).
LOWEST_JOINT_LIMIT_RAD_S = 0.26
# The cap of speed_rad_s, 0.173: with one trajectory point the furthest joint peaks at 1.5
# times its average speed (measured on the arm, from rest).
MAX_SPEED_RAD_S = LOWEST_JOINT_LIMIT_RAD_S / 1.5

# The driver's default over-temperature cut, degC (SERVO_TEMP_LIMIT_C): the park must come
# before it.
DRIVER_CUT_C = 70

# The driver activates the arm only with every servo under its cut minus this, degC
# (ACTIVATE_COOLDOWN_C in positronic_hardware/servo_temperature.hpp). rearm_below_c must not be
# lower: an arm activated again above rearm_below_c would get no park in its next hot spell.
ACTIVATE_COOLDOWN_C = 10


def driver_cut_from(text):
    """Return the driver's cut, degC, from its servo_temp_limit_c argument; empty is 70."""
    text = str(text).strip()
    return DRIVER_CUT_C if not text else int(text)


def can_move(supervisor_mode):
    """
    Return True when a park trajectory can move the arm.

    supervisor_mode is the last mode on /safety_supervisor/status, None while no supervisor
    published one (driver.launch.py alone, where the controller is active from the start).
    Any mode but MONITORING means arm_controller is not active and drops the trajectory.
    """
    return supervisor_mode is None or supervisor_mode == SafetyStatus.MODE_MONITORING


def temperatures_from(message, hardware_id):
    """Return {joint: degC} from the driver's status in a DiagnosticArray, or None if absent."""
    for status in message.status:
        if status.hardware_id != hardware_id:
            continue
        temperatures = {}
        for value in status.values:
            if not value.key.startswith(TEMPERATURE_KEY_PREFIX):
                continue
            try:
                temperatures[value.key[len(TEMPERATURE_KEY_PREFIX):]] = int(value.value)
            except ValueError:
                continue
        return temperatures
    return None


def reading_from(message, hardware_id):
    """Return the reading number in the driver's status, or None (none, or not a number)."""
    for status in message.status:
        if status.hardware_id != hardware_id:
            continue
        for value in status.values:
            if value.key == TEMPERATURE_READING_KEY:
                try:
                    return int(value.value)
                except ValueError:
                    return None
        return None
    return None


class HotWatch:
    """
    Say when to park: one servo at or above warn_c for hot_for_s, once per hot spell.

    Each servo has its own clock, as in the driver: J1 gives false hot readings, each one
    alone, and they must not park the arm. A reading under warn_c, or a missing one, stops
    that servo's clock.

    The clock runs on readings, not on messages (#243): a message with the reading number of
    the one before changes nothing. Without a number each message counts.
    """

    def __init__(self, warn_c, hot_for_s, rearm_below_c):
        if rearm_below_c > warn_c:
            raise ValueError('rearm_below_c must not be above warn_c')
        self.warn_c = warn_c
        self.hot_for_s = hot_for_s
        self.rearm_below_c = rearm_below_c
        self._hot_since = {}
        self._parked = False
        self._last_reading = None

    def cancel(self):
        """Forget a park that could not be sent: the next hot second tries again."""
        self._parked = False

    def update(self, temperatures, now_s, reading=None):
        """Return the (joint, degC) to park for, once per hot spell, else None."""
        if reading is not None and reading == self._last_reading:
            return None
        self._last_reading = reading
        for joint in list(self._hot_since):
            if temperatures.get(joint, 0) < self.warn_c:
                del self._hot_since[joint]
        if self._parked:
            if temperatures and all(c < self.rearm_below_c for c in temperatures.values()):
                self._parked = False
            return None
        for joint, celsius in temperatures.items():
            if celsius < self.warn_c:
                continue
            since = self._hot_since.setdefault(joint, now_s)
            if now_s - since >= self.hot_for_s:
                self._parked = True
                self._hot_since.clear()
                return joint, celsius
        return None


class IdleWatch:
    """
    Say when to park for idleness: nothing moved the arm for idle_s, once per idle spell.

    The idle time starts when nothing moves and the arm can move, restarts at every motion, and
    does not run while the arm cannot move (supervisor not monitoring). Once it has said park,
    it says it again only after a motion: a park that could not go out is not retried.
    """

    def __init__(self, idle_s):
        idle_s = float(idle_s)
        if not math.isfinite(idle_s) or idle_s < 0.0:
            raise ValueError(f'idle_park_s must be finite and 0 or more (0 is off), not {idle_s}')
        self.idle_s = idle_s
        self._since = None
        self._fired = False

    def moved(self):
        """Restart the idle time on a motion, and allow a park again."""
        self._since = None
        self._fired = False

    def update(self, moving, can_move, now_s):
        """Return the idle time, s, when the arm must park, once per idle spell, else None."""
        if self.idle_s == 0.0:
            return None
        if moving:
            self.moved()
            return None
        if not can_move or self._fired:
            self._since = None
            return None
        if self._since is None:
            self._since = now_s
        idle_s = now_s - self._since
        if idle_s < self.idle_s:
            return None
        self._fired = True
        self._since = None
        return idle_s


# Goal states of an action that mean the goal still owns the arm.
ACTIVE_GOAL_STATES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                      GoalStatus.STATUS_CANCELING)


def goals_active(message):
    """Return True when a GoalStatusArray has a goal accepted, executing or canceling."""
    return any(status.status in ACTIVE_GOAL_STATES for status in message.status_list)


def trajectory_length_s(message):
    """Return the time_from_start of a JointTrajectory's last point, s; 0 with no point."""
    if not message.points:
        return 0.0
    last = message.points[-1].time_from_start
    return last.sec + last.nanosec * 1e-9


def is_park_trajectory(message, targets):
    """Return True when a JointTrajectory is the park's own: one point at `targets`."""
    if len(message.points) != 1 or list(message.joint_names) != ARM_JOINTS:
        return False
    positions = message.points[0].positions
    return len(positions) == len(targets) and all(
        abs(position - target) < 1e-9 for position, target in zip(positions, targets))


def park_targets(current):
    """
    Return the 6 target positions: the rest pose.

    `current` is {joint: rad}. None if any arm joint is missing or not finite: the driver
    publishes NaN until its first pose, and a NaN would hide in the move time (max() skips it),
    giving a long move in MIN_PARK_S.
    """
    if any(joint not in current or not math.isfinite(current[joint]) for joint in ARM_JOINTS):
        return None
    return list(REST_POSITIONS)


def park_duration_s(current, targets, speed_rad_s):
    """Return the time for the joint that moves furthest to get there at speed_rad_s."""
    furthest = max(abs(target - float(current[joint]))
                   for joint, target in zip(ARM_JOINTS, targets))
    return max(MIN_PARK_S, furthest / speed_rad_s)


def build_trajectory(targets, duration_s):
    """
    Return a one-point JointTrajectory to `targets`, reached after duration_s.

    The controller interpolates from where the arm is to the point; the empty stamp means
    "start now".
    """
    point = JointTrajectoryPoint()
    point.positions = [float(target) for target in targets]
    point.velocities = [0.0] * len(ARM_JOINTS)
    whole = int(duration_s)
    point.time_from_start = Duration(sec=whole, nanosec=int((duration_s - whole) * 1e9))
    trajectory = JointTrajectory()
    trajectory.joint_names = list(ARM_JOINTS)
    trajectory.points = [point]
    return trajectory


def arrived(current, targets, tolerance_rad):
    """Return True when every arm joint in `current` is within tolerance_rad of its target."""
    return all(joint in current and abs(float(current[joint]) - target) <= tolerance_rad
               for joint, target in zip(ARM_JOINTS, targets))


class ThermalPark(Node):

    def __init__(self):
        super().__init__('thermal_park')
        self.declare_parameter('warn_c', 65)
        self.declare_parameter('hot_for_s', 1.0)
        self.declare_parameter('rearm_below_c', 60)
        # The average speed of the joint that travels furthest; its peak is 1.5 times this.
        self.declare_parameter('speed_rad_s', 0.17)
        # The goal tolerance of arm_controller (4 deg).
        self.declare_parameter('arrived_tolerance_rad', 0.070)
        # Added to the move time before the stop comes anyway.
        self.declare_parameter('arrive_margin_s', 5.0)
        self.declare_parameter('hardware_id', 'positronic_arm')
        self.declare_parameter('trajectory_topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('stop_service', '/safety_supervisor/stop')
        self.declare_parameter('stop_after_park', True)
        # The driver's servo_temp_limit_c, as driver.launch.py got it: empty is the default cut.
        # Text from the launch, a number from `-p cut_c:=55`: rclpy types a command-line value
        # itself, so the type is left open and driver_cut_from() reads either.
        self.declare_parameter('cut_c', '', ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('status_topic', '/safety_supervisor/status')
        # True while a park runs: the mission node refuses goals meanwhile (#208).
        self.declare_parameter('parking_topic', '/thermal_park/parking')
        # s without motion before the idle park (#208); 0 is off. A number from a launch or
        # `-p idle_park_s:=60`, int or float, so the type is left open; IdleWatch checks it.
        self.declare_parameter('idle_park_s', 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter(
            'goal_status_topic', '/arm_controller/follow_joint_trajectory/_action/status')
        self.declare_parameter('mission_heartbeat_topic', '/mission/heartbeat')
        param = self.get_parameter
        self._idle = IdleWatch(param('idle_park_s').value)
        self._watch = HotWatch(
            param('warn_c').value, param('hot_for_s').value, param('rearm_below_c').value)
        self._hardware_id = param('hardware_id').value
        self._speed_rad_s = param('speed_rad_s').value
        if not 0.0 < self._speed_rad_s <= MAX_SPEED_RAD_S:
            raise ValueError(
                f'speed_rad_s must be in (0, {MAX_SPEED_RAD_S:.3f}] rad/s: the furthest joint '
                f'peaks at 1.5 times it, and the lowest per-joint limit (joint_limits.yaml) is '
                f'{LOWEST_JOINT_LIMIT_RAD_S} rad/s')
        self._cut_c = driver_cut_from(param('cut_c').value)
        if not self._watch.warn_c < self._cut_c:
            raise ValueError(
                f'warn_c ({self._watch.warn_c} degC) must be under the driver cut '
                f'({self._cut_c} degC): the cut would come first and the park never run')
        if self._watch.rearm_below_c < self._cut_c - ACTIVATE_COOLDOWN_C:
            raise ValueError(
                f'rearm_below_c ({self._watch.rearm_below_c} degC) must not be under the cut '
                f'minus {ACTIVATE_COOLDOWN_C} ({self._cut_c - ACTIVATE_COOLDOWN_C} degC), where '
                'the driver allows activation: an arm activated above it would not park again')
        self._supervisor_mode = None
        self._blocked_logged = False
        self._tolerance_rad = float(param('arrived_tolerance_rad').value)
        if not math.isfinite(self._tolerance_rad) or self._tolerance_rad <= 0.0:
            raise ValueError(
                f'arrived_tolerance_rad must be finite and above 0, not {self._tolerance_rad}')
        self._margin_s = float(param('arrive_margin_s').value)
        if not math.isfinite(self._margin_s) or self._margin_s < 0.0:
            raise ValueError(f'arrive_margin_s must be finite and 0 or more, not {self._margin_s}')
        self._stop_after_park = param('stop_after_park').value
        self._joints = {}
        self._targets = None
        self._deadline_s = None
        self._end_s = None
        self._park_idle_s = None
        self._arm_goals_active = False
        self._mission_moving = False
        self._heartbeat_s = None
        self._topic_busy_until_s = None
        # A goal or a trajectory of someone else came during the park: it replaced the park.
        self._park_replaced = False
        # True from the park's send until the stop has answered: /thermal_park/parking (#208).
        self._parking_up = False
        self._publisher = self.create_publisher(
            JointTrajectory, param('trajectory_topic').value, 10)
        self._stop_client = self.create_client(Trigger, param('stop_service').value)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)
        # Latched on the supervisor's side: the current mode arrives on subscribing.
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            SafetyStatus, param('status_topic').value, self._on_status, latched)
        # Latched too: a mission node that starts during a park learns it at once.
        self._parking_publisher = self.create_publisher(
            Bool, param('parking_topic').value, latched)
        self._parking_publisher.publish(Bool(data=False))
        # Goals and trajectories: motion for the idle park, and what replaced a park, for both.
        self.create_subscription(
            GoalStatusArray, param('goal_status_topic').value, self._on_goal_status, latched)
        self.create_subscription(
            JointTrajectory, param('trajectory_topic').value, self._on_trajectory, 10)
        if self._idle.idle_s > 0.0:
            self.create_subscription(
                Heartbeat, param('mission_heartbeat_topic').value, self._on_heartbeat,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.2, self._check_arrival)
        idle = 'idle park off'
        if self._idle.idle_s > 0.0:
            idle = f'after {self._idle.idle_s:g} s idle'
        self.get_logger().info(
            f'Parks the arm at {self._watch.warn_c} degC (for {self._watch.hot_for_s} s, driver '
            f'cut {self._cut_c} degC) and {idle}, at {self._speed_rad_s} rad/s, no collision '
            'check')

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint_states(self, message):
        for joint, position in zip(message.name, message.position):
            self._joints[joint] = position

    def _on_diagnostics(self, message):
        temperatures = temperatures_from(message, self._hardware_id)
        if temperatures is None:
            return
        hot = self._watch.update(
            temperatures, self._now_s(), reading_from(message, self._hardware_id))
        if hot is not None:
            self._park(*hot)

    def _on_goal_status(self, message):
        self._arm_goals_active = goals_active(message)
        # The park goes on the topic, never as a goal: a goal active now is someone else's.
        if self._targets is not None and self._arm_goals_active:
            self._park_replaced = True

    def _on_trajectory(self, message):
        if self._targets is not None:
            # The park's own trajectory comes back here: only someone else's replaces it.
            if not is_park_trajectory(message, self._targets):
                self._park_replaced = True
            return
        self._topic_busy_until_s = self._now_s() + trajectory_length_s(message)
        # Here too: a short trajectory can end between two checks.
        self._idle.moved()

    def _on_heartbeat(self, message):
        self._mission_moving = message.state == Heartbeat.STATE_MOVING
        self._heartbeat_s = self._now_s()

    def _moving(self):
        """Return True while a goal, a trajectory or the mission is moving the arm."""
        topic_busy = (self._topic_busy_until_s is not None
                      and self._now_s() <= self._topic_busy_until_s)
        # A MOVING that is not repeated is a mission that went away (died, cleaned up): without
        # this, the idle park would never run again (#208 review).
        mission_moving = (self._mission_moving and self._heartbeat_s is not None
                          and self._now_s() - self._heartbeat_s <= HEARTBEAT_STALE_S)
        return topic_busy or self._arm_goals_active or mission_moving

    def _check_idle(self):
        if self._targets is not None:
            return
        idle_s = self._idle.update(
            self._moving(), can_move(self._supervisor_mode), self._now_s())
        if idle_s is None:
            return
        logger = self.get_logger()
        logger.warn(f'No motion for {idle_s:.0f} s: parking the arm at its rest pose')
        if not self._send_park():
            logger.error(
                'No valid /joint_states: not parking. The arm stays where it is; no park until '
                'the next motion.')
            return
        self._park_idle_s = idle_s

    def _on_status(self, message):
        activated = (message.mode == SafetyStatus.MODE_MONITORING
                     and self._supervisor_mode != SafetyStatus.MODE_MONITORING)
        self._supervisor_mode = message.mode
        if activated:
            # New activate: every servo got under the cut minus 10, maybe missed on /diagnostics.
            self._watch.cancel()
        if can_move(message.mode):
            self._blocked_logged = False
        elif self._parking_up and self._targets is None:
            # The halt after the park came without the stop's answer: lower the flag anyway.
            self._end_parking()

    def _park(self, joint, celsius):
        logger = self.get_logger()
        if not can_move(self._supervisor_mode):
            if not self._blocked_logged:
                logger.warn(
                    f'Servo {joint} at {celsius} degC, but the supervisor is not monitoring: the '
                    'arm cannot move. Not parking now, trying again on the next hot second. '
                    'The driver cut stays on.')
                self._blocked_logged = True
            # Not latched: the park was not sent, so it must not wait for the arm to cool.
            self._watch.cancel()
            return
        logger.warn(f'Servo {joint} at {celsius} degC: parking the arm at its rest pose')
        if not self._send_park():
            logger.error(
                'No valid /joint_states: not parking now, trying again on the next hot second. '
                'The driver cut stays on.')
            # Not latched: a park that never left must not wait for the arm to cool.
            self._watch.cancel()
            return
        # A hot park during an idle one takes over its message.
        self._park_idle_s = None

    def _send_park(self):
        """Send the park trajectory; False, and nothing sent, without valid /joint_states."""
        targets = park_targets(self._joints)
        if targets is None:
            return False
        duration_s = park_duration_s(self._joints, targets, self._speed_rad_s)
        self._targets = targets
        self._end_s = self._now_s() + duration_s
        self._deadline_s = self._end_s + self._margin_s
        self._park_replaced = False
        # The flag first: once the trajectory is out, no mission goal may slip in.
        self._parking_publisher.publish(Bool(data=True))
        self._parking_up = True
        self._publisher.publish(build_trajectory(targets, duration_s))
        self.get_logger().info(f'Park trajectory sent, {duration_s:.1f} s')
        return True

    def _check_arrival(self):
        if self._targets is None:
            self._check_idle()
            return
        # Not before the trajectory's end: a halt earlier froze the arm short of the rest pose.
        if self._now_s() >= self._end_s and arrived(
                self._joints, self._targets, self._tolerance_rad):
            if self._park_idle_s is None:
                self.get_logger().info('Arm parked at its rest pose')
            else:
                self.get_logger().info(
                    f'Arm parked at its rest pose: parked after {self._park_idle_s:.0f} s '
                    'without goals')
        elif self._now_s() < self._deadline_s:
            return
        elif self._park_replaced:
            self.get_logger().error(
                'The arm did not reach its rest pose in time: a goal or a trajectory of someone '
                'else replaced the park. The driver cut stays on.')
        else:
            self.get_logger().error(
                'The arm did not reach its rest pose in time. The driver cut stays on.')
        self._targets = None
        self._end_s = None
        self._park_idle_s = None
        # With a stop on its way the flag stays up until the halt: lowered earlier, a mission
        # goal could be accepted between the flag and the halt.
        if not self._stop():
            self._end_parking()

    def _end_parking(self):
        """Lower /thermal_park/parking: the mission node takes goals again."""
        self._parking_publisher.publish(Bool(data=False))
        self._parking_up = False

    def _stop(self):
        """
        Ask the supervisor to halt: the arm holds with torque, no goal until activated.

        Return True when the stop request went out, False when no stop is made.
        """
        if not self._stop_after_park:
            return False
        # No wait: this runs in a callback, and a blocking wait would hold /diagnostics.
        if not self._stop_client.service_is_ready():
            self.get_logger().warn(
                'No safety supervisor stop service: the arm stays active. Wait for it to cool '
                'before sending goals.')
            return False
        self._stop_client.call_async(Trigger.Request()).add_done_callback(self._on_stopped)
        return True

    def _on_stopped(self, future):
        # The halt is done (or the call failed): goals may come again, the halt refuses them.
        self._end_parking()
        self.get_logger().info(
            f'Supervisor stop: {future.result().message} Activate again once every servo is '
            f'under the cut minus {ACTIVATE_COOLDOWN_C} degC.')


def main(argv=None):
    rclpy.init(args=sys.argv)
    node = ThermalPark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stopped mid-park (Ctrl+C on the launch): try not to leave the mission refusing goals.
        # Not guaranteed to arrive this late; a relaunch publishes False at start anyway.
        if node._parking_up:
            try:
                node._end_parking()
            except Exception:  # noqa: B902 shutting down: nothing to do about it
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
