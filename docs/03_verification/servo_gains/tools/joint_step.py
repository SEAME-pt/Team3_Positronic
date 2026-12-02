#!/usr/bin/env python3
"""
Move one joint out and back through arm_controller and say how it started and settled (#160).

    python3 joint_step.py JOINT --pose J1 J2 J3 J4 J5 J6 [--deg 10] [--speed 4.5] [--hold 3]
                          [--label TEXT]

JOINT is 1 to 6. --pose is the pose of the block, in degrees. The joint goes from where it stands
to its --pose value plus --deg at --speed deg/s, holds --hold seconds, comes back to its --pose
value at the same speed and holds again. The other five are sent to their --pose values. So a
joint that stops short does not start the next run further from the pose: on 1 Dec, with the
other joints sent where they stood, J4 sank 23 deg in 18 runs of J1 to J3. It refuses if any
joint is more than 2 deg from --pose: send the arm there first.

The driver and arm_controller must be running (driver.launch.py or supervised.launch.py) with
load_relief:=false, or the script refuses: the relief changes the target of a joint that stands
short, which is what this measures. It also refuses a move that ends outside the joint's URDF
limits. 4.5 and 15 deg/s are MoveIt's velocity scaling 0.3 and 1.0 of the 0.26 rad/s limit.

For each of the two moves it prints, in degrees, from the action's feedback:

    breakaway  how far the command was ahead of the joint when the joint first moved 0.18 deg
               (2 servo steps) in the direction of the move
    peak       the furthest the command got ahead of the joint during the move
    rest       target - actual at the end of the hold after the move: the last sample whose
               desired is still the target, as the next move can start before the hold's end
               on the feedback's clock
    overshoot  the furthest the joint went past the target during the hold, 0 if it never did
    slips      how many times during the hold the joint stood still 0.3 s, then moved 0.3 deg
               or more within 0.25 s, ending further from the target or past it (on 1 Dec:
               stuck 0.4 to 0.8 deg short for 1 to 3 s, then a jump past the target, only with
               the I register above 0)

The feedback comes at 20 to 30 Hz: at 15 deg/s the command advances 0.5 to 0.75 deg between two
of them, so breakaway and peak are that coarse; at 4.5 deg/s, 0.15 to 0.23 deg.

The feedback of the run goes to log/joint_step_j<JOINT>_<date>.csv (seconds, desired, actual,
in degrees) and one line per move to log/joint_step_summary.csv, with --label: write there what
was changed ("factory", "P=28"), so the lines of a joint make the before and after table. A
summary with the columns of an older version of this script is not added to: move it away.

It moves the arm: bench clear, one person at the plug. It asks before it sends, and Ctrl+C
during the move asks arm_controller to cancel the goal, which then holds the arm where it is.
"""

import argparse
import csv
import datetime
import math
import os
import sys
import time
from xml.etree import ElementTree

from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
]
ACTION = '/arm_controller/follow_joint_trajectory'
# The working limits of the single-joint goals of #33 (docs/03_verification/jtc_on_the_arm).
MAX_DEG = 20.0
MAX_SPEED_DEG_S = 15.0
# How far a joint may stand from --pose when the run starts. --deg must be larger, so the move
# out always goes the way --deg says.
POSE_DEG = 2.0
# Two servo steps (360 / 4096 deg each): less than that is the reading's own noise.
MOVED_DEG = 0.18
# A desired this close to the hold's target is still the hold; the feedback is rounded to 1e-4.
TARGET_DEG = 0.01
# A slip: still (less than MOVED_DEG) for STILL_S, then SLIP_DEG or more within SLIP_S.
STILL_S = 0.3
SLIP_DEG = 0.3
SLIP_S = 0.25
WAIT_S = 5.0
# How long /joint_states is listened to before a pose is used (JointStep.listen).
FRESH_S = 0.5
SUMMARY = os.path.join('log', 'joint_step_summary.csv')
SUMMARY_HEADER = ['date', 'label', 'joint', 'deg', 'speed_deg_s', 'move',
                  'breakaway_deg', 'peak_deg', 'rest_deg', 'overshoot_deg', 'slips', 'result']


def read_description(urdf):
    """Return ({joint: (lower, upper)} in rad, the load_relief <param> or None) from the URDF."""
    robot = ElementTree.fromstring(urdf)
    limits = {}
    for joint in robot.iter('joint'):
        limit = joint.find('limit')
        if joint.get('name') in JOINTS and limit is not None:
            limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    relief = next(
        (param.text for param in robot.iter('param') if param.get('name') == 'load_relief'), None)
    return limits, relief


def build_goal(pose, index, delta_rad, out_s, back_s, hold_s):
    """Return the goal: out, hold, back, hold, with the other joints at `pose` (rad) all along."""
    out = list(pose)
    out[index] += delta_rad
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    for positions, at_s in ((out, out_s), (out, out_s + hold_s),
                            (pose, out_s + hold_s + back_s), (pose, out_s + 2 * hold_s + back_s)):
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start = Duration(seconds=at_s).to_msg()
        goal.trajectory.points.append(point)
    return goal


def count_slips(hold, target, direction):
    """
    Return how many slips there are in `hold`, the samples (seconds, desired, actual) of a hold.

    A slip starts where the joint has stood still (less than MOVED_DEG) for STILL_S inside the
    hold and moves SLIP_DEG or more within SLIP_S, ending further from the target, or past it
    from short of it. A move that ends nearer the target is the joint settling, not a slip.
    """
    slips = 0
    k = 0
    while k < len(hold):
        now_s, _, actual = hold[k]
        still = [sample[2] for sample in hold if now_s - STILL_S <= sample[0] <= now_s]
        if hold[0][0] <= now_s - STILL_S and max(still) - min(still) < MOVED_DEG:
            # A jump can take several samples: it is judged where it got furthest in SLIP_S.
            window = [j for j in range(k + 1, len(hold)) if hold[j][0] - now_s <= SLIP_S]
            jump = max(window, key=lambda j: abs(hold[j][2] - actual), default=None)
            if jump is not None and abs(hold[jump][2] - actual) >= SLIP_DEG:
                short_before = (target - actual) * direction
                short_after = (target - hold[jump][2]) * direction
                if abs(short_after) > abs(short_before) or short_before > 0.0 > short_after:
                    slips += 1
                    k = jump
                    continue
        k += 1
    return slips


def describe_move(samples, begin_s, end_s, rest_s, target):
    """
    Return (breakaway, peak, rest, overshoot, slips) for the move from begin_s to end_s.

    `samples` are (seconds, desired, actual) in degrees and `target` is where the move ends, in
    degrees. breakaway and peak are how far the command is ahead of the joint, in the direction
    of the move, so the error left by the move before does not count as lag. The hold runs from
    end_s to rest_s, cut at the last sample whose desired is still `target`. overshoot is in
    degrees, slips a count (count_slips). None where the feedback does not reach: breakaway if
    the joint never moved MOVED_DEG, the last three if nothing came during the hold, all five if
    the move is missing.
    """
    move = [sample for sample in samples if begin_s <= sample[0] <= end_s]
    hold = [sample for sample in samples
            if end_s < sample[0] <= rest_s and abs(sample[1] - target) <= TARGET_DEG]
    if len(move) < 2:
        return None, None, None, None, None
    direction = math.copysign(1.0, move[-1][1] - move[0][1])
    start = move[0][2]
    breakaway = None
    peak = -math.inf
    for _, desired, actual in move:
        lag = (desired - actual) * direction
        peak = max(peak, lag)
        if breakaway is None and (actual - start) * direction >= MOVED_DEG:
            breakaway = lag
    if not hold:
        return breakaway, peak, None, None, None
    rest = target - hold[-1][2]
    overshoot = max(0.0, max((actual - target) * direction for _, _, actual in hold))
    return breakaway, peak, rest, overshoot, count_slips(hold, target, direction)


def text(value):
    """Return a number of degrees for the table, or 'none'."""
    return 'none' if value is None else f'{value:+.2f}'


class JointStep(Node):
    """The pose and the URDF of the running driver, the action client, one joint's feedback."""

    def __init__(self, index):
        """Subscribe and create the action client; `index` is the joint, 0 for J1."""
        super().__init__('joint_step')
        self.index = index
        self.pose = None
        self.urdf = None
        self.samples = []
        self.first_stamp = None
        self.sending = None
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.create_subscription(
            String, '/robot_description', self._on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)

    def _on_joint_states(self, message):
        positions = dict(zip(message.name, message.position))
        if all(joint in positions and math.isfinite(positions[joint]) for joint in JOINTS):
            self.pose = [positions[joint] for joint in JOINTS]

    def _on_description(self, message):
        self.urdf = message.data

    def _on_feedback(self, message):
        feedback = message.feedback
        stamp = feedback.header.stamp.sec + feedback.header.stamp.nanosec * 1e-9
        if self.first_stamp is None:
            self.first_stamp = stamp
        self.samples.append((
            round(stamp - self.first_stamp, 4),
            round(math.degrees(feedback.desired.positions[self.index]), 4),
            round(math.degrees(feedback.actual.positions[self.index]), 4)))

    def listen(self):
        """
        Wait for a pose newer than this call and for the URDF, WAIT_S at most.

        The pose is listened to for FRESH_S first, so it is not one queued before the call.
        """
        self.pose = None
        start = time.monotonic()
        while time.monotonic() - start < WAIT_S:
            rclpy.spin_once(self, timeout_sec=0.05)
            ready = self.pose is not None and self.urdf is not None
            if ready and time.monotonic() - start >= FRESH_S:
                break

    def execute(self, goal):
        """Send the goal, wait for its end and return the result as text."""
        self.sending = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, self.sending)
        handle = self.sending.result()
        if not handle.accepted:
            self.sending = None
            sys.exit('arm_controller refused the goal')
        waiting = handle.get_result_async()
        rclpy.spin_until_future_complete(self, waiting)
        self.sending = None
        result = waiting.result().result
        if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            return 'SUCCESSFUL'
        return f'{result.error_code} {result.error_string}'

    def cancel(self):
        """
        Ask the controller to cancel the goal that is out.

        Return None if no goal is out, else whether the controller confirmed the cancel.
        """
        if self.sending is None:
            return None
        rclpy.spin_until_future_complete(self, self.sending, timeout_sec=WAIT_S)
        if not self.sending.done():
            return False
        if not self.sending.result().accepted:
            return None
        cancelling = self.sending.result().cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancelling, timeout_sec=WAIT_S)
        return cancelling.done() and bool(cancelling.result().goals_canceling)


def check_target(node, joint, pose, delta_rad):
    """Exit unless the arm is at `pose` (rad), load_relief is off and the move ends inside."""
    node.listen()
    if node.pose is None:
        sys.exit(f'no /joint_states with the six arm joints within {WAIT_S:.0f} s')
    if node.urdf is None:
        sys.exit(f'no /robot_description within {WAIT_S:.0f} s: is the driver launch running?')
    limits, relief = read_description(node.urdf)
    if relief is None or relief.strip() != 'false':
        sys.exit('the driver runs with load_relief on: launch it with load_relief:=false')
    away = [f'J{number} {math.degrees(standing - wanted):+.1f}'
            for number, (standing, wanted) in enumerate(zip(node.pose, pose), start=1)
            if abs(math.degrees(standing - wanted)) > POSE_DEG]
    if away:
        sys.exit(f'more than {POSE_DEG:.0f} deg from --pose ({", ".join(away)} deg): send the '
                 'arm there first, nothing was sent')
    name = JOINTS[joint - 1]
    if name not in limits:
        sys.exit(f'{name} has no <limit> in /robot_description')
    lower, upper = limits[name]
    target = pose[joint - 1] + delta_rad
    if not lower <= target <= upper:
        sys.exit(f'J{joint} would go to {math.degrees(target):+.1f} deg, outside its limits '
                 f'[{math.degrees(lower):+.1f}, {math.degrees(upper):+.1f}]: nothing was sent')


def check_summary():
    """Exit if SUMMARY has the columns of another version of this script."""
    if not os.path.exists(SUMMARY):
        return
    with open(SUMMARY, newline='') as file:
        header = next(csv.reader(file), None)
    if header != SUMMARY_HEADER:
        sys.exit(f'{SUMMARY} has other columns (an older version of this script): move it '
                 'away, nothing was sent')


def save(args, samples, outcome, moves):
    """Write the feedback and the summary lines under log/, and print the summary."""
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    os.makedirs('log', exist_ok=True)
    with open(os.path.join('log', f'joint_step_j{args.joint}_{stamp}.csv'), 'w',
              newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['seconds', 'desired_deg', 'actual_deg'])
        writer.writerows(samples)

    new = not os.path.exists(SUMMARY)
    with open(SUMMARY, 'a', newline='') as file:
        writer = csv.writer(file)
        if new:
            writer.writerow(SUMMARY_HEADER)
        for name, begin_s, end_s, target in moves:
            *numbers, slips = describe_move(samples, begin_s, end_s, end_s + args.hold, target)
            breakaway, peak, rest, overshoot = (text(value) for value in numbers)
            slips = 'none' if slips is None else str(slips)
            print(f'  {name:4}  breakaway {breakaway}  peak {peak}  rest {rest}  '
                  f'overshoot {overshoot}  (deg)  slips {slips}')
            writer.writerow([stamp, args.label, args.joint, args.deg, args.speed, name,
                             breakaway, peak, rest, overshoot, slips, outcome])


def run(node, args):
    """Check the arm is at the pose, ask, send the move and save what came back."""
    delta_rad = math.radians(args.deg)
    pose = [math.radians(value) for value in args.pose]
    check_summary()
    check_target(node, args.joint, pose, delta_rad)
    if not node.client.wait_for_server(timeout_sec=WAIT_S):
        sys.exit(f'{ACTION} is not there: is arm_controller active?')

    standing = math.degrees(node.pose[node.index])
    print(f'J{args.joint} at {standing:+.2f} deg, pose {args.pose[node.index]:+.2f}: to '
          f'{args.pose[node.index] + args.deg:+.2f} at {args.speed} deg/s, hold '
          f'{args.hold:.0f} s, back, hold. Label: {args.label}')
    try:
        input('Bench clear, one person at the plug? Enter sends, Ctrl+C gives up. ')
    except EOFError:
        sys.exit('\nNo terminal to confirm on: nothing was sent.')
    # Nothing was listened to during the question: the pose is read again.
    check_target(node, args.joint, pose, delta_rad)

    # The move out starts where the joint stands, up to POSE_DEG from the pose: its time keeps
    # it at --speed. The move back is --deg.
    out_target = args.pose[node.index] + args.deg
    out_s = abs(out_target - math.degrees(node.pose[node.index])) / args.speed
    back_s = abs(args.deg) / args.speed
    outcome = node.execute(build_goal(pose, node.index, delta_rad, out_s, back_s, args.hold))
    print(f'Result: {outcome}, {len(node.samples)} feedbacks')
    back_begin_s = out_s + args.hold
    save(args, node.samples, outcome,
         (('out', 0.0, out_s, out_target),
          ('back', back_begin_s, back_begin_s + back_s, args.pose[node.index])))


def main():
    """Read the arguments, run, and cancel the goal on Ctrl+C."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('joint', type=int, choices=range(1, 7))
    parser.add_argument('--pose', type=float, nargs=6, required=True,
                        metavar=('J1', 'J2', 'J3', 'J4', 'J5', 'J6'))
    parser.add_argument('--deg', type=float, default=10.0)
    parser.add_argument('--speed', type=float, default=4.5)
    parser.add_argument('--hold', type=float, default=3.0)
    parser.add_argument('--label', default='')
    args = parser.parse_args()
    if not POSE_DEG < abs(args.deg) <= MAX_DEG:
        parser.error(f'--deg is the move, more than {POSE_DEG:.0f} and up to {MAX_DEG:.0f} deg '
                     'either way')
    if not 0.0 < args.speed <= MAX_SPEED_DEG_S:
        parser.error(f'--speed is in deg/s, above 0 and up to {MAX_SPEED_DEG_S:.0f}')
    if args.hold < 1.0:
        parser.error('--hold is at least 1 s: the rest error is read at its end')
    if not all(math.isfinite(value) for value in args.pose):
        parser.error('--pose takes six finite numbers, degrees')

    # Without rclpy's own handler Ctrl+C is a KeyboardInterrupt and the context stays alive,
    # so the goal can still be cancelled.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = JointStep(args.joint - 1)
    try:
        run(node, args)
    except KeyboardInterrupt:
        cancelled = node.cancel()
        if cancelled is None:
            print('\nStopped: no goal is out.')
        elif cancelled:
            print('\nGoal cancelled: arm_controller holds the arm where it is.')
        else:
            print('\nThe cancel was NOT confirmed: watch the arm, use the plug if it moves.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
