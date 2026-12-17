<!--
AI-generated (Claude, Anthropic), from the data of the session.
Prompt: "Check the bag, the csv and if they are correct, write the README" (#285: the protocol,
the drop and jump tables, the get_angles rate and the go / no-go for #286, from
data/teach_by_hand.csv, data/teach_by_hand_rate.csv and the session bag).
-->
# Evidence: release, move by hand, lock again (#285)

## Verdict

**GO for #286.** The supervisor's activate locked the arm with a jump of 0.00 deg on every
joint in all 3 tries, below the 1 deg limit and below one step of the servo reading
(360/4096 = 0.088 deg). `focus_all_servos` and `send_angles` (speed 30) also stayed at 0.00,
in 3 tries each.

## Setup

| | |
|---|---|
| Date | 2026-12-17 |
| Arm | myCobot 280 Jetson Nano, gripper and wrist camera mounted |
| People | 2: one with two hands on the links, one at the plug |
| Start pose of every try | near home: J1 −1 to 5, J2 −5 to 4, J3 0 to 10, J4 26 to 39, J5 −2 to 9, J6 39 to 84 deg (each row of the CSV logs its own) |
| pymycobot tries | [`release_by_hand.py`](../../../scripts/touch_by_hand/release_by_hand.py) on the Jetson, driver stopped, `/dev/ttyTHS1` at 1 Mbaud |
| Activate tries | `supervised.launch.py` on the Jetson; `move_group` and `mission.launch.py` on a laptop over Wi-Fi, `ROS_DOMAIN_ID` 17; [`activate_jump.py`](../../../scripts/touch_by_hand/activate_jump.py) on the Jetson |
| Pose check | `valid_angles()` in [`teach_check.py`](../../../scripts/touch_by_hand/teach_check.py): 6 finite numbers inside the URDF limits, tested in CI ([`test_teach_check.py`](../../../scripts/touch_by_hand/test_teach_check.py)) |
| Session | `bags/2026-12-17_111714_issue-285` (recorded on the laptop, 11:17 to 12:09, not in git). The 3rd tries of `focus_all_servos` and `send_angles` (12:23 and 12:24) came after it; pymycobot tries put nothing on ROS anyway, their evidence is the CSV |
| Raw data | [`data/teach_by_hand.csv`](data/teach_by_hand.csv), [`data/teach_by_hand_rate.csv`](data/teach_by_hand_rate.csv) |

## Protocol

For #286 and anyone who releases the servos by hand:

1. Release only at the start pose, with two hands on the arm, and another person at the plug.
2. Hold the arm by its links, never by the camera, its mount or the gripper: the hand-eye
   calibration of #281 depends on them.
3. Release with pymycobot, with the driver stopped. The driver holds the serial port, and a
   driver that runs while the arm is moved by hand can resume its old target: on 10 Dec, J6
   moved 16.1 deg that way (`../pose_error/README.md`).
4. To measure the drop, keep your hands under the arm, without holding it.
5. End every try with the arm put back at the start pose by hand, then locked.
6. Lock with `focus_all_servos`, or with `send_angles` at speed 30 or less (ADR 0008) and only
   to the 6 angles just read, after `valid_angles()` accepted them. Nothing else is ever sent.
7. To lock with the supervisor, start the driver only after the release, with the arm held.
   Start `activate_jump.py` while the supervisor is STOPPED, then run
   `ros2 lifecycle set /safety_supervisor activate`. A new try needs the whole cycle again:
   stop the mission node, `move_group` and the driver, release, move, start again.
8. Record the session with `record_session.py`.

**Not the rest pose.** The issue asks to release at the rest pose. At the rest pose J3 sits
close to its −150 deg limit, and putting the arm back there by hand easily goes past it: once
it read J3 −152.49 deg. Past the limit, `valid_angles()` refuses the pose, so nothing is
released, and the driver refuses to activate (#34, `positronic_hardware.cpp:513`). The tries
started near home instead, where every joint is far from its limits.

## Drop on release

The drop is the last valid reading in the 3 s after the release, minus the pose before it, in
degrees. 3 tries each, damped and undamped alternated.

| Try | Release | J2 | J3 |
|---|---|---|---|
| 1 | damped, `release_all_servos()` | −9.22 | −0.27 |
| 1 | undamped, `release_all_servos(1)` | +3.17 | +0.27 |
| 2 | damped | +0.87 | 0.00 |
| 2 | undamped | +2.54 | 0.00 |
| 3 | damped | +0.44 | +1.67 |
| 3 | undamped | −2.71 | +1.49 |
| **Largest \|drop\|** | damped / undamped | **9.22 / 3.17** | **1.67 / 1.49** |

Near home, the arm stands almost upright, so gravity pulls little on J2 and J3. The drops are
a few degrees, in both directions, and do not separate damped from undamped. The operator
felt no difference between the two either. The wrist moved
more than J2 and J3: up to 16 deg on J6 and 11.5 deg on J4 (CSV). pymycobot's docstring says
the default `release_all_servos()` damps and `release_all_servos(1)` does not. Near home
neither the numbers nor the hands could tell.

## Jump on lock

The largest distance of each joint from the pose before the lock, over 2 s
(`focus_all_servos`, `send_angles`, read with pymycobot) or 3 s (activate, from
`/joint_states`), in degrees.

| Way | Tries | J1 | J2 | J3 | J4 | J5 | J6 | Largest |
|---|---|---|---|---|---|---|---|---|
| `focus_all_servos` | 3 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| `send_angles`, speed 30 | 3 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| Supervisor's activate | 3 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |

The bag gives the same result independently. For each activate: STOPPED, then RESUMING, then
MONITORING within 0.24 s. Each window had 88 to 90 poses at 30 Hz, all equal to the pose
before. The readings were live: the pose before the lock changed from try to try (J6 58.35,
58.09, 83.58 deg), and in one driver run, with the arm moved, `/joint_states` varied by up to
1.67 deg.

Every activate ended with a halt `HEARTBEAT_LOST` at 12:04:27, 12:07:29 and 12:09:23. That is
the Ctrl+C on the mission node at the end of the try, after the watch window. The arm did not
move then either: 0.00 up to 3 s after each halt.

## `get_angles` rate, servos released

| Duration | Requests | Valid per second | Failed |
|---|---|---|---|
| 10.01 s | 1305 | 130.43 | 0 |

At 130 readings per second with no failure, pymycobot can follow an arm moved by hand.
#286's recording does not need to slow down for the link.

## Rows not counted

`data/teach_by_hand.csv` is kept raw. Three rows come from before this session, at the folded
rest pose: drop damped 2026-12-16T17:37:06, 2026-12-16T17:37:39 and 2026-12-17T10:49:44. They
started near the J3 limit, and their tries could not be finished: after the release, readings
past −150 deg were refused. They are not counted above.

The bag also holds a fourth activate, at 11:53:47, before `activate_jump.py` ran. The arm had
not been released before it. It has no CSV row and does not count, though its jump is 0.00
too.

## Go / no-go for #286

**GO.** The supervisor's activate jumped 0.00 deg on every joint, in 3 of 3 tries, against a
limit of 1 deg. #286 can lock the arm again with the supervisor's activate, with the driver
started after the release (protocol step 7).

## Reproduce

On the Jetson (`make nano-shell`, extra shells with
`ssh -t nano docker exec -it positronic-arm bash`), from `/ws`:

```bash
ros2 run positronic_bringup record_session.py --issue 285 --who <you> --what "release and lock, #285"
python3 scripts/touch_by_hand/release_by_hand.py drop --damped --try 1      # and --undamped, tries 1 to 3
python3 scripts/touch_by_hand/release_by_hand.py lock --way focus_all_servos --try 1
python3 scripts/touch_by_hand/release_by_hand.py lock --way send_angles --try 1
python3 scripts/touch_by_hand/release_by_hand.py rate --seconds 10 --try 1
```

The activate tries are listed step by step at the top of `activate_jump.py`. Without the arm,
`supervised.launch.py backend:=fake` gives a jump of 0.00. The pose check runs in CI:
`python3 -m pytest -q scripts`.

## Safety

The servos were released only with the arm held by one person, and the other at the plug.
`send_angles` received only the 6 angles just read, after `valid_angles()` accepted them, at
speed 30. The driver was started after each release, never while the arm was moved by hand.
Each try ended with the arm locked.
