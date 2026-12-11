<!--
AI-generated (Claude, Anthropic).
Prompt:
  #200: write the evidence of the tcp check on the arm. tcp sent to one point straight down and
  tilted 30 deg, three repeats, measured on the bench against the J1 axis; compare the T1 to T2
  shift with the 5 mm criterion and with the shift the FK of the measured joints predicts.
-->
# Evidence: the gripper `tcp` on the arm (#200)

## Verdict

PASS. `tcp`, the point between the fingertip pads, was sent to one point with the gripper
straight down (T1) and tilted 30° (T2), three times. On the bench the point between the pads
moved 0.5 to 3.5 mm from T1 to T2, under the 5 mm of the criterion every time. Most of that shift
is the arm stopping short of its joint goals, which the FK of the measured joints predicts
(3.5 to 4.0 mm). The rest averages −0.5 mm and changes sign between runs: no error in the `tcp`
offset shows at the resolution of the tape.

The offset checked is the **estimate from the mesh** (`0 0.070 -0.008` m in `gripper_base`, see
the [urdf README](../../../src/positronic_description/urdf/README.md#tool-centre-point-tcp)).
The calliper measurement of the gripper is left to a later issue.

## Setup

| | |
|---|---|
| Date | 2026-12-11 |
| Arm | myCobot 280 Jetson Nano, gripper closed (the opening `tcp` is defined at) and wrist camera mounted (`mycobot_280_jn_gripper_camera.urdf`: `tcp` at `0 -0.008 0.1205` m from `joint6_flange`) |
| Build | `dev` at a503791, CycloneDDS, `ROS_DOMAIN_ID` 17 |
| Chain | Jetson: `supervised.launch.py` (`idle_park_s` 0, off). Laptop: `move_group.launch.py`, `mission.launch.py`; goals through `/mission/go_to_pose`, mode 0, at the mission's speed (#247) |
| Goals | [`goals.yaml`](goals.yaml): start S (0.16, 0, 0.09) m down; T1 (0.16, 0, 0.04) m down; T2 the same point, tilted 30° about `g_base` y |
| Runner | [`pose_error/tools/run_goals.py`](../pose_error/tools/run_goals.py) of #44, `--platform arm`: each goal from S, a pause at each goal for the measurement, the FK of `tcp` from the averaged `/joint_states` |
| Tool | metric tape, ± 1 mm |
| Recording | `record_session.py --issue 200`, bag `bags/2026-12-11_115637_issue-200` (not in git) |

### How it was measured

- At each stop a square was dropped from the middle of the pads to the bench.
- x: distance from the J1 axis, along `g_base` x. z: height of the pads above the bench.
- y: could not be measured reliably and was typed as 0.0. The one reading taken, run 3 T2, was
  about 3.5 mm off the x axis. The FK says −3.9 mm for that stop, so they agree.
- Three values were typed in cm by mistake (14.8, 14.4, 14.4). They are corrected to mm in the
  CSV (148.0, 144.0, 144.0), confirmed by the operator.

### Why a 30° tilt

The tilt is about `g_base` y, so an error e of the offset along the gripper moves the point on
the bench by about e · sin 30° = e / 2, in x. x is the direction measured.

## Measurement

Data: [`data/2026-12-11_arm.csv`](data/2026-12-11_arm.csv), and the Gazebo run of the same goals
[`data/2026-12-11_gazebo.csv`](data/2026-12-11_gazebo.csv). Millimetres, in `g_base`.

| Run | T1 x, bench | T2 x, bench | Shift T1→T2, bench | T1, FK | T2, FK | Shift T1→T2, FK (x) | Bench minus FK, x |
|---|---|---|---|---|---|---|---|
| 1 | 144.5 | 148.0 | 3.5 | 153.4, −0.3, 37.3 | 155.4, −3.1, 37.6 | 3.5 (2.0) | 1.5 |
| 2 | 144.0 | 146.0 | 2.0 | 153.9, 0.1, 37.6 | 156.0, −3.3, 37.7 | 4.0 (2.2) | −0.2 |
| 3 | 144.0 | 143.5 | 0.5 | 153.0, −1.2, 37.2 | 155.3, −3.9, 37.6 | 3.6 (2.3) | −2.8 |
| Mean | | | 2.0 | | | | −0.5 |

- **Criterion, < 5 mm on the bench:** 3.5 mm at most, on x. With run 3's y reading added
  (3.5 mm, all counted as shift), run 3 is 3.5 mm. Pass in all three runs.
- **Bench minus FK, x:** the shift the `tcp` offset adds on top of where the joints stopped.
  1.5, −0.2 and −2.8 mm, mean −0.5 mm, no consistent sign: tape resolution (± 1 mm a
  reading, ± 1.4 mm on a difference) and placing the square, not the offset.
- **Gazebo** ([`data/2026-12-11_gazebo.csv`](data/2026-12-11_gazebo.csv)): T1 and T2 end 0.09 mm
  apart, both within 0.1 mm and 0.1° of the goal. The model side is consistent.
- All six goals ended OK. T2's IK has the elbow far less folded than T1's (J3 −67° against
  −138°), as `check_goals.py` predicted.

### Seen, not part of #200

- Every stop is about 15 mm short of 160 in x on the bench, and 9 to 10 mm short of the FK
  of the measured joints. It is the same at both orientations, so it is not the `tcp`: the joint
  zeros (J2, #201 PARTIAL, measured in #245), backlash or sag under the gripper. For #44 and #245.
- The FK alone is 5.6 to 6.6 mm from the goal, and 2.2° off in orientation: the joints stop
  short of their goals (`jtc_on_the_arm`).

## Against the acceptance criteria of #200

| Criterion | Status |
|---|---|
| `tcp` link in the gripper URDFs, SRDF tip at `tcp` | done, #233 |
| Offset measured with a calliper | left to a later issue |
| On the arm: same point at two orientations, < 5 mm | done: 0.5 to 3.5 mm over 3 runs |

## Safety

- The arm moved only through the mission node at its speed (#247), under the safety supervisor.
- Bench clear, one person with a hand on the plug, the supervisor activated last.
- `idle_park_s` stayed 0, so no park could start during the measuring pauses.
- No code, limit or speed was changed for this run.

## Run it again

```bash
python3 docs/03_verification/pose_error/tools/check_goals.py --goals docs/03_verification/tcp_on_the_arm/goals.yaml
python3 docs/03_verification/pose_error/tools/run_goals.py --platform gazebo \
  --goals docs/03_verification/tcp_on_the_arm/goals.yaml --out docs/03_verification/tcp_on_the_arm/data/<date>_gazebo.csv
python3 docs/03_verification/pose_error/tools/run_goals.py --platform arm \
  --goals docs/03_verification/tcp_on_the_arm/goals.yaml --out docs/03_verification/tcp_on_the_arm/data/<date>_arm.csv
```

The launch and activation steps are in [`pose_error/README.md`](../pose_error/README.md) (Gazebo)
and the [bringup README](../../../src/positronic_bringup/README.md#real-arm-under-the-safety-supervisor)
(arm).
