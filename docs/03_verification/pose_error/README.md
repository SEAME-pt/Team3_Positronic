# Pose error: 20 Cartesian goals through MoveIt, in Gazebo and on the arm

Verification for #44 (epic #15). Deliverable: *Cartesian goal pose through MoveIt 2, in
simulation and on hardware, with the pose error reported*.

**What is measured:** how far `tcp`, the point between the fingertip pads (#200), ends from where
each pose goal asked: position error in mm, orientation error in degrees. Only where the move ends
counts. How the joints move along the way is #53.

Two parts:

| Part | What | Status |
|---|---|---|
| 1 | The 20 goals, the tools, the run in **Gazebo** | Done: Gazebo run on 2026-12-09, 20 of 20 goals OK |
| 2 | The run on the **arm**, with an external measurement (ruler or caliper), recorded with #128 | Not started |

## What the model is

| Needs | In `dev` | What it means here |
|---|---|---|
| #200, `tcp` | ✅ #233 | `tcp` is the tip of the `arm` group: the point every goal places |
| #201, joint zeros | ✅ #246, PARTIAL | The zeros were checked by eye only, so **no URDF was changed: the model has the factory zeros**. J2 looked a little off. The measured correction is #245 (M2) |
| #160, servo gains | ✅ #242 | Written by the driver at activate: on the arm only (part 2) |

In Gazebo the joint zeros do not matter: the simulated arm is built from the same URDF, so its
zeros are the model's by construction. On the arm (part 2) a wrong zero shows in the external
measurement only, not in the FK of the joints.

## The 20 goals

All in `g_base`, all placing `tcp`, listed in [`goals.yaml`](goals.yaml). The same file runs in
Gazebo and on the arm. **Every goal is approached from the start pose S**: the runner sends S,
then the goal, then S, then the next goal. So each goal has the same history (where a joint
stops depends on the side it comes from, see `sim_to_real_v1.md`).

Three orientations, so the orientation error is not measured on one orientation only (the third
only for the goal of #53 that needs it):

| Name | Quaternion (x, y, z, w) | What it is |
|---|---|---|
| `forward` | 0, 0.70711, 0, 0.70711 | 90° about y: the gripper horizontal, approaching along `g_base` +x. The fixed orientation of `go_to_point.py` (#207). |
| `down` | 1, 0, 0, 0 | 180° about x: the gripper pointing down at the bench. |
| `down_60` | 0.86603, 0.5, 0, 0 | Pointing down like `down`, turned 60° about the vertical. Only G14, from #53. |

| Goal | x, y, z (m) | Orientation | Where |
|---|---|---|---|
| S | 0.264, −0.022, 0.220 | forward | Start pose of every goal: the jog zero of `go_to_point.py`, the `NEAR_POSE` of `test_mission_chain.py` |
| G01 | 0.260, −0.100, 0.120 | forward | outer row, low, right |
| G02 | 0.260, 0.000, 0.120 | forward | outer row, low, centre |
| G03 | 0.260, 0.100, 0.120 | forward | outer row, low, left |
| G04 | 0.260, −0.100, 0.240 | forward | outer row, high, right |
| G05 | 0.260, 0.000, 0.240 | forward | outer row, high, centre |
| G06 | 0.260, 0.100, 0.240 | forward | outer row, high, left |
| G07 | 0.200, −0.100, 0.120 | forward | inner row, low, right |
| G08 | 0.200, 0.100, 0.120 | forward | inner row, low, left |
| G09 | 0.200, −0.100, 0.240 | forward | inner row, high, right |
| G10 | 0.200, 0.100, 0.240 | forward | inner row, high, left |
| G11 | 0.300, −0.020, 0.180 | forward | far reach |
| G12 | 0.260, −0.050, 0.180 | forward | middle height, between the low and high rows (moved, see below) |
| G13 | 0.120, −0.100, 0.070 | down | near the bench, near, right |
| G14 | 0.085, 0.147, 0.070 | down_60 | **#53 G2 `left_low`**: J1 turns about 60°, all joints move |
| G15 | 0.190, −0.130, 0.070 | down | **#53 G3 `right_reach`**: arm about 85 % stretched, J2 and J3 carry the most load |
| G16 | 0.190, 0.100, 0.070 | down | near the bench, far, left |
| G17 | 0.120, −0.100, 0.130 | down | higher, near, right |
| G18 | 0.120, 0.100, 0.130 | down | higher, near, left |
| G19 | 0.190, −0.100, 0.130 | down | higher, far, right |
| G20 | 0.200, 0.000, 0.100 | down | **#53 G1 `front_mid`**: small, easy move |

**How they were chosen.** Spread over the part of the work box the arm reaches: x 0.085 to 0.30 m,
y −0.13 to 0.15 m, z 0.07 to 0.24 m, all inside the planning scene (`planning_scene.yaml`, box
x and y ±0.32 m, bench top at z −0.005 m). The `forward` goals sit where a horizontal gripper
reaches; the `down` goals nearer the base, where a vertical one does. There is no `forward` goal
at x 0.20, y 0: it has no IK solution with this orientation.

`tools/check_goals.py` checked them offline, from the URDF the launches use
(`mycobot_280_jn_gripper_camera.urdf`): an IK solution inside the joint limits, the joint origins
from the elbow to `tcp` inside the box and at least 40 mm above the bench, and not near a
singularity (smallest singular value of the Jacobian at least 0.03, see below). All 21 poses
pass:

| Goal | Position (m) | Orientation | OK | IK solution, J1..J6 (deg) | Lowest origin above bench (mm) | Closest to a limit (deg) | Smallest singular value |
|---|---|---|---|---|---|---|---|
| S | 0.264, -0.022, 0.220 | forward | yes | 131, -11, 103, 88, -49, -135 | 194 | 37 | 0.044 |
| G01 | 0.260, -0.100, 0.120 | forward | yes | 106, 37, 113, 30, -74, -135 | 125 | 37 | 0.052 |
| G02 | 0.260, 0.000, 0.120 | forward | yes | 142, 27, 142, 11, -38, -135 | 125 | 8 | 0.038 |
| G03 | 0.260, 0.100, 0.120 | forward | yes | 76, -41, -104, -35, -104, -135 | 125 | 45 | 0.054 |
| G04 | 0.260, -0.100, 0.240 | forward | yes | 106, 10, 70, 100, -74, -135 | 194 | 45 | 0.041 |
| G05 | 0.260, 0.000, 0.240 | forward | yes | 142, -14, 93, 100, -38, -135 | 194 | 26 | 0.041 |
| G06 | 0.260, 0.100, 0.240 | forward | yes | -158, 18, 61, 102, 22, -135 | 194 | 10 | 0.038 |
| G07 | 0.200, -0.100, 0.120 | forward | yes | 69, 28, 139, 14, -111, -135 | 125 | 11 | 0.041 |
| G08 | 0.200, 0.100, 0.120 | forward | yes | 107, -32, -127, -21, -73, -135 | 125 | 23 | 0.048 |
| G09 | 0.200, -0.100, 0.240 | forward | yes | 69, -11, 91, 100, -111, -135 | 194 | 44 | 0.043 |
| G10 | 0.200, 0.100, 0.240 | forward | yes | 107, 1, -83, -99, -73, -135 | 194 | 45 | 0.047 |
| G11 | 0.300, -0.020, 0.180 | forward | yes | 146, 16, 99, 65, -34, -135 | 185 | 22 | 0.053 |
| G12 | 0.260, -0.050, 0.180 | forward | yes | 117, -2, 121, 62, -63, -135 | 185 | 29 | 0.046 |
| G13 | 0.120, -0.100, 0.070 | down | yes | -18, -114, 130, -106, -0, -153 | 75 | 20 | 0.060 |
| G14 | 0.085, 0.147, 0.070 | down_60 | yes | 80, -115, 125, -99, -0, -115 | 75 | 25 | 0.063 |
| G15 | 0.190, -0.130, 0.070 | down | yes | -20, -109, 79, -60, -0, -155 | 75 | 25 | 0.050 |
| G16 | 0.190, 0.100, 0.070 | down | yes | 44, -114, 98, -74, -0, -91 | 75 | 26 | 0.058 |
| G17 | 0.120, -0.100, 0.130 | down | yes | -18, -81, 102, -111, -0, -153 | 135 | 27 | 0.061 |
| G18 | 0.120, 0.100, 0.130 | down | yes | 63, -78, 106, -118, -0, -72 | 135 | 32 | 0.062 |
| G19 | 0.190, -0.100, 0.130 | down | yes | -12, -82, 66, -74, -0, -147 | 135 | 33 | 0.044 |
| G20 | 0.200, 0.000, 0.100 | down | yes | 17, -99, 95, -86, -0, -118 | 105 | 41 | 0.058 |

This is one solution per goal, the one closest to the start's. MoveIt's KDL may find another,
and the meshes are not checked here: the Gazebo run is the real check. A goal MoveIt refuses in
Gazebo (`REJECTED`) is replaced before part 2, in `goals.yaml` and in both tables, and the check
is run again.

**G12 was moved.** It was at (0.230, −0.050, 0.180), forward, and MoveIt REJECTED it in the
first Gazebo run (2026-12-09). Every IK solution there is near a singularity: smallest singular
value of the Jacobian 0.011 to 0.022, against 0.036 to 0.063 for the 19 goals that passed. It
sits at the edge of the hole at x 0.20, y 0, where the `forward` orientation has no solution.
Near a singularity KDL, which follows the Jacobian with 50 ms a try, does not converge.
`check_goals.py` now refuses a goal under 0.03; the old G12 fails it. The new G12 is 30 mm
further out, at (0.260, −0.050, 0.180), with 0.046.

**Shared with #53.** G20, G14 and G15 are the three goals of #53 (sim-to-real report final),
agreed with its team so both issues measure the same poses and can compare their results: #53
looks at how the joints move on the way, #44 at where `tcp` ends. They are marked `shared` in
`goals.yaml`, and the table of `pose_error.py` shows them as `G20 (#53 G1 front_mid)` and so on.
Do not change them without #53. They replace three `down` goals of the first list (G14 at
0.12, 0.10, 0.07; G15 at 0.19, −0.10, 0.07; G20 at 0.15, 0, 0.10), the closest to them, so the list
stays at 20.

## Method

The error of a goal is between the goal pose and where `tcp` ended:

- **Position error:** distance between the two points, mm.
- **Orientation error:** angle of the rotation from the goal orientation to the reached one, deg
  (the angle of q_goal⁻¹·q_reached; q and −q count as the same orientation).

In Gazebo the end pose is the **FK of the Gazebo joints**: MoveIt's `/compute_fk` for `tcp`, from
`/joint_states` averaged over 1 s, 3 s after the goal ends OK. It uses the model `move_group`
has loaded, the same one Gazebo simulates, so it is where `tcp` really is in the simulation.

What is left in Gazebo is MoveIt's own error: the IK tolerance and where the trajectory ends. The
joints end at their goal there (0.00° final error in
[`moveit_on_the_arm`](../moveit_on_the_arm/README.md)), so the Gazebo error is expected near 0.
It is the reference for part 2: on the arm each joint keeps a rest error after a move (0.5 to
1.5° per joint with the factory gains, up to 2.7° on J4 with the gripper, #33; the gains of
#160 change it), and 1.5° on J2 is already about 8 mm at a `tcp` 0.30 m from J2's axis.

## Results in Gazebo

20 of 20 goals ended OK. Output of `tools/pose_error.py --goals goals.yaml --gazebo
data/2026-12-09_gazebo.csv`:

| Goal | Position (m) | Orientation | Gazebo pos (mm) | Gazebo ori (deg) |
|---|---|---|---|---|
| G01 | 0.260, -0.100, 0.120 | forward | 0.1 | 0.08 |
| G02 | 0.260, 0.000, 0.120 | forward | 0.1 | 0.06 |
| G03 | 0.260, 0.100, 0.120 | forward | 0.1 | 0.08 |
| G04 | 0.260, -0.100, 0.240 | forward | 0.0 | 0.06 |
| G05 | 0.260, 0.000, 0.240 | forward | 0.0 | 0.07 |
| G06 | 0.260, 0.100, 0.240 | forward | 0.1 | 0.07 |
| G07 | 0.200, -0.100, 0.120 | forward | 0.1 | 0.05 |
| G08 | 0.200, 0.100, 0.120 | forward | 0.1 | 0.04 |
| G09 | 0.200, -0.100, 0.240 | forward | 0.1 | 0.08 |
| G10 | 0.200, 0.100, 0.240 | forward | 0.1 | 0.06 |
| G11 | 0.300, -0.020, 0.180 | forward | 0.1 | 0.04 |
| G12 | 0.260, -0.050, 0.180 | forward | 0.1 | 0.04 |
| G13 | 0.120, -0.100, 0.070 | down | 0.1 | 0.07 |
| G14 (#53 G2 left_low) | 0.085, 0.147, 0.070 | down_60 | 0.1 | 0.05 |
| G15 (#53 G3 right_reach) | 0.190, -0.130, 0.070 | down | 0.1 | 0.07 |
| G16 | 0.190, 0.100, 0.070 | down | 0.1 | 0.05 |
| G17 | 0.120, -0.100, 0.130 | down | 0.1 | 0.06 |
| G18 | 0.120, 0.100, 0.130 | down | 0.1 | 0.04 |
| G19 | 0.190, -0.100, 0.130 | down | 0.1 | 0.06 |
| G20 (#53 G1 front_mid) | 0.200, 0.000, 0.100 | down | 0.0 | 0.08 |
| **Mean** |  |  | 0.1 | 0.06 |
| **Max** |  |  | 0.1 | 0.08 |

**Findings**

- **20 of 20 goals OK**, after G12 was moved out of a near-singular spot (above). The first
  G12 was the only goal MoveIt refused.
- **Position error: mean 0.1 mm, max 0.1 mm. Orientation error: mean 0.06°, max 0.08°.** Every
  goal is within 0.1 mm and 0.08° of where it asked: `tcp` ends where the goal is, to the
  resolution of the table.
- **No goal stands out.** The `forward` and the `down` goals, near the bench or high, near the
  base or at far reach (G11), and the three goals shared with #53 all end within the same
  hundredths. In simulation the pose error does not depend on where the goal is.
- **What is left is MoveIt's own residue:** the tolerance of the IK solution and where the
  simulated joints stop. It is the reference for part 2: on the arm each joint keeps a rest
  error of 0.5 to 2.7° (#33), tens of times larger than the 0.06° here, so the arm's error will
  come from the joints and the model, not from the planning.

## Configuration of the Gazebo run

| | |
|---|---|
| Date, who | 2026-12-09, Leandro|
| Velocity scaling | 0.3 (`default_velocity_scaling_factor` at the time of the run. It is 1.0 on dev since #247) |
| Runner | `run_goals.py --platform gazebo`, `--settle 3 --average 1` |
| Interface, domain | CycloneDDS on `lo` (`POSITRONIC_DDS_INTERFACE=lo`), `ROS_DOMAIN_ID=42`: isolated from the arm |
| CSV | [`data/2026-12-09_gazebo.csv`](data/2026-12-09_gazebo.csv) |
| How the run went | Three runs into the same CSV: G01 to G04; G05 to G20 after the laptop suspended (the runner stopped on a `/compute_fk` timeout before writing G05: no row lost or doubled); G12 again after it was moved. The mission was left STOPPED by the suspend and was reset (`/mission/reset`) before the last run. The CSV keeps the REJECTED row of the first G12; `pose_error.py` uses the last row of each goal. |

## How to run

Every terminal is a `make shell`, and in each one, before anything else:

```bash
export POSITRONIC_DDS_INTERFACE=lo   # CycloneDDS (#231) on loopback: Gazebo needs no network
export ROS_DOMAIN_ID=<a domain of your own, not 17>   # 17 is the arm's
source install/setup.bash
```

Both can go in `.env` instead (read when the container starts). Without the interface every node
dies at start-up with `rmw_create_node: failed to create domain`. All terminals need the same two
values, or they do not see each other.

### 0. Offline check (no ROS), after any change to `goals.yaml` or the URDF

```bash
python3 docs/03_verification/pose_error/tools/check_goals.py
python3 docs/03_verification/pose_error/tools/run_goals.py --dry-run
```

### 1. Gazebo

```bash
# terminal 1: Gazebo, RViz, move_group
ros2 launch positronic_moveit_config gazebo_moveit.launch.py
# terminal 2
ros2 launch positronic_bringup mission.launch.py use_sim_time:=true
# terminal 3
ros2 lifecycle set /mission_node configure
ros2 lifecycle set /mission_node activate
python3 docs/03_verification/pose_error/tools/run_goals.py --platform gazebo \
  --out docs/03_verification/pose_error/data/YYYY-MM-DD_gazebo.csv
```

The runner prints each move and writes one row per goal. Rows are appended: a stopped run goes on
with `--only G07,G08,...`, and a goal run twice keeps its last row. A REJECTED goal is written and
the run goes on; a result that needs `/mission/reset` (ERROR, CANCELED, STOPPED) stops the run.
Ctrl-C cancels the current goal. Do not let the laptop suspend during a run.

If a goal ends `NOT_ACCEPTED`, the mission terminal says why on a `Rejected, ...` line. Most
often the arm is not IDLE (state 3 is STOPPED, 4 is ERROR):

```bash
ros2 topic echo /mission/heartbeat --qos-reliability best_effort --field state --once   # 0 = IDLE
ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"
```

### 2. The table

```bash
cd docs/03_verification/pose_error
python3 tools/pose_error.py --goals goals.yaml --gazebo data/YYYY-MM-DD_gazebo.csv
```

Only the columns of the CSV files given are in the table: part 2 adds `--arm` and its columns.

## Part 2: on the arm

Not in this part. It adds the arm run with the same `goals.yaml` and the same runner
(`--platform arm`, which pauses at each goal for the measurement), the external measurement and
its uncertainty, the recording with #128, and the arm columns of the table: position from the
ruler or caliper, and from the FK of the measured joints, orientation from the FK.

## Files

| File | What it is |
|---|---|
| `goals.yaml` | The start pose and the 20 goals, 3 of them shared with #53 |
| `tools/check_goals.py` | Offline check of the goals from the URDF: IK within the limits, joint origins in the box (numpy, no ROS) |
| `tools/run_goals.py` | Sends the goals through `/mission/go_to_pose`, writes one CSV row per goal (needs ROS) |
| `tools/pose_error.py` | The errors and the table from the CSV files (no ROS) |
| `tools/test_pose_error.py`, `tools/test_check_goals.py` | Unit tests: `python3 -m pytest docs/03_verification/pose_error/tools` |
| `data/` | Made by the runner: the CSV files of the runs (small, in git) |
