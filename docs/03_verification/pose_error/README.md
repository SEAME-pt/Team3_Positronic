# Pose error: 20 Cartesian goals through MoveIt, in Gazebo and on the arm

Verification for #44 and #250 (epic #15). Deliverable: *Cartesian goal pose through MoveIt 2, in
simulation and on hardware, with the pose error reported*.

**What is measured:** how far `tcp`, the point between the fingertip pads (#200), ends from where
each pose goal asked: position error in mm, orientation error in degrees. Only where the move ends
counts. How the joints move along the way is #53.

Two issues, two runs:

| Issue | What | Status |
|---|---|---|
| #44 | The 20 goals, the tools, the run in **Gazebo** | Done: 2026-12-09, 20 of 20 goals OK |
| #250 | **10 of the 20 goals on the arm**, with an external measurement (ruler), recorded with #128 | Done: 2026-12-10, 10 of 10 goals OK |

**In short:** in Gazebo `tcp` ends within 0.1 mm and 0.08° of every goal. On the arm the FK of
the measured joints puts it 6 mm from the goal on average, with 2° of orientation error. The
ruler gave about 1 to 2 cm, a **preliminary, improvised measurement** (see "How to use these
numbers" below). The arm run also found that J5 lags and overheats with the gripper.

## What the model is

| Needs | In `dev` | What it means here |
|---|---|---|
| #200, `tcp` | ✅ #233 | `tcp` is the tip of the `arm` group: the point every goal places |
| #201, joint zeros | ✅ #246, PARTIAL | The zeros were checked by eye only, so **no URDF was changed: the model has the factory zeros**. J2 looked a little off. The measured correction is #245 (M2) |
| #160, servo gains | ✅ #242, start forces of #232 | Written by the driver at activate: on the arm only |
| #232, MoveIt speed | ✅ #247 | Goals run at up to 15°/s per joint, velocity scaling 1.0 (it was 0.3, 4.5°/s, in the Gazebo run). **The arm run used 0.5**: see below |

In Gazebo the joint zeros do not matter: the simulated arm is built from the same URDF, so its
zeros are the model's by construction. On the arm a wrong zero shows in the external
measurement only, not in the FK of the joints (both the goal and the reading go through the same
zero). Only an external measurement precise enough to see a degree at a joint could show it;
the improvised one of #250 is not (see "How to use these numbers").

The speed does not change where a goal ends in Gazebo (the joints end at the goal), so the
Gazebo run at 0.3 stays the reference. **On the arm the run used scaling 0.5 (7.5°/s)**, set
for the session in `joint_limits.yaml` and not committed: at 1.0 the first move aborted, J5
lagging 5.3° behind its trajectory against a path tolerance of 5° (`PATH_TOLERANCE_VIOLATED`).
The speed changes how the arm gets there, not where a goal ends, which is what is measured.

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
Gazebo (`REJECTED`) is replaced before the arm run, in `goals.yaml` and in both tables, and the check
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

### In Gazebo

The end pose is the **FK of the Gazebo joints**: MoveIt's `/compute_fk` for `tcp`, from
`/joint_states` averaged over 1 s, 3 s after the goal ends OK. It uses the model `move_group`
has loaded, the same one Gazebo simulates, so it is where `tcp` really is in the simulation.

What is left in Gazebo is MoveIt's own error: the IK tolerance and where the trajectory ends. The
joints end at their goal there (0.00° final error in
[`moveit_on_the_arm`](../moveit_on_the_arm/README.md)), so the Gazebo error is expected near 0.
It is the reference for the arm: on the arm each joint keeps a rest error after a move (0.5 to
1.5° per joint with the factory gains, up to 2.7° on J4 with the gripper, #33; the gains of
#160 change it), and 1.5° on J2 is already about 8 mm at a `tcp` 0.30 m from J2's axis.

### On the arm

| | Position | Orientation |
|---|---|---|
| The result | FK of the measured joints | FK of the measured joints |
| Shown next to it | External: ruler, in `g_base` (preliminary, see "How to use these numbers") | |

The FK is the same as in Gazebo (`/compute_fk` of `/joint_states` averaged over 1 s, 3 s after
OK). It sees only the joint error: where each servo stopped against where MoveIt sent it. An
external measurement also sees what the model gets wrong: link lengths, the factory joint zeros
(#201), the `tcp` offset, which is still an estimate from the mesh (#200). With an external
measurement precise enough, the two position columns side by side would show how much of the
error is which; the improvised one of #250 cannot (see "How to use these numbers").

**Orientation from the FK, not measured.** With a ruler or a caliper the orientation cannot be
read to better than a few degrees, more than the 0.5 to 2.7° rest error per joint it should
show. So the arm's orientation column shows the joint part only, not model errors.

Not the camera: it is not calibrated in M1.

**What to expect.** In Gazebo the error is 0.1 mm. On the arm each joint keeps its rest error
(#33), and a few tenths of a degree at J2 or J3 move `tcp` by millimetres. Expect a few
millimetres to about a centimetre, more where the arm is stretched out (G11, G15). That is not a
failure: it is the number this part measures.

## The external measurement on the arm (#250)

Improvised material: a grid sheet taped on the bench and a ruler.

### The frame on the bench

`g_base`, where the goals are, is the base of the arm: its origin is the **centre of the base's
footprint, on the bench top** (the base mesh spans x ±55 mm, y ±75 mm). Its x is the side the
arm reaches at S, its y is to the left looking along x, its z is up.

- **The sheet** touches the front edge of the base, its lines parallel to the base's edges. On
  it, x is read from that edge: g_base x is the reading **plus 55 mm** (the model's half
  footprint; the base was not measured).
- **y = 0** is a line drawn on the sheet from the middle of the base's front edge, straight
  ahead. Left of it (looking along x) is +.
- **z** is read with the ruler standing on the bench: the base stands on it, g_base z = 0.
- **The sign of x** was checked at S: the arm points over the sheet.

### What was read

At each goal the runner held the arm and asked for the measurement; the reading was typed as
read: **x from the sheet's edge (without the 55 mm), and every coordinate at the end of the
fingertips**, not between the pads, with the gripper closed (−0.7400 rad read back). Readings
were in steps of 5 mm.

`tools/correct_readings.py` turns them into `tcp` in `g_base`, the same way for every goal:

- x + 55 mm;
- the fingertip end is **18 mm beyond `tcp` along the approach axis** (`tcp` z), from the
  gripper's collision meshes, closed: 18.2 mm (`gripper_left1`) and 18.6 mm (`gripper_right1`).
  So 18 mm is taken back along each goal's approach axis: along −x for the `forward` goals
  (the tip is in front of `tcp`), along +z for the `down` goals (the tip is below `tcp`).

The 5 `forward` goals support the second correction: before it, their x was 5 to 25 mm, on
average 15 mm, beyond the goal, about the 18 mm of the tip.

The readings as typed are kept in `data/2026-12-10_arm_readings.csv`; the corrected file is
`data/2026-12-10_arm.csv`, made with:

```bash
python3 tools/correct_readings.py --goals goals.yaml --unreliable G14 \
  data/2026-12-10_arm_readings.csv data/2026-12-10_arm.csv
```

**G14 has no external measurement.** It is at the side of the base, 30 mm from the sheet's
edge, where this method cannot give a reliable reading. Its two readings disagree by 40 to
50 mm, while the FK of the joints puts the arm at the same place both times (y 141.0 and
141.3 mm, z 67.2 and 64.4 mm). A limit of the method, not of the arm: `--unreliable G14` leaves
its external reading out, its FK columns stay. Both rows are in the readings file.

### Uncertainty

Estimated, **not measured**: the repeatability (S measured several times by two people) was
not done.

| Source | Estimate |
|---|---|
| Reading, in steps of 5 mm | ± 2.5 mm |
| Placing the square at the fingertip end, by eye | ± 2 to 3 mm |
| The sheet's origin and axes against the base (not measured; the 55 mm is the model's) | a few mm, and a rotation of 1° moves x and y by 4 mm at 0.25 m |
| The 18 mm of the tip (from the mesh; `tcp` is itself an estimate, #200) | ± 2 mm |
| **Together** | **about ± 5 mm, and up to ± 10 mm on the far goals** |

So an external error under about 5 mm cannot be told apart from 0. S, read once while setting
up (x 265, y −20, z 220 mm with the 55 mm added, for a goal at 264, −22, 220), is not used: it
is not known whether that reading was at the fingertips or between the pads.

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
  simulated joints stop. It is the reference for the arm: on the arm each joint keeps a rest
  error of 0.5 to 2.7° (#33), tens of times larger than the 0.06° here, so the arm's error will
  come from the joints and the model, not from the planning.

## Configuration of the Gazebo run

| | |
|---|---|
| Date, who | 2026-12-09, Leandro |
| Velocity scaling | 0.3 (`default_velocity_scaling_factor` at the time of the run. It is 1.0 on dev since #247) |
| Runner | `run_goals.py --platform gazebo`, `--settle 3 --average 1` |
| Interface, domain | CycloneDDS on `lo` (`POSITRONIC_DDS_INTERFACE=lo`), `ROS_DOMAIN_ID=42`: isolated from the arm |
| CSV | [`data/2026-12-09_gazebo.csv`](data/2026-12-09_gazebo.csv) |
| How the run went | Three runs into the same CSV: G01 to G04; G05 to G20 after the laptop suspended (the runner stopped on a `/compute_fk` timeout before writing G05: no row lost or doubled); G12 again after it was moved. The mission was left STOPPED by the suspend and was reset (`/mission/reset`) before the last run. The CSV keeps the REJECTED row of the first G12; `pose_error.py` uses the last row of each goal. |

## Results on the arm (#250)

**10 of the 20 goals, all OK.** Ten, not twenty: with the improvised measurement and the heat of
J5 (below), ten goals spread over the workspace say as much: both orientations, low and high,
left and right, near the base (G09) and at far reach (G11), and the three goals of #53 (G14,
G15, G20). The other ten show a dash.

`tools/pose_error.py --goals goals.yaml --gazebo data/2026-12-09_gazebo.csv --arm
data/2026-12-10_arm.csv`:

| Goal | Position (m) | Orientation | Gazebo pos (mm) | Gazebo ori (deg) | Arm pos, external (mm) | Arm pos, FK of joints (mm) | Arm ori, FK of joints (deg) |
|---|---|---|---|---|---|---|---|
| G01 | 0.260, -0.100, 0.120 | forward | 0.1 | 0.08 | 10.4 | 1.4 | 0.97 |
| G02 | 0.260, 0.000, 0.120 | forward | 0.1 | 0.06 | — | — | — |
| G03 | 0.260, 0.100, 0.120 | forward | 0.1 | 0.08 | 21.8 | 11.6 | 2.90 |
| G04 | 0.260, -0.100, 0.240 | forward | 0.0 | 0.06 | — | — | — |
| G05 | 0.260, 0.000, 0.240 | forward | 0.0 | 0.07 | 15.3 | 10.3 | 3.05 |
| G06 | 0.260, 0.100, 0.240 | forward | 0.1 | 0.07 | — | — | — |
| G07 | 0.200, -0.100, 0.120 | forward | 0.1 | 0.05 | — | — | — |
| G08 | 0.200, 0.100, 0.120 | forward | 0.1 | 0.04 | — | — | — |
| G09 | 0.200, -0.100, 0.240 | forward | 0.1 | 0.08 | 20.8 | 2.0 | 0.81 |
| G10 | 0.200, 0.100, 0.240 | forward | 0.1 | 0.06 | — | — | — |
| G11 | 0.300, -0.020, 0.180 | forward | 0.1 | 0.04 | 16.4 | 10.1 | 2.92 |
| G12 | 0.260, -0.050, 0.180 | forward | 0.1 | 0.04 | — | — | — |
| G13 | 0.120, -0.100, 0.070 | down | 0.1 | 0.07 | 10.2 | 7.3 | 2.41 |
| G14 (#53 G2 left_low) | 0.085, 0.147, 0.070 | down_60 | 0.1 | 0.05 | — | 8.0 | 2.55 |
| G15 (#53 G3 right_reach) | 0.190, -0.130, 0.070 | down | 0.1 | 0.07 | 2.0 | 3.9 | 1.73 |
| G16 | 0.190, 0.100, 0.070 | down | 0.1 | 0.05 | — | — | — |
| G17 | 0.120, -0.100, 0.130 | down | 0.1 | 0.06 | — | — | — |
| G18 | 0.120, 0.100, 0.130 | down | 0.1 | 0.04 | 18.1 | 5.5 | 2.12 |
| G19 | 0.190, -0.100, 0.130 | down | 0.1 | 0.06 | — | — | — |
| G20 (#53 G1 front_mid) | 0.200, 0.000, 0.100 | down | 0.0 | 0.08 | 13.9 | 3.0 | 1.34 |
| **Mean** |  |  | 0.1 | 0.06 | 14.3 | 6.3 | 2.08 |
| **Max** |  |  | 0.1 | 0.08 | 21.8 | 11.6 | 3.05 |

**How to use these numbers**

- **The FK columns are the result.** They come from the joints the servos report and the model:
  where each joint stopped against where it was sent.
- **The ruler column is a preliminary estimate**, from an improvised method (a grid sheet and a
  ruler, readings in 5 mm steps, the sheet's alignment and the repeatability not measured,
  about ±5 to 10 mm). Use it for the order of magnitude only: the arm ends about 1 to 2 cm from
  the goal by an external measurement.
- **Do not use the ruler column, goal by goal or axis by axis, as evidence of a model error or
  to calibrate anything**: not the joint zeros (#245), not the `tcp` offset, not the frame.
  Its differences to the FK reach at least 19 mm (G09: 20.8 against 2.0 mm), more than its
  estimated ±5 to 10 mm: with this method they cannot be split between the model and the
  measurement.
- **The external measurement is to be redone with a better method** (a measured frame, a
  repeatability test, a pointer at `tcp`). Until then, this column stays preliminary.

**Findings**

- **The FK of the measured joints puts `tcp` 6 mm from the goal on average, 12 mm at most,
  with 2.1° (max 3.1°) of orientation error.** In Gazebo: 0.1 mm. The planning is not the
  cause: the servos stop where they stop, the 0.5 to 2.7° rest error per joint of #33, here up
  to 3° on the tool.
- **The ruler gives the same order of magnitude:** 14 mm on average, 22 mm at most (9 goals,
  G14 left out), within its ±5 to 10 mm. With this method the difference to the FK cannot be
  split between the model and the measurement.
- **The arm sags where it is stretched out.** G03, G05 and G11, the `forward` goals farthest
  from J2, end 8 to 10 mm low by the FK. The ruler shows them low too.
- **The three goals of #53:** G15 4 mm, G20 3 mm and G14 8 mm by the FK.

**Found on the way (for other issues):**

- **J5 lags at 15°/s with the gripper.** The first move to S at scaling 1.0 aborted: J5 was
  0.0918 rad (5.3°) behind its trajectory, path tolerance 0.087 (`arm_controller`,
  `PATH_TOLERANCE_VIOLATED`). The driver kept logging J5 "stood still pushing", load up to 157.
  #232 measured 15°/s with a 49.6 g load and did not see it. The run used 0.5.
- **J5 overheats.** It went from 37 to 55 °C in five `forward` goals, then to 65 °C holding the
  `down` goals and G15 while they were measured, and the driver cut the torque at 65. The other
  joints stayed at 36 to 58 °C.
- **After the cut, `/diagnostics` keeps the last temperatures:** the reading counter stayed at
  9742 and J5 read 65 °C for minutes with the servos released. With the hardware inactive no
  temperature is published at all, so a cooling arm cannot be watched.
- **J6 tracking fault after the cut.** Re-activating twice gave `Fault 2: joint
  'joint6output_to_joint6' is -16.1 deg from its target for over 300 ms`: the gripper had turned
  while released and the driver resumed the old target. A fresh driver start cleared it.

## Configuration of the arm run

| | |
|---|---|
| Date, who | 2026-12-10, Leandro |
| Jetson | `supervised.launch.py` (driver, supervisor, `thermal_park`), servo gains of `servo_gains.yaml` |
| Laptop | `move_group.launch.py use_sim_time:=false` + `mission.launch.py use_sim_time:=false` |
| Speed | **velocity scaling 0.5, 7.5°/s per joint**, set for the session in `joint_limits.yaml` (not committed): at 1.0 J5 aborted on path tolerance |
| Gripper | closed by the runner: −0.7400 rad read back |
| Runner | `run_goals.py --platform arm`, `--settle 3 --average 1`; `--max-temp` 55, then 60 and 62 for the last goals |
| Interface, domain | CycloneDDS on the laptop's Wi-Fi (`wlp0s20f3`), the Jetson's `wlan0`; `ROS_DOMAIN_ID=17` |
| Goals | G01, G03, G05, G09, G11, G13, G14, G15, G18, G20 |
| CSV | [`data/2026-12-10_arm_readings.csv`](data/2026-12-10_arm_readings.csv) (as typed), [`data/2026-12-10_arm.csv`](data/2026-12-10_arm.csv) (tcp in g_base) |
| Recording (#128) | On the Jetson, not in git: `bags/2026-12-10_194536_issue-250/` (from 19:45, the first goals), `bags/2026-12-10_204004_issue-250/` (20:40, the activations that failed on J6), `bags/2026-12-10_204904_issue-250/` (20:49, G18 and G20). Each row of the CSV has its time (`stamp`) to find it in them. The second G14 (21:03) has no recording |
| Pauses for heat | After G11: J5 at 55 degC, the run stopped. After G15: J5 at 62, then 65 degC, torque cut by the driver |
| How the run went | In four runs into the same CSV: G01 to G11; G13 to G15 (`--max-temp 62`); G18 and G20 after a fresh driver start (two activations had failed on the J6 tracking fault); G14 again. Before them: the first moves to S, one aborted on J5 path tolerance at scaling 1.0, one ERROR with two mission nodes running at once (a terminal left from an earlier try) |

## Safety (arm run)

Two moves per goal (S, then the goal) at 7.5°/s (velocity scaling 0.5, set for the session in
`joint_limits.yaml`: at 1.0 J5 lags past the path tolerance), and a person measuring next to
the gripper between them.

- **Two people at least**: one at the keyboard, one with a **hand on the power plug** the whole
  session. The one measuring is a third, or the one at the keyboard, never the one at the plug.
- **Bench clear** in the reach of the arm, only the grid sheet, flat. The `down` goals bring
  `tcp` to 70 mm above the bench, the fingertips a little lower.
- **Nobody near the arm while it moves.** Measure only after the runner asks for the
  measurement: the arm has stopped and is holding.
- **ros2 commands while the supervisor is active.** With the arm still, `topic echo`,
  `lifecycle get`, `node list` and the recorder halted it 0 times in 39 starts on CycloneDDS
  (#259). While it moves only `ros2 action send_goal` was measured (#142, 0 pauses in 26), so
  start other ros2 commands only while the arm holds. The runner starts first, waits for the
  activation and closes the gripper itself.
- **Heat.** Holding a pose heats the servos. `thermal_park` moves the arm to its rest pose at
  65 degC, with no collision check and maybe with someone measuring at it; the driver cuts the
  torque at 70 and a stretched arm drops. The runner prints the temperatures after every goal and
  pauses before the next one while a servo is at 55 degC or more (`--max-temp`), or while no
  temperature reaches it. When hot: send the arm to `rest` from RViz (Goal State: rest, Plan &
  Execute), wait until it is under 45 degC, then Enter. The next goal starts from S. Since #261
  `rest` is the folded park pose, the gripper on the sponge on the base: leave the sponge there.
- **Pull the plug** on wrong motion: towards the bench or a person, or not stopping at the goal.
  Ctrl-C in the runner cancels the current goal; `/safety_supervisor/stop` halts the arm (it
  holds its pose).
- At the end the arm is at the last goal: send it to `rest` from RViz, then stop.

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

### 2. Arm

Not on `lo`: the laptop and the Jetson talk over Wi-Fi. In every laptop terminal:

```bash
export POSITRONIC_DDS_INTERFACE=<the laptop's Wi-Fi interface>   # ip -br addr: the one on 10.20.x.x
export ROS_DOMAIN_ID=17                                         # the Jetson container's
source install/setup.bash
```

Before the session, on the laptop: `default_velocity_scaling_factor: 0.5` in
`src/positronic_moveit_config/config/joint_limits.yaml` (back to 1.0 after, not committed),
and leave `idle_park_s` at its default 0 (#240): an idle park would move the arm while it is
being measured.

In this order (the order matters, see Safety):

```bash
# Jetson, terminal 1 (NANO=<user@jetson> make nano-shell): driver + supervisor, inactive
ros2 launch positronic_bringup supervised.launch.py
# Jetson, terminal 2 (ssh -t <user@jetson> docker exec -it positronic-arm bash): the recording
ros2 run positronic_bringup record_session.py --issue <issue> --who <names> \
  --what "pose error, goals of goals.yaml, 7.5 deg/s scaling 0.5, gains of servo_gains.yaml"

# laptop, terminal 1: move_group and RViz (RViz is also how to send the arm to rest)
ros2 launch positronic_moveit_config move_group.launch.py use_sim_time:=false
# laptop, terminal 2
ros2 launch positronic_bringup mission.launch.py use_sim_time:=false
# laptop, terminal 3
ros2 lifecycle set /mission_node configure
ros2 lifecycle set /mission_node activate
python3 docs/03_verification/pose_error/tools/run_goals.py --platform arm \
  --out docs/03_verification/pose_error/data/YYYY-MM-DD_arm.csv
#   -> it says "Waiting for the supervisor"
# laptop, terminal 4, with the bench clear and a hand on the plug
ros2 lifecycle set /safety_supervisor activate
#   -> back in terminal 3: "Bench clear, one person with a hand on the plug?" Enter.
#      The runner closes the gripper, then S, G01, and asks for G01's measurement.
```

At each goal the runner reads the joints, prints the servo temperatures, then asks for the
measured position: `x y z` in mm in `g_base` (Enter skips, `q` stops after writing that goal).
Rows are appended: a stopped run goes on with `--only G07,G08,...`.

- **A halt** (the supervisor not MONITORING): the runner stops before the next goal. Check the
  arm, find why (`reason` in the supervisor's log), `ros2 lifecycle set /safety_supervisor
  activate` when it is safe, then the runner again with `--only` the goals left. The runner must
  start before the activation, as the first time.
- **The mission STOPPED or ERROR**: the runner says so and gives the reset command. With the
  supervisor inactive, run it, then the runner with `--only`.
- **The first day**: `run_goals.py --platform arm --start-only` instead (same order: it
  waits for the activation). It closes the gripper, goes to S and holds there, writing nothing:
  set the grid up, check the sign of x, measure S three times for the uncertainty. Enter ends,
  with the arm at S.

### 3. The table

If the readings were typed from the sheet's edge and at the fingertips, as in #250, correct
them first:

```bash
cd docs/03_verification/pose_error
python3 tools/correct_readings.py --goals goals.yaml \
  data/YYYY-MM-DD_arm_readings.csv data/YYYY-MM-DD_arm.csv
python3 tools/pose_error.py --goals goals.yaml --gazebo data/2026-12-09_gazebo.csv \
  --arm data/YYYY-MM-DD_arm.csv
```

Only the columns of the CSV files given are in the table.

## Files

| File | What it is |
|---|---|
| `goals.yaml` | The start pose and the 20 goals, 3 of them shared with #53 |
| `tools/check_goals.py` | Offline check of the goals from the URDF: IK within the limits, joint origins in the box, not near a singularity (numpy, no ROS) |
| `tools/run_goals.py` | Sends the goals through `/mission/go_to_pose`, writes one CSV row per goal (needs ROS). On the arm: waits for the supervisor, closes the gripper, pauses on heat, asks for the measurement |
| `tools/pose_error.py` | The errors and the table from the CSV files (no ROS) |
| `tools/correct_readings.py` | Turns the arm readings (from the sheet's edge, at the fingertips) into `tcp` in `g_base` (no ROS) |
| `tools/test_*.py` | Unit tests: `python3 -m pytest docs/03_verification/pose_error/tools` |
| `data/` | The CSV files of the runs (small, in git): Gazebo, the arm readings as typed, the arm corrected |
