# Sim-to-real report: three MoveIt goals in Gazebo and on the real arm (#53)

![Largest real - sim gap per goal and joint](figures/53_overview_heatmap.png)

**Why J3 is the darkest column in every goal.** Home is the arm standing straight up, so every
goal near the table folds J3 by 100 to 130 deg. Pilz PTP starts and ends all joints together, so
the joint with the longest travel sets the time and is the only one at the full 15 deg/s; the
others move in proportion, slower. The gap grows with speed, so J3 is the worst joint because it
is the fastest, not because it is the worst servo.

| Joint | Travel G1 / G2 / G3 (deg) | Peak speed G1 / G2 / G3 (deg/s) |
|---|---|---|
| J1 | 21 / 84 / 31 | 3.1 / 9.8 / 3.9 |
| J2 | 9 / 1.6 / 32 | 1.4 / 0.2 / 4.2 |
| J3 | 100 / 129 / 117 | 15 / 15 / 15 |
| J4 | 19 / 41 / 75 | 2.9 / 4.7 / 9.7 |
| J5 | 0 / 0 / 19 | 0 / 0 / 2.4 |
| J6 | 0.6 / 0.6 / 2.7 | 0.1 / 0.1 / 0.35 |

So the three goals test much the same motion (fold the elbow, turn J1 more or less), and the
report says little about the wrist at speed: J5 moves only in G3, J6 under 3 deg. v1 moved J5
and J6 30 deg at 7.5 deg/s. Gazebo's 0.30 s lag holds on every joint all the same: `sim_10`, v1's
trajectory, moves all six and gives 0.30 s on each.

## Verdict

**The real arm follows the same three MoveIt routes within 3.9 deg of Gazebo on every joint**,
RMS at most 3.1 deg. The worst joint is J3 in every goal (3.81 to 3.85 deg). All 9 real runs
and all 9 Gazebo runs reached every goal (`sender_exit: 0`).

**Most of the gap is Gazebo's lag, not the arm's.** At 15 deg/s both trail the commanded
route, but by different amounts:

- **Gazebo lags 0.30 s** on every joint: 9 control periods of `arm_controller` at 30 Hz.
- **The arm lags 0.11 to 0.17 s** on J1, J3, J4 and J6.

That difference is the J3 gap: (0.298 - 0.115) s x 15 deg/s = 2.7 deg, plus the arm's static
error of -0.75 deg, gives the -3.5 deg on the way out and +2.0 deg on the way back that the
runs show. A Gazebo with the arm's lag would leave less than 1 deg there.

**What is left is static, and Gazebo models none of it:**

- **J4 stops 1.2 to 1.5 deg short of the goal** in every run, J1 to J3 by 0.1 to 0.7 deg.
- **J5 has a dead band of about 1 deg.** In G1 and G2 it is not commanded, and it sits at
  -0.96 deg the whole run: where it stopped after the move to home. After G3 it stops at
  +0.8 to +1.0 deg, short of 0 from the other side.
- **J6 moves in steps** of about 0.18 deg while its command changes smoothly.

**These gaps are model error, not noise.** On J2, J3 and J4 in every goal, J1 in G2 and J5 in G1
and G2, the real - sim gap is clearly larger than the arm's own spread between runs (at most
0.85 deg, 1.9 deg on G3's J4 and J5; see below). J6, and J5 in G3, are at the noise level.
Gazebo repeats to 0.06 deg.

## Results

All numbers in degrees, from `compare_runs.py`, which compares each move (home -> goal,
goal -> home) on its own start. A sim-to-real gap means something only where it is larger than
the spread between runs of the same world (the noise floors).

### Real vs sim (feedback, real - sim)

`compare_runs.py runs/G_sim_1 runs/G_real_1 runs/G_real_2 runs/G_real_3`. Worst of the three
real runs and of the two moves:

| Joint | G1 max | G1 mean | G2 max | G2 mean | G3 max | G3 mean | real vs real, max |
|---|---:|---:|---:|---:|---:|---:|---:|
| J1 `joint2_to_joint1` | 0.52 | 0.29 | 1.98 | 1.45 | 0.72 | 0.35 | 0.53 |
| J2 `joint3_to_joint2` | 1.77 | 0.96 | 1.42 | 0.77 | 1.58 | 0.92 | 0.71 |
| J3 `joint4_to_joint3` | 3.81 | 2.75 | 3.85 | 2.86 | 3.82 | 2.72 | 0.74 |
| J4 `joint5_to_joint4` | 1.71 | 1.21 | 1.89 | 1.52 | 2.99 | 2.40 | 1.44 |
| J5 `joint6_to_joint5` | 0.96 | 0.96 | 0.96 | 0.96 | 1.87 | 0.70 | 1.92 |
| J6 `joint6output_to_joint6` | 0.33 | 0.23 | 0.33 | 0.20 | 0.35 | 0.18 | 0.35 |

RMS at most 3.12 deg (J3, G2). The gap is the same in the three real runs of a goal to a few
tenths of a degree: the per-goal figures below show the three real curves on top of each other.

![Gap next to both noise floors](figures/53_gap_vs_noise.png)

### Noise floor of the arm (real vs real)

`compare_runs.py runs/G_real_1 runs/G_real_2 runs/G_real_3`, max abs, worst run and move:

| Joint | G1 | G2 | G3 |
|---|---:|---:|---:|
| J1 | 0.36 | 0.53 | 0.43 |
| J2 | 0.71 | 0.52 | 0.51 |
| J3 | 0.60 | 0.74 | 0.61 |
| J4 | 0.62 | 0.85 | 1.44 |
| J5 | 0.09 | 0.00 | 1.92 |
| J6 | 0.25 | 0.18 | 0.35 |

The largest values are short spikes; the RMS between real runs is at most 0.54 deg. G3's J5 is
**history**: `G3_real_1` started with J5 at -0.96 deg (after G2), `G3_real_2` and `_3` at
+0.96 deg (after the previous G3), the two sides of its dead band.

### Noise floor of Gazebo (sim vs sim)

`compare_runs.py runs/G_sim_1 runs/G_sim_2 runs/G_sim_3`, per move. Max abs, worst of the two
runs against `sim_1` and of the two moves:

| Joint | G1 | G2 | G3 |
|---|---:|---:|---:|
| J1 | 0.01 | 0.04 | 0.01 |
| J2 | 0.00 | 0.00 | 0.01 |
| J3 | 0.05 | 0.06 | 0.05 |
| J4 | 0.01 | 0.02 | 0.03 |
| J5 | 0.00 | 0.00 | 0.01 |
| J6 | 0.00 | 0.00 | 0.00 |

RMS at most 0.013 deg. The spikes in the difference are the 34 ms stamps interpolated onto the
100 Hz grid, not motion. Same as v1 (0.01 deg).

### Tracking error (feedback - reference) and lag

Max abs, worst of the three runs of a goal (Gazebo: the same in all three to 0.01 deg):

| Joint | G1 Gazebo | G1 arm | G2 Gazebo | G2 arm | G3 Gazebo | G3 arm |
|---|---:|---:|---:|---:|---:|---:|
| J1 | 0.92 | 1.00 | 2.93 | 1.77 | 1.17 | 1.23 |
| J2 | 0.41 | 2.19 | 0.06 | 1.48 | 1.24 | 2.82 |
| J3 | 4.48 | 3.05 | 4.48 | 3.20 | 4.48 | 3.15 |
| J4 | 0.86 | 2.16 | 1.42 | 2.77 | 2.90 | 3.80 |
| J5 | 0.00 | 0.96 | 0.00 | 0.96 | 0.73 | 2.61 |
| J6 | 0.03 | 0.36 | 0.02 | 0.35 | 0.10 | 0.38 |

The lag is the slope of the error against the joint's speed, fitted by `report_figures.py` on
all the runs of a world (the error-vs-speed figure below):

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| Gazebo lag, s | 0.299 | 0.298 | 0.298 | 0.299 | 0.298 | 0.298 |
| Arm lag, s | 0.142 | 0.278 | 0.115 | 0.151 | 0.346 | 0.172 |
| Arm offset at speed 0, deg | +0.05 | -0.72 | -0.75 | -1.09 | -0.31 | +0.12 |

- **Gazebo is a pure delay of 0.30 s**: every point lies on its line, and the offset is 0.
- **The arm's J1, J3, J4 and J6 are a delay of 0.11 to 0.17 s plus an offset**, the static
  error. Faster than Gazebo, so on these joints the arm is *ahead* of Gazebo while moving.
- **J2 and J5 are mostly not a delay.** Their points do not lie on a line: J2 carries the arm's
  weight and stops short by 0.4 to 0.6 deg (the offset), and J5 sits in its dead band. Their
  fitted "lags" are not a measurement of a delay.

**Why Gazebo lags 0.30 s and not v1's 0.09 s:** v1's own trajectory, run again on the same day
(`sim_10`), also lags 0.30 s on all six joints at 5 to 7.5 deg/s, so the lag does not depend on
the motion. What changed is the controller rate: Gazebo's `update_rate` was 100 Hz in v1 and is
30 Hz since #151, the arm's rate. 0.09 s at 100 Hz and 0.30 s at 30 Hz are both 9 periods:
Gazebo's lag is a fixed number of control cycles between the command and the state it reads
back, not physics.

### Where the arm stops (feedback - reference, at rest)

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| At the goal (end of the hold), G1 | -0.20 to -0.38 | -0.25 | -0.23 to -0.32 | -1.19 to -1.54 | -0.96 | -0.16 |
| At the goal, G2 | -0.28 | -0.13 to -0.22 | -0.21 | -1.24 | -0.96 | -0.09 |
| At the goal, G3 | +0.64 to +0.73 | -0.12 to -0.29 | -0.12 to +0.06 | -1.43 | -1.29 to -1.38 | +0.18 |
| Back home, every goal | -0.17 to +0.08 | -0.43 to -0.61 | -0.26 to -0.35 | -0.61 | -0.96 or +0.79 to +0.96 | +0.17 to +0.26 |

Gazebo ends within 0.01 deg of every target. The arm's rest errors come in steps of about
0.18 deg (0.08, 0.26, 0.43, 0.61, 0.79, 0.96), the resolution of the angles the servos report.

## Figures

**Per goal: positions (left) and real - sim (right), with t = 0 where the arm leaves home.**
Each move is compared on its own start (see Method); both are drawn on `sim_1`'s time axis.

![G1: Gazebo and the real arm](figures/53_G1_real_vs_sim.png)

G1: the J3 difference is a flat -3.5 deg on the way out and +2.0 deg on the way back: the lag
difference times J3's constant 15 deg/s, plus the static offset. J5 (not commanded) is a flat
-0.96 deg: the dead band. `G1_real_1` starts from the rest pose (J4 at 11 deg, J5 at -3.8 deg),
and its move to home before t = 0 stops J5 at -0.96 deg.

![G2: Gazebo and the real arm](figures/53_G2_real_vs_sim.png)

G2: J1 turns 84 deg at 9.7 deg/s; its gap (up to 2.0 deg) is again the lag difference.

![G3: Gazebo and the real arm](figures/53_G3_real_vs_sim.png)

G3: J4 carries the most load here, and its gap is the largest after J3 (3.0 deg): -2.7 deg
on the way back, where J4 lowers the arm. J5 moves 19 deg and lags in steps; `G3_real_1`
starts on the other side of J5's dead band (history, above).

**Error against speed: lag or static.**

![Tracking error against speed](figures/53_error_vs_speed.png)

A line through 0 is a pure delay, its slope the delay: Gazebo (blue) on every joint. The arm
(orange) on J1, J3, J4 and J6 is a shallower line, shifted down by its static error. J2 and J5
are vertical bands at speed 0: error with no motion, the arm stopping short.

**Distribution of real - sim.**

![Real - sim, every sample](figures/53_difference_histogram.png)

J3 has two peaks, -3.5 deg (out) and +2.0 deg (back): the lag difference changes sign with the
direction, the static offset (-0.75 deg) shifts both. J5's single spike at -0.96 deg is the dead
band. J2 is below 0 in 98 % of the samples: the arm sags, every run, every goal.

## The goals

Three goals, also 3 of the 20 goals of #44: a pose of `tcp` in `g_base`, solved once into the
joints the goal is sent as (`tools/goals.yaml`, `ik_joints`). Every goal starts and ends at home
(all joints at 0).

| Goal | What it exercises | Position x, y, z (m) | Gripper | Joints J1 ... J6 (deg) |
|---|---|---|---|---|
| G1 | short move in front of the base | 0.200, 0.000, 0.100 | down | 20.6, -9.2, -99.9, 19.1, 0.0, 0.6 |
| G2 | J1 turns 84 deg, low on the left | 0.085, 0.147, 0.070 | down | 84.4, -1.6, -129.3, 40.9, 0.0, -0.6 |
| G3 | longest reach, J2 to J4 loaded, J5 moves | 0.190, -0.130, 0.070 | down, tilted 25 deg | -30.5, -32.3, -116.5, 75.3, 19.0, -2.7 |

J3 travels the furthest in every goal (100 to 129 deg), so it sets the time of each move: 7 to
9 s at 15 deg/s.

## Method

- **Same route in both worlds.** `send_goals.py` plans each move with Pilz PTP, an analytic
  planner: the same start and goal give the same plan. Each run goes current pose -> home, home
  -> goal (planned from exactly home), a 2 s hold, goal -> home. Nothing is saved and replayed;
  the plan digests show it is the same plan every time.
- **Joint goals.** The pose is only how a goal was chosen. Both worlds get the same `ik_joints`,
  so the tcp calibration (#200) does not change this comparison.
- **Speed.** Velocity and acceleration scaling 1.0, the team's speed (#247): every joint at most
  0.26 rad/s (14.9 deg/s), checked on every plan before it runs.
- **Recording and comparison.** `record_run.sh <world> <n> --goal G` records
  `/arm_controller/controller_state`. `compare_runs.py` lines up **each move on its own start**:
  the return is a second plan sent after a wall-clock hold, so it starts 1 or 2 control periods
  apart from run to run. Lined up once, that showed as up to 1.06 deg between two Gazebo runs
  that were identical; per move, 0.06 deg.
- **Runs.** Three per goal and world: `G1_sim_1..3`, `G1_real_1..3`, and the same for G2, G3.

## How this was produced

Tools and procedure: [`tools/README.md`](tools/README.md). Reproducible from the bags, inside
`make shell`:

```bash
T=docs/03_verification/sim_to_real/tools
for G in G1 G2 G3; do
  python3 $T/compare_runs.py runs/${G}_sim_1 runs/${G}_sim_2 runs/${G}_sim_3
  python3 $T/compare_runs.py runs/${G}_real_1 runs/${G}_real_2 runs/${G}_real_3
  python3 $T/compare_runs.py runs/${G}_sim_1 runs/${G}_real_1 runs/${G}_real_2 runs/${G}_real_3 \
    --plot docs/03_verification/sim_to_real/figures/53_${G}_real_vs_sim.png
done
python3 $T/report_figures.py --runs runs --out docs/03_verification/sim_to_real/figures
```

The bags are not in git; the numbers and the figures are.

## Setup

| | Gazebo | Real arm |
|---|---|---|
| Date | 2026-12-10, 14:23 to 14:28 UTC (+ `sim_10` at 14:52) | 2026-12-10, 15:55 to 16:01 UTC |
| Runs | `G1_sim_1..3`, `G2_sim_1..3`, `G3_sim_1..3`, `sim_10` (v1's trajectory, for the lag) | `G1_real_1..3`, `G2_real_1..3`, `G3_real_1..3`, after one `--first-move` |
| Launch | `gazebo_moveit.launch.py` | `supervised.launch.py` (Jetson); `move_group.launch.py` and `mission.launch.py` (laptop, Wi-Fi) |
| Controller rate | 30 Hz (`ros2_controllers.yaml`) | 30 Hz (`jetson_controllers.yaml`) |
| Clock of the stamps | simulation time | the Jetson's clock |
| `ROS_DOMAIN_ID` | 18 | 17 |
| DDS | CycloneDDS | CycloneDDS on both machines (#142) |
| Commit | `2d3f732` | `d4f46f8` (differs from `2d3f732` only in the comparison tools) |
| Goals | `tools/goals.yaml`, sha256 `4e2a1f18...` | same file, same sha256 |
| Planner | Pilz PTP, scaling 1.0 / 1.0 | same |
| Operators | | Felipe Suassuna and Rui |

## What the runs found

- **Gazebo's lag is 9 control periods**, 0.30 s at today's 30 Hz, and it is now the largest
  part of the real - sim gap. Matching it to the arm's 0.11 to 0.17 s would make Gazebo a much
  better model of this arm at speed.
- **The return move starts at a different controller tick every run.** Two Gazebo runs differed
  by 1.06 deg on J3, only on the way back: the commanded reference itself started 68 ms (two
  periods) apart, after the wall-clock hold. `compare_runs.py` now lines up each move on its
  own start.
- **J5's dead band makes a run depend on the run before it**: G3's first run started on the
  other side of it, 1.9 deg away from the other two.
- **The commanded route was the same in both worlds.** The reference `arm_controller`
  followed, real against Gazebo, differs by at most 0.018 deg on any joint, move and run (the
  30 Hz samples interpolated onto the 100 Hz grid). The plans were identical too: `--plan-only`
  gave the same six digests on the fake arm, in Gazebo and on the arm (G1 `0168e3a2`/`eb1f75db`,
  G2 `ca7ea9cb`/`b9494b86`, G3 `06208682`/`266652b1`, home -> goal / goal -> home).
- **A laptop shell on Fast DDS cannot call the Jetson's services.** Topics crossed (the
  `/joint_states` echo worked), but `list_controllers` and the supervisor's activation hung until
  the laptop's dev image was rebuilt with CycloneDDS and `POSITRONIC_DDS_INTERFACE` set in
  `.env`.

## Limits of the method

- **Alignment.** Each move starts where the reference leaves home or the goal by 1e-4 rad,
  interpolated between two samples: as good as the stamps' jitter, within one 34 ms period.
- **Linear interpolation** of 30 Hz samples onto a 100 Hz grid smooths fast changes.
- **Three goals, one speed.** Other poses, speeds and loads are not measured; #44 covers 20
  poses.
- **Gazebo's lag is in every real - sim number.** A real arm that lagged exactly like Gazebo
  would show 0; the error-vs-speed figure and the lag table show the two lags apart.
- **J3 dominates every goal**, and the wrist (J5, J6) barely moves: see the note under the
  overview figure at the top. The goals are realistic for this bench (every goal near the table
  folds the elbow from the upright home), but they are not a test of every joint at speed.
- **History.** Where the arm stops depends on where it came from (v1, and J5 here); every run
  starts from home after the move to home, but home itself is only reached to within the dead
  band.
- **The lag fit assumes a delay.** It is a measurement for Gazebo and for the arm's J1, J3, J4
  and J6; for J2 and J5 the error is mostly static and the fitted slope is not a delay.

## Safety

Gazebo: no hardware.

Real arm: two people (Felipe Suassuna and Rui), one with a hand on the power plug for the whole session, bench clear,
`run_trajectory.py --first-move` as the first goal (J1 -0.1 -> 4.9 -> -0.1 deg in 7 s, goal
reached), following
[`jtc_on_the_arm`](../jtc_on_the_arm/README.md). The safety supervisor (#45) was active, fed by
the mission node's heartbeat. What moved: nine runs, each current pose -> home, home -> goal,
goal -> home, every joint at most 14.9 deg/s, every plan checked 10 deg inside the limits
before it ran. Every run ended with `sender_exit: 0`; nothing was halted. At the end
`arm_controller` was set inactive before closing the launches.

## Compared with v1

[`sim_to_real_v1.md`](sim_to_real_v1.md): one hand-written trajectory, 20 to 30 deg moves at up
to 14.3 deg/s, Gazebo at 100 Hz; max gap 3.6 deg, RMS at most 1.7 deg, mostly static.

Here: three planned goals with moves up to 129 deg at 14.9 deg/s, both worlds at 30 Hz; max
gap 3.9 deg, RMS at most 3.1 deg. The max is about the same, but its cause moved:

- **v1's gap was static**, the arm stopping 1 to 1.5 deg short. That is still there (J4 1.2 to
  1.5 deg at the goal), and still unmodelled.
- **This gap is mostly lag**, because Gazebo now lags 0.30 s (9 periods at 30 Hz) instead of
  0.09 s, and the long moves keep J3 at 15 deg/s for seconds.

## Pose error

The pose error at the tcp (where the fingertips end up, not the joints) is #44's job, on 20
goals that include these three: PENDING, link to #44's report.

## Next

- **Make Gazebo's lag match the arm's** (0.11 to 0.17 s, not 0.30 s): find where the 9 periods
  come from (the command and the state read back several cycles apart). #261 raised the
  position gain of `gz_ros_control` from 0.1 to 0.2 (`ros2_controllers.yaml`): joint 1 now lags
  0.14 s.
- **J5's dead band** (about 1 deg) and **J4 stopping 1.2 to 1.5 deg short** under load: model
  them in Gazebo, or measure them per joint and direction (v1's "history" item).
- **J6 moving in steps** of 0.18 deg: check whether it is the servo's resolution or the send
  rate.
