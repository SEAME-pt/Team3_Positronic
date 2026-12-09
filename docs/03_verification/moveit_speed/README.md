# MoveIt speed: max_velocity, scaling and the joint 4 tolerance (#232)

What speed a MoveIt goal can use on the real arm with a load in the gripper, measured on 8 and 9
December 2026. The values it gave are in
[`joint_limits.yaml`](../../../src/positronic_moveit_config/config/joint_limits.yaml),
[`jetson_controllers.yaml`](../../../src/positronic_bringup/config/jetson_controllers.yaml) and
[`servo_gains.yaml`](../../../src/positronic_bringup/config/servo_gains.yaml).

## Result

| What | Before | Now |
|---|---|---|
| `max_velocity`, every arm joint | 0.26 rad/s (15°/s) | 0.26 rad/s (15°/s), one block per joint |
| Velocity / acceleration scaling | 0.3 / 0.2 | 1.0 / 1.0 |
| Top joint speed of a mission goal (0.26 rad/s × scaling) | 4.5°/s | 15°/s, at 2.0 rad/s² |
| `trajectory` tolerance, joint 4 | 5° (0.087) | 7° (0.122) |
| `trajectory` tolerance, other joints | 5° | 5° |
| Start force, J4 / J5 | 10 / 0 | 20 / 10 |

The pass rule of the issue (a peak of 4.0° or less) changed after the runs, because J4 does not
meet it at any speed with the load. The rule used: each joint's tolerance is its worst peak at the
chosen speed plus 1°, never under the 5° of #33 and at most 7°, so it stays 1° under the driver's
8° check (`tracking_error_deg`). J4 needs 6.79°, the others fit in 5°. The team chose 15°/s,
these tolerances and scaling 1.0 on 9 December. A lower scaling for the grasp itself is left to a
later issue.

## Method

- A block is one session of 3 to 10 runs, named s10 to s28 in the bags and the session log.
- One run: every arm joint +25° at once from `65 -7 -90 7 0 0` (degrees, J1 to J6), gripper
  pointing down, then back. The way out lifts J2, J3 and J4 against gravity. Above 20°/s J5 stays
  still.
- A test script, not in this PR, sent each goal to `move_group` at scaling 1.0, so the
  acceleration is the 2.0 rad/s² of the yaml. The speed of each block was its `max_velocity` in
  `joint_limits.yaml`.
- Load: an object of 49.6 g fixed in the gripper (5 weighings: 3 of 50 g, 2 of 49 g).
- To measure past 5° without an abort, the `trajectory` tolerance was 8° on every joint, except
  in s28, which ran with the values of this PR.
- Peak tracking error: the largest |reference - feedback| of `/arm_controller/controller_state`,
  per joint and per way out or back, from the bag of each block (`record_session.py`, #128).
- Temperatures: J4 from `/diagnostics` at the start of the first run and the end of the last.
- `thermal_park` on, with the driver of #243, except s14 to s16. Before each block the arm cooled
  at rest until J4 read 42 degC or less, except s27, which starts warm on purpose.

Gains: "#160" is the set chosen on 7 December (start force J4 10, J5 0). "#232" is the same set
with start force J4 20 and J5 10, the one now in `servo_gains.yaml`.

## Speed, with the load (8 Dec, #232 gains)

3 runs per block. The worst joint was J4 in every block.

| Speed | Block | J4 worst peak | J4 degC |
|---|---|---|---|
| 12.5°/s | s14 | 5.04° | 46 → 51 |
| 15°/s | s10, s15 | 5.79°, 5.61° | 43 → 49, 47 → 50 |
| 17.5°/s | s11, s16 | 6.04°, 6.04° | 46 → 49, 46 → 49 |
| 20°/s | s12 | 6.16° | 48 → 53 |
| 25°/s | s13 | 7.91° | 46 → 49 |

At 17.5°/s J4 needs 7.04°, over the 7° cap. 15°/s is the highest speed that fits.

## Gains (8 Dec, 15°/s)

Without the load, all joints together at 15°/s with 5° on every joint aborted on J4 (5.03°) with
the #160 start force of J4 (10), and ran 3 of 3 with 20 on J4 and 10 on J5. Then, with the
tolerance at 8°:

| Gains, no load | Block | Worst peak | J4 peak | J4 degC |
|---|---|---|---|---|
| #232 | s17 | 3.90° (J5) | 3.63° | 43 → 45 |
| #160 | s18 | 5.07° (J4) | 5.07° | 42 → 46 |
| factory | s19 | 5.62° (J4) | 5.62° | 41 → 45 |

J5's start force of 10 goes against the #160 choice of 0, which was made for heat in blocks where
J5 moved alone (+8 degC per block at 10, +4 at 0). In s26 to s28 below, with 10 and the load, J5
stayed between 34 and 41 degC and its worst peak was 3.55°. J5 at 0 with the load was not run.

## 15°/s with the load, repeated (9 Dec, #232 gains)

| Block | Runs | J4 peak on each way out | Worst of the other joints | J4 degC |
|---|---|---|---|---|
| s24 | 3 | 4.16, 4.01, 3.94 | 3.59 (J2) | 45 → 50 |
| s26 | 4 | 5.31, 5.27, 3.97, 4.02 | 3.65 (J2) | 46 → 53 |
| s27, warm | 10 | 4.03, 5.08, 4.08, 4.02, 4.02, 4.41, 4.19, 4.07, 4.19, 4.13 | 3.76 (J2) | 52 → 59 |
| s28, values of this PR | 4 | 4.56, 3.90, 3.90, 4.02 | 3.59 (J2) | 47 → 53 |

All 21 runs ended in SUCCESS. Over the six blocks at 15°/s with the load (s10, s15, s24, s26 to
s28), 7 of 27 ways out of J4 went past 5°, the worst 5.79°, so with 5° those goals abort. No way
out went past 7°. Only s28 ran with 7°, the others with 8°. The worst of the other joints in those
blocks was 3.81° (J3, s15).

J4 lags on the way up and its peak comes in the second half of the 1.9 s way out (1.1 to 1.5 s).
In earlier blocks without the load (s1, s3 to s7), J4 started moving 130 to 330 ms after the
reference. On the way back, with gravity, J4 stays under 3.2°. Run alone at 15°/s with 5° (8 Dec),
J4 aborted at 5.26°.

I 4 on J4 (s25, otherwise as s24): J4 peaks 4.54, 3.19, 2.86, so the first way out is worse, and
J4 went 47 → 54 degC against 45 → 50 in s24. I stays 0. In s25, J5 peaked at 4.69° on the first
way out, the only J5 peak over 3.6° with the load.

## Heat

In s27 J4 went from 52 to 59 degC in 10 runs (2.5 min of motion) and was still rising.
`thermal_park` parks the arm at 63 degC, so these values rely on it being on.

## Not done here

- Each joint alone at 15, 20, 25 and 30°/s (step 1 of the issue as first written): J4 alone was
  run at 15°/s only. All joints together load J4 the most and gave the speed directly.
- The pick at scaling 0.3, 0.5, 0.75 and 1.0 (step 3 as first written): replaced by the team's
  choice of scaling 1.0.
- A run with the objects of the use case: a later issue. The values above hold for 49.6 g. A
  heavier load needs this measured again.
- The travel after a stop (#236) at 15°/s with the load.

## Data

Bags (not in git), each named `<date>_<time>_issue-232`: 8 Dec 17:44 to 18:56 (s10 to s22) and
9 Dec 14:06 to 14:54 (s24 to s28).
