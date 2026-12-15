# Speed per joint with a load (#261)

How fast each arm joint can move with a load in the gripper, measured on the arm on 15 December
2026. The values it gave are in
[`joint_limits.yaml`](../../../src/positronic_moveit_config/config/joint_limits.yaml) and
[`jetson_controllers.yaml`](../../../src/positronic_bringup/config/jetson_controllers.yaml), and
the same tolerances in
[`ros2_controllers.yaml`](../../../src/positronic_bringup/config/ros2_controllers.yaml).

## Result

| Joint | `max_velocity` before | Now | `trajectory` tolerance before | Now |
|---|---|---|---|---|
| J1 | 0.26 rad/s (15°/s) | 0.436 rad/s (25°/s) | 5° | 6° (0.105) |
| J2 | 0.26 rad/s (15°/s) | 0.349 rad/s (20°/s) | 5° | 6° (0.105) |
| J3 | 0.26 rad/s (15°/s) | 0.349 rad/s (20°/s) | 5° | 5° (0.087) |
| J4 | 0.26 rad/s (15°/s) | 0.26 rad/s (15°/s) | 7° | 7° (0.122) |
| J5 | 0.26 rad/s (15°/s) | 0.26 rad/s (15°/s) | 5° | 7° (0.122) |
| J6 | 0.26 rad/s (15°/s) | 0.436 rad/s (25°/s) | 5° | 5° (0.087) |

Acceleration stays 2.0 rad/s², scaling 1.0, goal tolerance 4° (0.070). Pilz PTP
(`send_goals.py`) moves every joint at the lowest `max_velocity`, so its moves stay at 15°/s.

The tolerances follow the rule of #232: worst peak plus 1°, at least 5°, at most 7°, so they stay
1° under the driver's 8° check. J1 needs 5.4°, J2 5.7°, J3 and J6 the 5° minimum. J4 keeps the 7°
of #232. J5 gets 7°, not the rule's 6°, a decision of the team: in its heavier moves, with the
gripper turned sideways, J5 went past 7° at 15°/s and past 6° at 10°/s.

## Where the values hold

- **Load:** 23 g or less. The real object is not chosen yet; a heavier one means measuring again.
- **Poses:** the use case of [`goals.yaml`](goals.yaml) and the moves of
  [`joint_goals.yaml`](joint_goals.yaml). A box farther than F (0.26 m from the base axis) was
  not measured. J1 at 25°/s peaked 4.41° (P → F), 0.59° under the 5° its 6° tolerance allows.
- **Elbow:** in the use case OMPL often reaches a goal with the elbow the other way: 8 of 24 moves
  of the final run swung the elbow over (J3 travelling up to 205° in one move), 8 to 10 s each, and
  F was commanded with J2 at about −42° or −89°. The peaks above include those moves (note on
  #284).
- **Goal tolerance:** with the load J2 sat up to 3.5° off its command at the F goals (3.1 to
  3.5° at 5 of 8), 0.5° inside the 4° goal tolerance.
- **J5:** only for tilts of 45° or less from the gripper down (T45). From or to the gripper
  turned sideways, J5 breaks the rule or aborts even at 10°/s: W0 peaked 6.26°, and Wd90 ended
  4.5° off its goal, over the goal tolerance. The use case never turns it that way.
- **J4:** heat and speed were not separated. At 20°/s the second L24 run peaked 6.52° with J4 at
  53 degC, the first 4.29°. It stays at 15°/s until more runs separate the two.
- **Not measured at these speeds with the load:** the travel after a halt (servo 1 goes on to
  the last target sent, #236, [`estop`](../estop/README.md)), and the mission node's
  straight-line goals (`computeCartesianPath`, `go_to_point.py` `line on`), which get the same
  per-joint limits.
- **Temperatures:** the Pilz blocks started with J4 at 36 to 53 degC and J5 at 34 to 51 degC.
  Three J5 blocks at 10°/s (W0, Wd90, T45) started over the issue's 42 degC: 45 to 51 degC.

## Method

- **Load:** an object of 23 g fixed to the gripper, closed, on every run.
- **Tolerance during the session:** 7° (0.122) on every joint on the Jetson, so a peak up to 7°
  could be seen without an abort. The repo's values were back on the Jetson after.
- **Peak tracking error:** the largest (reference − feedback) · sign(reference velocity) of
  `/arm_controller/controller_state`, per joint and per move, from the bag of each block
  ([`scripts/lag_from_bag.py`](../../../scripts/lag_from_bag.py)). A joint's peak counts only in
  the moves where it travels 10° or more. The header of the script's output gives the repo's
  tolerances, not the session's 7°.
- **Use case (P, D, B, F):** `run_goals.py` with [`goals.yaml`](goals.yaml) through the mission
  node, OMPL and time parameterisation as in production. 4 rounds, 12 goals per block.
- **Pilz moves:** `send_goals.py` with [`joint_goals.yaml`](joint_goals.yaml), each run from the
  goal's `start`: B, D, J2b, J3b, L24, W0, Wd90 and T45, mostly 4 runs per block (the tables give
  the count). Pilz uses the lowest `max_velocity`, so every joint was set to the block's speed.
  `send_goals.py` refuses a plan over 15°/s; the blocks at 20 to 30°/s ran with that cap raised for
  the session. These moves skip the mission node, which takes only poses and plans with OMPL: the
  elbow could turn the other way, and the joint being measured would not be the only one moving.
- **Temperatures:** each run started only with every servo under 55 degC, the check that is now
  in `send_goals.py --platform arm`. At the upright rest pose with the servos on, J5 heated 7
  degC in 5 minutes, so the arm cooled between blocks with the servos released.
- **Link:** an Ethernet cable from the laptop to the Jetson. Over Wi-Fi the first blocks halted
  3 times on a lost mission heartbeat (gaps of 360 to 412 ms); over the cable none.

## Peaks with the load, 15 Dec

Worst peak of the joint being measured, in degrees, with J4 or J5 degC at the first run.

### J1 and J6: the use case, and B (J1 and J6 turn 93°)

| Speed | Move | J1 | J6 | Result |
|---|---|---|---|---|
| 20°/s | B × 4, Pilz | 2.96 | 2.50 | OK |
| 25°/s | B × 4, Pilz | 3.65 | 3.21 | OK |
| 30°/s | B × 4, Pilz | 4.50 | 3.83 | OK |
| 30°/s | use case, OMPL | 5.25 | 3.91 | OK, J1 over 5 |
| 25°/s | use case, OMPL | 4.41 | 3.76 | OK |

In the use case OMPL moves several joints at once, and J1 peaks higher there than in B at the
same speed. 25°/s is the highest J1 speed under 5° in the use case.

### J2 and J3

| Speed | Move | J2 | J3 | Result |
|---|---|---|---|---|
| 20°/s | J2b and J3b, one joint at a time, Pilz | 4.72 | 3.85 | OK |
| 20°/s | use case, OMPL (J2 up to 16°/s) | 4.02 | 3.95 | OK |
| 20°/s | L24, J2 with J4 | 4.66 | | OK |
| 20°/s | use case, OMPL, final values (J2 up to 12°/s) | 3.87 | 3.78 | OK |

### J4

| Speed | Move | J4 | J4 degC | Result |
|---|---|---|---|---|
| 20°/s | D × 4, Pilz | 3.59 | 42 | OK |
| 25°/s | D × 4, Pilz | 4.13 | 47 | OK |
| 20°/s | use case, OMPL | 4.28 | | OK |
| 20°/s | L24 × 2 | 4.29, 6.52 | 52 → 53 | stopped over 6.5 |
| 15°/s | L24 × 2 | 3.95, 3.99 | 53 → 54 | stopped at 55 degC |
| 15°/s | use case, OMPL | 4.26 | | OK |

L24 is the hardest J4 move found: J2 and J4 together, J4 lifting the gripper and the load.

### J5

| Speed | Move | J5 | J5 degC | Result |
|---|---|---|---|---|
| 15°/s | W0 (sideways → near up) | 7.29 | 40 | aborted on the path |
| 10°/s | W0 × 4 | 6.26 | 45 | OK, over the 6° rule |
| 15°/s | Wd90 (down → sideways) | 7.45 | 41 | aborted on the path |
| 10°/s | Wd90 | 6.19 | 51 | aborted at the end: 4.5° off the goal |
| 10°/s | T45 × 4 (tilt 45° from down) | 3.71 | 48 | OK |
| 12.5°/s | T45 × 4 | 4.79 | 41 | OK |
| 15°/s | T45 × 4 | 4.97 | 37 | OK |

J5 does not move in the use case, gripper down. T45 is the most it does: the wrist camera views
of #281 tilt the gripper.

## First move after an activate

From the first reference change of the first move after an `activate` of the safety supervisor
to the first joint moving 0.3°, in the bags:

| Issue | Delay |
|---|---|
| #232 | 0.17 to 0.37 s |
| #250 | 0.17 to 0.27 s, and one goal where no joint moved |
| #261 | 0.10 to 0.20 s |

The 0.4 s of 10 December was read on `/dynamic_joint_states`, a different measure.

## Gazebo

With the default position gain (0.1) Gazebo lagged 0.30 s (9.0° at 30°/s), over the tolerances, and
aborted where the arm does not. With `position_proportional_gain` 0.2 in `ros2_controllers.yaml`
the use case ran 4 rounds (12 goals) with no abort and no oscillation at the goals (run with 6° on
J3 and J6, both under 5° here). The peaks are under the arm's: J1 3.40 (arm 4.41), J2 2.70 (3.87),
J3 2.71 (3.78), J4 2.02 (4.26), J6 3.40 (3.76). Gazebo has the same lag for every load, so J4
lifting a load lags 2.2° less than on the arm: **a speed that passes in Gazebo is not shown to work
on the arm.**

## Measuring again

With the real object or the positions of #288, run the blocks of Method again, with a bag
per block (`record_session.py`, #128) and J5 at 42 degC or less at the start of each block.
Then `lag_from_bag.py` on each bag and the rule of Result. Open: J4 at 6°, after 4 cold and 4
warm L24 runs at 15°/s.

`data/` has the `run_goals.py` results on the arm: `2026-12-15_arm_first.csv` with J1 and J6 at
30°/s, J3 and J4 at 20, J5 at 12.5 (from the bags), and `2026-12-15_arm_final.csv` at the final
values. The bags (about 370 MB) are on the Jetson in `~/team/Rui/261/bags`.
