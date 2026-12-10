# Servo gains: how they were chosen, and written by the driver (#160)

How the gains were chosen on the real arm, and the evidence that the driver puts them in the
servos at activate, leaves them alone once they are there, and refuses a bad gains file. Run from
1 to 7 December 2026.

The driver side (file format, the check, the result statuses) is described in
[`src/positronic_hardware/README.md`](../../../src/positronic_hardware/README.md#servo-gains-160).

## The registers

Each joint's servo holds its gains in EPROM, so they survive a power cycle. The driver checks and
writes six of them per joint; the others are read here only, to see that nothing else changes.

| Register | Name | Range | Written by the driver |
|---|---|---|---|
| 21 | P | 0-254 | yes |
| 22 | D | 0-254 | yes |
| 23 | I | 0-254 | yes |
| 24 | start_force | 0-254 (0.1 %) | yes |
| 26 | dead_zone_cw | 0-16 steps (360/4096 deg each) | yes |
| 27 | dead_zone_ccw | 0-16 steps | yes |
| 3, 4 | firmware version | | no |
| 13 | max_temperature | | no |
| 19 | unload_conditions | | no |
| 25 | integral_limit | | no |
| 34, 35, 36 | protection torque, protection time, overload torque | | no |
| 55 | lock: 0 = EPROM open, 1 = locked | | no (the Atom sets it around each write) |

The values the driver writes are `src/positronic_bringup/config/servo_gains.yaml`: the set chosen
on 7 December 2026 (`data/servo_params_chosen_20261207.json`) with the start force of J4 and J5
raised by #232, next to the factory values
(`data/servo_params_20261201_122643.json`):

| Joint | P | D | I | start_force | dead_zone_cw | dead_zone_ccw |
|---|---|---|---|---|---|---|
| J1 | 24 (15) | 20 (20) | 0 (0) | 20 (0) | 1 (3) | 1 (3) |
| J2 | 32 (32) | 8 (8) | 0 (0) | 20 (0) | 1 (3) | 1 (3) |
| J3 | 32 (32) | 8 (8) | 0 (0) | 20 (0) | 1 (3) | 1 (3) |
| J4 | 28 (25) | 25 (25) | 0 (0) | 20 (0) | 1 (3) | 1 (3) |
| J5 | 28 (25) | 25 (25) | 0 (0) | 10 (0) | 1 (3) | 1 (3) |
| J6 | 28 (25) | 25 (25) | 0 (0) | 20 (0) | 1 (3) | 1 (3) |

In brackets, the factory value. Why each one is below, in
[How the values were chosen](#how-the-values-were-chosen). The start force of J4 (10 on 7 December)
and J5 (0) was raised to 20 and 10 by #232, with a load in the gripper:
[`moveit_speed`](../moveit_speed/README.md).

## How the values were chosen

In every run all six joints go from pose A to pose B in a straight joint line,
in the time the joint that moves most needs at 15 deg/s, hold 5 to 15 s, and come
back. The driver runs with `load_relief:=false`, the factory gains are written back between
blocks, and every block starts with J2 to J6 at 42 degC or less. Per joint and leg (out, back),
in degrees:

| Measure | What it is |
|---|---|
| peak | the furthest the command got ahead of the joint during the move |
| rest | target minus actual at the end of the hold; the tables give its size |
| slips | the joint stood still 0.3 s, then jumped 0.3 deg or more during the hold |

A block is 3 runs; the tables give the median. The encoder step is 0.088 deg, so a difference of
one or two steps is noise. A value was kept only if it lowered the peak or the rest error by more
than that, without more oscillation (the fast part of the tracking error, RMS of the error minus
its 0.5 s average) and without more heat. Where a change made no difference, the factory value
stayed.

### Before any change: why J5 aborted goal 2 (1 to 3 December)

**Breakaway** with the factory gains: how far the command was ahead of the joint when it first
moved 0.18 deg. One joint at a time, 10 deg out and back, 3 runs, at the
`ready` pose `0 -29 46 -17 0 0` (each joint, median out and back) and at pose 1 of #41 (J5):

| Joint | 4.5 deg/s (scaling 0.3) | 15 deg/s (scaling 1.0) |
|---|---|---|
| J1 | 1.59 | 3.05 |
| J2 | 1.31 | 2.35 |
| J3 | 1.02 | 2.01 |
| J4 | 1.68 (0.63 to 2.73) | 1.99 (0.13 to 3.74) |
| J5 | 1.75 | 2.43 |
| J6 | 0.95 | 1.90 |
| J5 at pose 1 | 2.37 (0.39 to 4.54) | aborted, 4.74 when it stopped |

**Jitter** of `/arm_controller/controller_state` while each joint's target was held (two goal 2
and pose 1 sessions of 3 December, factory and the 2 December set). It comes every 33.3 ms, the
driver's `moving_period_ms` of 33, and changes by one encoder step (0.088 deg) in 33 to 100 % of
the changes, at most 0.53 deg; 0.4 to 7.6 changes per 10 s per joint. That is the resolution of
the reading, ten times under the 5 deg tolerance: not the cause.

**The cause**, one table:

| Evidence | J5 |
|---|---|
| #41, 18 Nov, MoveIt from RViz, factory | aborted 2 of 2, 5 deg behind, 2.2 to 2.5 s into the move |
| Breakaway at pose 1, factory | up to 4.5 deg before it moves at 4.5 deg/s, against up to 2.4 at `ready` |
| Same, P 28 / P 32 on J5 (1 Dec) | 2.5 to 3.2 / 2.3 to 3.8 deg, and the move passes at 15 deg/s |
| Feedback | one 0.088 deg step every 33 ms: not the cause |

J5 starts late under the load of the wrist: with the factory P (25), the dead zone of 3 steps and
no start force, the error must grow to several degrees before the servo pushes hard enough. More
P, a start force and a smaller dead zone make it start sooner, and goal 2 then runs 3 of 3
(below). The worst run still lags 4.7 deg, so J5 has the least margin of all the joints.

### The I register stays at 0 (MID to B, 7 December, afternoon)

MID `65 -7 -90 7 0 0` to B `50 -45 -40 -5 15 30`, a gripper-down move, 4 runs per block.

| I | Joint stops | Slips |
|---|---|---|
| 0 (stages P, Z, Z2, and the factory and no-I blocks of the comparison FIN) | 444 | 1 (factory set) |
| above 0 (stages I, I2, P25, P20, F, Z2I, D16) | 559 | 158 |

With I above 0 a joint that stops short builds up force until it jumps, then hunts around the
target in small steps. Setting the target to where the joint stands once it is still (the load
relief) stops the steps, but only after 3 to 4 of them, 0.5 to 13 s after the arrival. Without I
the joint stops a little short and stays there. For more precision later: I 2/2/2/4/2/4 with that
relief.

### Goal 2 of #41 (the acceptance run)

Pose 1 `110 50 50 -30 -30 60` to goal 2 `0 15 15 30 30 -50` at 15 deg/s, the move where J5 broke
the 5 deg path tolerance of #33. J5 peak lag on the way out:

| Set | Runs | J5 peak (deg) |
|---|---|---|
| factory | aborted in run 1 | 5.0 |
| P 24/32/32/28/28/28, the rest factory | 3 of 3, a 4th cut by a false thermal park | 4.47 |
| P 32 everywhere, the rest factory | 4 of 4 | 3.98 |
| the chosen set | 3 of 3 | 4.16 (3.85, 4.16, 4.70) |

Rest error with the chosen set, out / back, against P 24/32/32/28/28/28 alone (the factory set
never finished a run):

| Joint | P alone | Chosen set |
|---|---|---|
| J1 | 0.61 / 0.58 | 0.08 / 0.05 |
| J2 | 1.52 / 1.15 | 1.17 / 0.62 |
| J3 | 0.99 / 0.36 | 0.46 / 0.18 |
| J4 | 0.93 / 1.53 | 0.58 / 1.18 |
| J5 | 0.93 / 0.84 | 0.58 / 0.67 |
| J6 | 0.79 / 0.68 | 0.35 / 0.24 |

J5 still lags 4.7 deg at worst, 0.3 under the tolerance. The arm never takes pose 1, so the values
were chosen on a move of the pick instead.

### The pick move, one gain at a time

The two hover poses of the pick cycle of #232, gripper down, about 150 mm over the bench: A
`60 -34 -34 -22 0 0` over the belt, B `-45 4 -84 -10 0 45` over the place. J5 is at 0 in both,
so for J5 the last blocks tilt it to 15 deg at B. Rest error, out / back (J5 only moves in the
last three):

| Block | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| factory | 1.15 / 0.85 | 1.54 / 0.80 | 0.55 / 1.41 | 1.60 / 1.11 | | 0.71 / 0.70 |
| P 24/32/32/28/28/28 | 0.71 / 0.59 | 1.54 / 0.80 | 0.55 / 1.41 | 1.42 / 1.02 | | 0.62 / 0.61 |
| P 32 everywhere | 0.62 / 0.33 | 1.54 / 0.98 | 0.55 / 1.41 | 1.33 / 0.93 | | 0.62 / 0.61 |
| P mid + start_force 20/20/20/0/20/20 | 0.44 / 0.33 | 1.54 / 0.62 | 0.46 / 1.24 | 1.60 / 1.02 | | 0.44 / 0.35 |
| P mid + start_force 10 everywhere | 0.62 / 0.33 | 1.54 / 0.80 | 0.46 / 1.24 | 1.33 / 0.85 | | 0.53 / 0.52 |
| P mid + start_force 20/20/20/10/0/20 | 0.44 / 0.24 | 1.54 / 0.80 | 0.46 / 1.15 | 1.33 / 0.85 | | 0.44 / 0.35 |
| + dead zone 1 (the chosen set) | 0.27 / 0.15 | 1.37 / 0.45 | 0.28 / 0.89 | 1.16 / 0.67 | | 0.27 / 0.26 |
| chosen set, J5 to 15 deg | 0.18 / 0.15 | 1.19 / 0.45 | 0.28 / 0.89 | 1.16 / 0.67 | 1.47 / 0.96 | 0.27 / 0.17 |
| same, J5 dead zone 3 | 0.18 / 0.15 | 1.19 / 0.45 | 0.28 / 0.89 | 1.16 / 0.76 | 1.65 / 1.23 | 0.27 / 0.17 |
| same, D 4/4/4/8/8/8 | 0.18 / 0.15 | 1.19 / 0.45 | 0.28 / 1.06 | 1.16 / 0.67 | 1.56 / 0.96 | 0.44 / 0.17 |

What each block decided:

| Register | Chosen | Why |
|---|---|---|
| P | 24/32/32/28/28/28 | Halfway between factory and 32. It beats the factory on J1, J4 and J6 (peak lag of J1 3.55 to 2.66 deg). P 32 gains only 0.1 to 0.26 deg more on J1 and J4, and the arm shakes and is louder with it (seen at the arm, side by side on goal 2). J2 and J3 are 32 from the factory |
| start_force | 20/20/20/10/0/20 (#232: 20/20/20/20/10/20) | 20 beats 10 on J1, J2 and J6. On J4, 10 lowers the rest error (1.42 to 1.33 out, 1.02 to 0.85 back). On J5 no gain was measured and it heats: +11 degC in a block at 20, +8 at 10, +4 at 0. #232 raised J4 to 20 and J5 to 10 for MoveIt goals at 15 deg/s ([`moveit_speed`](../moveit_speed/README.md)) |
| dead zone | 1 everywhere | The largest gain of all: the rest error drops on every joint. On J5, moving, 1 against 3: rest 1.47 / 0.96 against 1.65 / 1.23, and the same heat (39 to 47 degC, both from 39) |
| D | factory | 4/4/4/8/8/8 changes nothing beyond one or two encoder steps, either way (also on MID to B) |
| I | 0 | see above |

Oscillation was 0.05 to 0.2 deg RMS in every block. One slip in the 378 joint stops of these
blocks: J6, chosen set, J5 moving.

### Before and after

The pick move (J5 at 0), factory against the chosen set, out / back:

| Joint | Rest, factory | Rest, chosen | Peak lag, factory | Peak lag, chosen |
|---|---|---|---|---|
| J1 | 1.15 / 0.85 | 0.27 / 0.15 | 3.55 / 3.58 | 2.50 / 2.09 |
| J2 | 1.54 / 0.80 | 1.37 / 0.45 | 3.41 / 0.73 | 3.15 / 0.44 |
| J3 | 0.55 / 1.41 | 0.28 / 0.89 | 1.07 / 2.37 | 0.70 / 2.07 |
| J4 | 1.60 / 1.11 | 1.16 / 0.67 | 2.04 / 0.71 | 1.61 / 0.35 |
| J6 | 0.71 / 0.70 | 0.27 / 0.26 | 1.33 / 1.42 | 0.84 / 0.89 |

What is left: J2 stops 1.2 to 1.4 deg short on the way out and J5 about 1.5 deg, both lifting the
load, which without I only a higher P would close. J4 and J5 end a 3-run block at 46 to 49 degC
from 39 to 42.

## First runs: no wait after a write (failed)

The driver read back each register right after the write's ack. These runs wrote the set chosen
on 2 December (P 32 everywhere), like the run below.

| Run | Driver log | Result |
|---|---|---|
| First launch | `Servo gains: joint 1 register 21 did not answer; not activating.` | Refused, 93 ms after the activate line |
| After a power cycle | `Servo gains: joint 1 register 23 did not answer; not activating.` | Refused, 112 ms after the activate line |

The dumps before and after the first launch show the damage: J1's P went from 15 to 32, but J1's
lock (register 55) was left at 0, the EPROM open. No other register changed.

The Atom does the unlock, the write and the lock on the servo bus before it acks on the serial
link: `src/positronic_protocol/test/data/frames_servo_data_20261205_115157.txt`, section
`set_servo_data_j5_r21_same_25`, 2.6 ms. That write was of the value the servo already held. Why a
frame sent right after the ack of a real change loses it is not known; what is known is that
`servo_params.py`, which waits 50 ms after every request, never lost a write.

The fix: the serial thread waits `SerialTiming::servo_write_settle` (50 ms) after each write's
ack before the read-back.

## Run with the wait (passed)

This run wrote the set chosen on 2 December (P 32 everywhere, I 16 on J1 to J3), before the final
values; the check does not depend on the values. The arm was first put back to its factory gains
with
`servo_params.py restore data/servo_params_20261201_122643.json`.

| Step | Result |
|---|---|
| Dump before | Identical to the factory dump `data/servo_params_20261201_122643.json`; lock 1 on every joint |
| First launch | `Servo gains: 8 already set, 28 written.` Activated. 1.85 s from the activate line to the gains line |
| Dump after | All 36 registers equal to the 2 December set; lock 1 on every joint; no read-only register changed |
| Power cycle, launch again | `Servo gains: 36 already set, 0 written.` Activated. 0.13 s from the activate line to the gains line |
| Bad file (`joint_1` `p: 300`) | `servo_gains_file /tmp/bad_gains.yaml: joint_1: p is 300, must be 0-254` in `on_init`: the hardware is not initialized, no frame reaches the servos |

The 8 registers already set are those where the factory value equals the 2 December set: J1
start_force and both dead zones, J2 P, J3 P, J5 both dead zones and J6 start_force.

So the gains are written once and stay through a power cycle; every later launch only reads
them (36 reads, no EPROM write).

## Run it again

On the Jetson, in `make nano-shell`, from the repo root. The driver and `servo_params.py` can't
share `/dev/ttyTHS1`: stop one before starting the other. The outputs go to `log/`, which git
ignores and `make nano-sync` leaves alone; `servo_params.py dump` never overwrites a file, so give
each run new names.

```bash
D=docs/03_verification/servo_gains/data
T=docs/03_verification/servo_gains/tools/servo_params.py
L=log/servo_gains && mkdir -p $L

python3 $T restore $D/servo_params_20261201_122643.json          # factory gains
python3 $T dump $L/servo_params_before_driver.json
ros2 launch positronic_bringup driver.launch.py 2>&1 | tee $L/driver_first_launch.log
python3 $T dump $L/servo_params_after_driver.json
# power-cycle the arm
ros2 launch positronic_bringup driver.launch.py 2>&1 | tee $L/driver_after_power_cycle.log

cp src/positronic_bringup/config/servo_gains.yaml /tmp/bad_gains.yaml
sed -i 's/p: 24, d: 20, i: 0/p: 300, d: 20, i: 0/' /tmp/bad_gains.yaml
ros2 launch positronic_bringup driver.launch.py servo_gains_file:=/tmp/bad_gains.yaml \
  2>&1 | tee $L/driver_bad_file.log
```

With the shipped set, the first launch after the `restore` should print
`Servo gains: 14 already set, 22 written.`: the factory value already equals the chosen one for
D and I on every joint, and P on J2 and J3. The launch after the power cycle
should print `36 already set, 0 written.`

To go back to the factory gains for good, launch with `servo_gains_file:=` (empty: the driver
reads no register) after the `restore`.

## Files

| File | What it is |
|---|---|
| `tools/servo_params.py` | Reads, writes, dumps and restores the gain registers through pymycobot, 50 ms between requests |
| `data/servo_params_20261201_122643.json` | Factory gains, dumped on 1 December 2026 |
| `data/servo_params_chosen_20261207.json` | The chosen set, dumped from the servos on 7 December 2026 |
