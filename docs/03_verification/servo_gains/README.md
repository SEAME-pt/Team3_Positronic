# Servo gains written by the driver (#160)

Evidence that the driver puts the chosen gains in the servos at activate, leaves them alone once
they are there, and refuses a bad gains file. Run on the real arm on 7 December 2026.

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

The values the driver writes are `src/positronic_bringup/config/servo_gains.yaml`, the set chosen
on 2 December 2026 (`data/servo_params_chosen_20261202.json`):

| Joint | P | D | I | start_force | dead_zone_cw | dead_zone_ccw |
|---|---|---|---|---|---|---|
| J1 | 32 | 4 | 16 | 0 | 3 | 3 |
| J2 | 32 | 4 | 16 | 20 | 1 | 1 |
| J3 | 32 | 4 | 16 | 20 | 1 | 1 |
| J4 | 32 | 8 | 2 | 20 | 1 | 1 |
| J5 | 32 | 8 | 2 | 25 | 3 | 3 |
| J6 | 32 | 8 | 4 | 0 | 1 | 1 |

## First runs: no wait after a write (failed)

The driver read back each register right after the write's ack.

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

The arm was first put back to its factory gains with
`servo_params.py restore data/servo_params_20261201_122643.json`.

| Step | Result |
|---|---|
| Dump before | Identical to the factory dump `data/servo_params_20261201_122643.json`; lock 1 on every joint |
| First launch | `Servo gains: 8 already set, 28 written.` Activated. 1.85 s from the activate line to the gains line |
| Dump after | All 36 registers equal to `servo_gains.yaml`; lock 1 on every joint; no read-only register changed |
| Power cycle, launch again | `Servo gains: 36 already set, 0 written.` Activated. 0.13 s from the activate line to the gains line |
| Bad file (`joint_1` `p: 300`) | `servo_gains_file /tmp/bad_gains.yaml: joint_1: p is 300, must be 0-254` in `on_init`: the hardware is not initialized, no frame reaches the servos |

The 8 registers already set are those where the factory value equals the chosen one: J1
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
sed -i 's/p: 32, d: 4, i: 16/p: 300, d: 4, i: 16/' /tmp/bad_gains.yaml
ros2 launch positronic_bringup driver.launch.py servo_gains_file:=/tmp/bad_gains.yaml \
  2>&1 | tee $L/driver_bad_file.log
```

To go back to the factory gains for good, launch with `servo_gains_file:=` (empty: the driver
reads no register) after the `restore`.

## Files

| File | What it is |
|---|---|
| `tools/servo_params.py` | Reads, writes, dumps and restores the gain registers through pymycobot, 50 ms between requests |
| `tools/joint_step.py`, `tools/moveit_joint_goal.py` | The step and MoveIt goal runs used to choose the gains (1 to 3 December) |
| `data/servo_params_20261201_122643.json` | Factory gains, dumped on 1 December 2026 |
| `data/servo_params_chosen_20261202.json` | The chosen set, 2 December 2026 |
