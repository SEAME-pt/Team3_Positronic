# Timing budget on the arm (#127)

The measurements behind section 6 of `docs/02_architecture/architecture.md`: the period of every
loop, the time of every safety reaction, and the sum from a trajectory point to the
`/joint_states` message that shows it. The arm runs are of 3 December 2026. The tap of
24 November 2026 (#182, the 13 min run that ended in the overheat cut) is read again here with
the same tools, so the two days stand side by side.

Nothing in this folder needs the arm: the tools read taps written by
`../write_sweep/tools/proxy_tap.py`, and the tests read four excerpts of those taps.

| File | What it is |
|---|---|
| `tools/tap_frames.py` | Reads a tap: the driver's frames, the arm's bytes with their times, the sync-write, the servo status frames, and the statistics line the tools print. |
| `tools/plot_turn.py` | Serial turn: send period, send to ack, send to sync-write, sends with no sync-write in time. Draws the period figure with `--png`. |
| `tools/tap_temps.py` | Temperature reading: time between two readings from a poll while sends go out, and between two `get_servo_temps` when none does. |
| `tools/tap_tracking.py` | Tracking fault: the ramp, the turn where the lag crossed the limit, the time to the stop frame and to the end of its ack. |
| `tools/test_*.py`, `tools/data/` | Unit tests of the four tools and the tap excerpts they read (0.7 to 1.4 s each, 17 to 64 KB). |
| `figures/turn_period_2026-12-03.png`, `figures/turn_period_2026-11-24.png` | Period and jitter of the serial turn on the two days. |
| `figures/period_hist_idle_2026-12-03.png`, `_load_`, `_steps_` | Period of the control loop, drawn by `../rt_profile/tools/analyze_rt.py` and renamed with the date. |
| `data/2026-12-03_rt_profile.txt` | Output of `analyze_rt.py`: control loop idle, under load and with steps; command to motion. |
| `data/2026-12-03_turn.txt`, `data/2026-11-24_turn.txt` | Output of `plot_turn.py`, `tap_turns.py` and `tap_stalls.py` on the 10 min tap of 3 Dec and the 13 min tap of 24 Nov. |
| `data/2026-12-03_turn_other_taps.txt` | `plot_turn.py` on the other four taps of 3 Dec (one late sync-write is in the second tracking tap). |
| `data/2026-12-03_temps.txt` | Output of `tap_temps.py`: arm holding, driver inactive, the 10 min swing, and the arm halted on a fault. |
| `data/2026-12-03_pose_age.txt` | Table of `../pose_age/tools/pose_age_stats.py`, 60 s inside the 10 min swing. |
| `data/2026-12-03_hil_link_timeout.csv` | Six trials of `hil_link_timeout`, columns as in `../link_timeout/link_timeout.md`. |
| `data/2026-12-03_tracking.txt`, `.csv` | Output of `tap_tracking.py` on the three trials, and one row per trial with the times from the tap and from the bag. |
| `data/2026-12-03_stop_acks.txt` | The eight stops in the taps of 3 Dec, each with the end of its ack. |
| `data/2026-12-03_halts.csv` | Heartbeat lost, five trials, written by `../safety_supervisor/tools/halt_latency.py`. |
| `data/2026-12-03_heartbeat_lost_bag.csv` | The same five trials from the bag: last heartbeat received to the HALTING status, the supervisor's own figure, the halt line to "hardware component is inactive", and when J1 stood still. |
| `data/2026-12-03_deadman.csv` | Dead-man check, five trials: the kill and the last supervisor heartbeat to the fault 4 line, and the last `/joint_states` before it. |
| `data/2026-12-03_fault_scripts.csv` | What the fault scripts printed for the ten trials above (the two dry runs on the fake backend left out). |
| `data/2026-12-03_tracking_evening.txt` | Output of `tap_tracking.py` on ten more trials of the tracking fault, run in the evening. |
| `data/2026-12-03_halts_evening.csv`, `data/2026-12-03_heartbeat_lost_bag_evening.csv` | Heartbeat lost, ten more trials with the tap in the path: `halt_latency.py` and the times from the bag. |
| `data/2026-12-03_deadman_evening.csv` | Dead-man check, ten more trials with the tap in the path, from the bag. |
| `data/2026-12-03_stop_on_wire_evening.csv` | The stop frame of those twenty trials on the wire: the last send before it, the end of its ack, when servo 1 stood still and how far it went. |
| `data/2026-12-03_cyclone_rt_profile.txt` | The control loop and command to motion again with CycloneDDS: `analyze_rt.py` on idle, load and steps. |
| `data/2026-12-03_cyclone_halts.csv`, `data/2026-12-03_cyclone_deadman.csv` | Heartbeat lost and dead-man check, ten trials each with CycloneDDS: `halt_latency.py` and the times from the bag. |
| `data/2026-12-03_cyclone_stop_on_wire.csv` | The stop frame of those twenty trials on the wire. |
| `data/2026-11-24_overheat_cut.txt` | The overheat cut of 24 Nov read from its tap: stop, ack, power off, torque off. |

The taps (1 to 25 MB), the bags and the per-cycle CSVs are evidence for the pull request, not
for the repository.

## Conditions on 3 December 2026

- Build `dev` at 988efdb (after #186 and #188), in the `positronic-runtime:nano` container with
  `--ulimit rtprio=99`. The driver logs say SCHED_FIFO 50 for the control loop and 45 for the
  serial thread in every run but the one with the component inactive, which starts no stream.
- RMW: Fast DDS. Four rows cross DDS and are marked "Fast DDS, 3 Dec": the control loop, command
  to motion, the heartbeat and the dead-man check. They were measured again the same evening
  with CycloneDDS: see "With CycloneDDS" below. Since #231 (4 December) every machine runs
  CycloneDDS.
- Arm folded at the rest pose, gripper mounted, factory servo registers, `send_speed` 30, only
  J1 moved, servos between 33 and 44 degC.
- `thermal_park:=false` in every run; the overheat cut at 65 degC stayed on.
- The control loop, the serial turn, the pose age, the temperature and the tracking fault ran
  under `driver.launch.py`: no supervisor, no mission node. The heartbeat and the dead-man check
  ran under `supervised.launch.py`.
- In the serial runs `proxy_tap.py`, a Python process on the normal scheduler, sat between the
  driver and the port. A temperature logger (a second container, once a second) and a
  `docker ps` every 5 s ran next to the driver in the runs of the first three rows below.

## How it was run

| Run | Launch and command | Length |
|---|---|---|
| Control loop | `driver.launch.py thermal_park:=false`, then `../rt_profile/tools/run_rt_profile.sh` idle, load (four busy loops in the shell: `stress-ng` is not in the image) and steps (20 steps of 5 deg on J1) | 10 min, 2 min, 70 s |
| Serial turn, pose age | `PORT=<proxy> POINTS=33 DURATION=600 COOLDOWN=0 ../write_sweep/tools/sweep.sh` (J1 swinging 10 deg through `forward_position_controller`), `pose_age_stats.py --duration 60` from 60 s into it | 10 min |
| Temperature, with sends | `driver.launch.py thermal_park:=false port:=<proxy>`, no command: the active driver sends the held pose at 30 Hz | 2 min |
| Temperature, no sends | the same with `start_inactive:=true`: the component stays inactive and nothing is sent | 2 min |
| Link watchdog | `hil_link_timeout`, as in the driver README, section "Link timeout (#35)" | 6 trials |
| Tracking fault | `driver.launch.py thermal_park:=false tracking_error_deg:=1 port:=<proxy>`, then J1 20 deg in 2 s through `arm_controller`. At 1 deg the lag of a normal move trips the check, so nobody has to hold the arm | 3 trials |
| Heartbeat | `supervised.launch.py` on the Jetson, mission node on the laptop, a J1 move, `kill -9` of the mission node; `halt_latency.py` and a bag on the Jetson | 5 trials |
| Dead-man | the same, `kill -9` of the supervisor | 5 trials |

The runs under `driver.launch.py` used `ROS_DOMAIN_ID` 89, the supervised ones 88.

## Results

All times in ms. p50 and p99 are nearest rank, as in `../write_sweep/tools/tap_turns.py`.

### Loops

| Loop | Set to | n | mean | p50 | p99 | max | Before |
|---|---|---|---|---|---|---|---|
| Control loop, period between two `/joint_states` stamps, idle (Fast DDS, 3 Dec) | 33.3 | 18903 | 33.3 | 33.3 | 34.3 | 36.7 | 10 Nov, no priority: p99 34.0, max 37.7 (18904) |
| The same with the CPUs busy | 33.3 | 3605 | 33.3 | 33.3 | 33.4 | 33.5 | 10 Nov: p99 33.4, max 40.5 |
| The same during the 20 steps | 33.3 | 2104 | 33.3 | 33.3 | 34.3 | 34.9 | 10 Nov: p99 34.1, max 36.3 |
| Serial turn, one `send_angles` to the next | 33.3 | 18483 | 33.3 | 33.3 | 37.8 | 50.2 | 24 Nov, next section |
| `send_angles` to the end of its ack | | 18484 | 2.3 | 2.2 | 5.7 | 26.7 | 24 Nov: 2.0, 2.0, 3.7, 65.3 |
| `send_angles` to the end of the Atom's sync-write | `echo_timeout` 60 | 18484 | 18.1 | 18.0 | 26.9 | 44.0 | 24 Nov: 19.0, 18.8, 27.1, 65.3 |
| Pose age at `read()` | under one period | 1730 | 12.5 | 12.7 | 21.7 | 51.4 | 25 Nov: 26.4, 26.8, 32.9, 54.5 (1801) |
| Temperature, two readings from a poll, with sends | one per send | 3514 | 33.3 | 30.2 | 41.1 | 50.0 | not measured before |
| Temperature, two `get_servo_temps`, no sends | 1000 | 116 | 1006.1 | 1005.5 | 1016.4 | 1017.3 | not measured before |
| `get_servo_temps` to the end of its reply | | 117 | 6.8 | 6.7 | 8.1 | 14.1 | not measured before |

- Control loop, jitter as the glossary of `docs/02_architecture/architecture.md` defines it:
  the lateness of each stamp against the 30 Hz schedule, each stamp minus (first stamp + k x
  33.333 ms), shifted so that the earliest is 0. Idle p50 0.18, p99 1.12, max 3.53 ms; with the
  CPUs busy p99 0.08, max 0.14; during the steps p99 1.07, max 1.62. No stamp is missing in any
  of the three runs, so every k is a cycle that ran.
- Control loop: no period over 50 ms in any of the three runs. Pauses of `/joint_states` (#124,
  ten cycles without a message): none in these runs, in the tracking bags or in the dead-man
  bag. Two in the heartbeat bag, of 333.3 and 366.7 ms between two stamps, both while a trial
  was starting and the supervisor was not yet monitoring. In the bags of the evening fault
  trials of #52 there were ten more, of 233 to 333 ms, also before the supervisor was
  monitoring, and none in the twenty CycloneDDS trials. `../rt_profile/pauses.md` has 333 to
  337 ms on Fast DDS and none on CycloneDDS.
- Serial turn: 30 of the 18483 intervals are over 40 ms (0.16 %), none over 50.2. In 29 of them
  the sync-write of the send before had ended on time, so the send left the Jetson late. 15 of
  the 30 fall at the same fraction of the tap's second.
- Sends with no sync-write within `echo_timeout`: 0 of 18484 in the 10 min tap and 0 of 3515
  with the arm holding. One of the 1290 sends in the tracking taps: the sync-write ended
  115.9 ms after the send and the next send left 1035 ms later (`REPEAT_RETRY`), 10 s before
  the ramp of that trial.
- Pose age: six of the 1730 samples are between 48 and 52 ms, a pose one turn old. The recording
  has 1730 samples in 60 s where 30 Hz gives 1800.
- Temperature with sends: every one of the 3515 sends was followed by a whole poll (six status
  frames with a good checksum) before its sync-write, which is what the driver takes as one
  reading. The interval steps by 10 ms (the Atom's tick), so p50 is 30.2 and not 33.3. In the
  10 min swing 3 sends of 18484 had no whole poll, and the longest interval was 70.1 ms. With the
  arm halted on a fault (first tracking trial, 280 s) the requests came as with the component
  inactive: p50 1005.6, p99 1015.1.

### The serial turn on the two days

| | 24 Nov 2026 (#182) | 3 Dec 2026 |
|---|---|---|
| Tap | 13 min, ended in the overheat cut | 10 min, J1 swinging 10 deg |
| Driver | before #186 and #188: no priority, the gripper read with its own request | SCHED_FIFO, the gripper read from the poll |
| Sends | 18097 | 18484 |
| Period, every interval | mean 43.7, p50 33.3, p99 75.7, max 104.5, sd 19.5 (n=18095) | mean 33.3, p50 33.3, p99 37.8, max 50.2, sd 1.4 (n=18483) |
| Period, nothing between the two sends | mean 30.7, p50 31.8, p99 36.2, max 52.8, sd 3.2 (n=12391) | the same 18483 |
| Period, another request between them | mean 71.9, p50 72.4, p99 77.8, max 104.5 (n=5704) | none |
| Intervals of 200 ms or more | 1, of 1037 ms (`REPEAT_RETRY`) | 0 |
| Send to the end of the sync-write | mean 19.0, p50 18.8, p99 27.1, max 65.3 | mean 18.1, p50 18.0, p99 26.9, max 44.0 |
| No sync-write before the next send | 0 | 0 |
| Sync-write later than `echo_timeout` (60 ms) | 1 of 18097 (0.006 %), 65.3 ms | 0 of 18484 |

![Period of the serial turn, 3 Dec 2026](figures/turn_period_2026-12-03.png)

![Period of the serial turn, 24 Nov 2026](figures/turn_period_2026-11-24.png)

In the one late turn of 24 Nov the ack, the poll and the sync-write reached the tap in one block
of 236 bytes, 65.3 ms after the send: the bytes waited on the Jetson side, so the tap does not
show that the Atom was late. The driver counted it ("1 send_angles got no sync-write") and
waited 1 s before the next send.

Over the eleven taps read with `plot_turn.py` (24 Nov, the five 10 min taps of #186 on 30 Nov,
and the five of 3 Dec) 4 sends of 129891 had a sync-write later than 60 ms (65.3, 119.7, 94.5
and 115.9 ms), and none had no sync-write at all before the next send.

### Safety reactions

| Reaction | Limit | n | Measured | Before |
|---|---|---|---|---|
| Link watchdog: last bytes delivered to the timeout flag of the backend | 200 | 6 | 193.7 to 201.0, mean 198.5 | 10 Nov: 194.0 to 201.3, mean 197.2 (6) |
| Stop frame to the end of its ack | 80 (`ACK_TIMEOUT`) | 8 | 36.4 to 37.3 | 16 Nov: 37 to 39 mean at rest (49), 39 to 43 mid-move (30), 85.8 once |
| Overheat cut: stop frame to the end of its ack | 80 (`ACK_TIMEOUT`) | 1 | 37.3 | 24 Nov is the only run |
| Overheat cut: stop frame to the power off frame | after the ack | 1 | 38.6 | |
| Overheat cut: stop frame to the torque off frame on the servo bus and the power off ack | | 1 | 99.5 | |
| Tracking fault: the `read()` that first saw the lag to the stop frame | 300 | 3 | 300.9, 299.7, 302.3 | 17 Nov, 3 deg, arm held: stop on the wire 12 ms after the fault line |
| Tracking fault: the send that put the target over the limit to the stop frame | | 3 | 334.2, 336.0, 335.8 | |
| Tracking fault: stop frame to the end of its ack | 80 (`ACK_TIMEOUT`) | 3 | 36.9, 36.9, 37.3 | 17 Nov: 50 |
| Heartbeat lost: last mission heartbeat received to the halt (Fast DDS, 3 Dec) | 300 | 5 | 300.6 to 325.7, mean 312.6 | 13 Nov: 304 to 322 (5) |
| Heartbeat lost: halt to the three halt requests answered | | 5 | 96.0 to 139.0 | 13 Nov: 59.8 to 105.7 |
| Heartbeat lost: halt to J1 at rest | | 5 | 301.7 to 325.5, and 488.8 once | |
| Dead-man: last supervisor heartbeat to the fault 4 line (Fast DDS, 3 Dec) | 500 | 5 | 511.7 to 530.6, mean 522.8 | 23 Nov: 509 to 528 (5); 25 Nov: 520 to 532 (2) |

- Stop's ack: `ACK_TIMEOUT` (80 ms, `positronic_hardware/requests.hpp`) is how long the driver
  waits for it. Without the ack by then the stop goes out again in the next turn (#103). In the
  overheat cut the power off follows the stop's ack, or `ACK_TIMEOUT` plus `LATE_REPLY_DRAIN`
  (88 ms) when none comes. The cut does not send the stop again.
- Link watchdog: the tool polls the flag of `SerialArm` every 1 ms. The plugin reads that flag
  once per `read()`, so fault 1 comes up to one period (33 ms) later. That step was not timed.
- Overheat cut: not run again on 3 Dec. The row is the cut of 24 Nov (limit 47 degC, J4), read
  again from its tap; it agrees with the pull request of #182. From the first hot reading to
  the stop cannot be read from the tap: whole polls with J4 at 47 degC came 2.31, 1.14 and
  0.01 s before the stop, and which one started the driver's 1 s (`HOT_FOR`) is not on the wire.
- Tracking fault: run at `tracking_error_deg:=1`, not the default 8. The check runs once per
  `read()` and the fault latches at the first one 300 ms or more after the one that started the
  clock. Nine periods are 300.0 ms: all three trials latched at the ninth, by 0.1 to 0.4 ms on
  the ROS stamps. A ninth `read()` that comes a little early leaves the fault for the tenth, one
  period later. So the stop comes about 300 or 333 ms after the `read()` that saw the lag, and
  one period more after the send that caused it. The first target over the limit was exactly
  1.00 deg ahead in the 0.01 deg of the wire (1.0003 to 1.0005 deg in the bags).
- Heartbeat: the mission node published every 40.0 ms. The supervisor's own log lines say 311,
  310, 301, 306 and 317 ms. From the halt line to "The hardware component is inactive": 40 to
  66 ms. In four trials J1 stood still 139 to 180 ms after the halt line. In the fourth it
  stood for about 130 ms, then moved 0.53 deg more and stood still at 456 ms; the total travel
  after the halt (0.70 to 0.88 deg) is alike in the five. There was no tap in these runs, so
  what was on the wire in that trial is not known.
- Dead-man: the supervisor published every 20.0 ms (22.1 at most between two stamps). From the
  `kill -9` to the fault 4 line: 513 to 524 ms. This is the detection only. `/joint_states`
  stops with the fault (the last message is one period before the fault line, J1 still at 5.0
  to 5.8 deg/s) and there was no tap, so the stop frame, its ack and the travel after the fault
  were not recorded on 3 Dec. On 23 Nov the travel was at most 0.52 deg.

### From a trajectory point to the joint state that shows it

Measured in one piece (Fast DDS, 3 Dec, 20 steps of 5 deg on J1, 20 of 20 usable):

| From | To | mean | min | max |
|---|---|---|---|---|
| The `/joint_states` stamp of the cycle whose `write()` took the new target | the stamp of the first `/joint_states` 0.0035 rad from the start | 166.8 | 166.4 | 167.6 |
| The publication of the target | the same | 195.5 | 189.9 | 198.9 |

Both ends of the first row are cycle stamps, so the result is a whole number of cycles: five in
every step. On 10 Nov it was 191.5 mean, 166.4 to 200.3: five or six cycles. The recorder
publishes the target 0.2 to 4.9 ms after a `/joint_states` message arrives, so every target
waited 23.4 to 31.9 ms for the next cycle: the second row is close to the longest wait, not a mean
over all waits.

The pieces of one period, each measured in its own run:

| Piece | mean | p99 | max |
|---|---|---|---|
| `read()` to the next `send_angles` on the wire (what is left of the period) | 2.7 | | |
| `send_angles` to the end of the sync-write | 18.1 | 26.9 | 44.0 |
| The pose of that turn to the `read()` that takes it (pose age) | 12.5 | 21.7 | 51.4 |
| `/joint_states` stamp to a subscriber on the Jetson (the recorder of the idle run: receive time minus stamp) | 4.0 | 7.5 | 62.3 (the second message of the run; 21.0 without the first three) |

The serial turn and the loop take one period of the five. The other four are the arm: in the
tracking taps the first status frame of servo 1 with a new position came 177, 210 and 209 ms
after the first new target of the ramp went out.

| Sum | ms |
|---|---|
| A point that arrives just before a cycle: 166.8 + 4.0 | 171 |
| A point that arrives just after a cycle: 166.8 + 33.3 + 4.0 | 204 |
| The same with a pause of #124 (333 ms) at that moment | 537 |
| The same with the 367 ms pause seen once on 3 Dec | 571 |

The last two rows are sums. No step of 3 Dec fell in a pause.

### The halts again in the evening, with the tap

The three rows the first runs left open were run again on the same day, same build and same
conditions: the tracking fault ten more times, and the heartbeat and the dead-man check ten
times each with `proxy_tap.py` between the driver and the port, so the stop is seen on the wire.
The heartbeat and dead-man trials are the mission node and supervisor cases of the fault
scripts of #52 (`ROS_DOMAIN_ID` 61, mission node and `move_group` on the laptop).

| Reaction | Limit | n | Measured |
|---|---|---|---|
| Tracking fault: the `read()` that first saw the lag to the stop frame | 300 | 13 | 299.7 to 304.4 in nine trials, 331.8 to 338.2 in four |
| Tracking fault: the send that put the target over the limit to the stop frame | | 13 | 334.2 to 339.3 in nine trials, 368.1 to 372.6 in four |
| Tracking fault: stop frame to the end of its ack | 80 | 13 | 36.7 to 37.4 |
| Heartbeat lost: last mission heartbeat received to the halt (Fast DDS) | 300 | 10 | 307.9 to 325.7, mean 315.1 |
| Heartbeat lost: halt to the three halt requests answered | | 10 | 117.6 to 140.0 |
| Heartbeat lost: halt to J1 at rest (`halt_latency.py`) | | 10 | 213.8 to 335.2, and 415.4 once |
| Heartbeat lost: stop frame to the end of its ack | 80 | 10 | 36.7 to 40.0 |
| Heartbeat lost: stop frame to servo 1 standing still | | 10 | 31.7 to 122.8, and 240.8 once |
| Heartbeat lost: travel of servo 1 after the stop frame | | 10 | 0.09 to 0.62 deg |
| Dead-man: last supervisor heartbeat to the fault 4 line (Fast DDS) | 500 | 10 | 501.5 to 527.3, mean 518.5 |
| Dead-man: stop frame to the end of its ack | 80 | 10 | 36.5 to 39.3 |
| Dead-man: stop frame to servo 1 standing still | | 10 | 31.3 to 35.7 |
| Dead-man: travel of servo 1 after the stop frame | | 10 | 0.00 to 0.26 deg |

- Tracking fault: the thirteen trials (three of the afternoon, ten of the evening) show both
  cases the check allows. In nine the fault latched at the ninth `read()` after the one that
  saw the lag, in four at the tenth, one period later.
- Heartbeat: in 8 of the 10 trials servo 1 did not stand still after the stop frame: after its
  first status frame it went 3 to 5 steps more (0.26 to 0.44 deg), the last one 84 to 302 ms
  after the stop frame. In the fifth trial it stood from 32 to about 200 ms before it went on. It
  is the pattern of the fourth trial of the afternoon. Why the stop held in trials 6 and 10 and
  not in the others is not known. After the stop frame the driver sent only requests
  (`get_angles` about every 10 ms and one other request every 100 ms) and the Atom sent one
  sync-write, 37 ms after the stop. What moved the servo is not known (#236).
- Dead-man: the stop frame leaves one period after the last send, in the `read()` that latches
  fault 4, and servo 1 stands still in the first status frame after it (the poll is about
  every 10 ms after a stop). From the `kill -9` of the supervisor to the fault 4 line: 488 to
  527 ms.
- In both cases the pose read with pymycobot after the trial, with the driver stopped, showed
  the arm standing: J1 at 8.87 to 9.31 deg after the heartbeat trials and 9.84 to 9.93 deg
  after the dead-man trials.

## What differs from the older runs

- Control loop: the max under load went from 40.5 ms (10 Nov, no priority) to 33.5 ms (3 Dec,
  SCHED_FIFO). That fits the priority of #186, but the two days differ in more than the
  priority: not isolated. With the busy loops the period spreads less than idle (sd 0.01
  against 0.37 ms); why was not tested.
- Command to motion: five cycles in all 20 steps, against five or six on 10 Nov. With the same
  build, the CycloneDDS run had one step of six cycles, so six is still possible. ADR 0008 has
  195 ms for `write()` to first motion (24 to 26 Nov, 10 steps, #133). Its method is not written
  there, so it is not compared with the 166.8 ms here.
- Serial turn: against 24 Nov the 72 ms intervals are gone (#188: no separate gripper request)
  and the spread of the plain intervals went from 3.2 to 1.4 ms. On 30 Nov it was already 1.6 to
  1.7 ms without the priority of #186 and 1.4 to 1.9 ms with it, so the drop is not the
  priority's. Against the three taps
  of 30 Nov with the same priority (3, 3 and 0 intervals over 40 ms with nothing between; p99
  36.1 to 36.8) 3 Dec has more late sends: 30, p99 37.8. The temperature logger and the
  `docker ps` loop did not run on 30 Nov; the cause was not isolated.
- Pose age: half of the 26.4 ms of 25 Nov in the driver README. The 12.5 ms of 3 Dec fits the
  taps (the sync-write ends 18.1 ms after the send, which leaves 15.2 ms to the next send, and
  the `read()` comes before that send) and the tracking bags of the same day (12.4 to 12.8 ms
  while the driver sends). On 25 Nov the arm followed a `joint_trajectory_controller`
  trajectory without the tap; on 3 Dec it followed the swing of `sweep.sh` through the tap,
  with FIFO threads. Which of these halves the age was not tested.
- Heartbeat: the halt requests took 96.0 to 139.0 ms (117.6 to 140.0 in the evening trials)
  against 59.8 to 105.7 on 13 Nov. That fits the stop waiting for its ack since #103 (37 ms):
  not isolated.
- Tracking fault: the run of 17 Nov used 3 deg and a hand on the arm, and timed the stop from
  the fault line. The run of 3 Dec times it from the lag on the wire.

## With CycloneDDS

The four DDS rows again on 3 December, 18:03 to 18:40, with the package and the
`docker/cyclonedds.xml` of #231 (the CycloneDDS switch of #142). The images were the ones above
plus `ros-jazzy-rmw-cyclonedds-cpp` (eight packages installed, none upgraded), on the Jetson and on the
laptop. Same build, scripts and conditions as with Fast DDS: only the RMW changed. The image built
from the Dockerfile of #231, which the Jetson runs since 4 December, was not measured.

| Row | Fast DDS | CycloneDDS |
|---|---|---|
| Control loop, period between two `/joint_states` stamps, idle (18903) | p99 34.3, max 36.7 ms | p99 34.3, max 34.8 ms |
| Control loop, under load | max 33.5 ms | p99 33.4, max 33.5 ms |
| Command to motion, `write()` to the first joint state change (20 steps) | mean 166.8, 166.4 to 167.6 ms | mean 168.4, 166.3 to 199.5 ms |
| Heartbeat lost: last mission heartbeat received to the halt (10) | 307.9 to 325.7, mean 315.1 ms | 301.8 to 318.9, mean 312.6 ms |
| Dead-man: last supervisor heartbeat to the fault 4 line, from the bag (10) | 501.5 to 527.3, mean 518.5 ms | 501.4 to 528.9, mean 515.0 ms |
| Stop frame to the end of its ack (20) | 36.5 to 40.0 ms | 36.5 to 39.2 ms |

- Every row is within a few ms of Fast DDS, the spread of the trials, but for one step of
  command to motion (next point).
- Command to motion: 19 of the 20 steps showed in the fifth cycle, as with Fast DDS, and one in
  the sixth (199.5 ms).
- Servo 1 after the stop frame went on more than 0.3 deg in 3 of the 10 heartbeat trials (8 of 10
  with Fast DDS), and in one dead-man trial: in trial 8 it went 0.44 deg in all and stood still
  only 1853.5 ms after the stop frame, with only requests on the wire. With Fast DDS every
  dead-man trial stood still within 36 ms. The stop frame on the wire looks the same with both;
  with ten trials each, whether the RMW plays a part is not known (#236).

## Not measured, or to measure again

- The 10 min swing without the temperature logger and the `docker ps` loop, with the driver log
  kept: the 30 late sends.
- The overheat cut. It powers the servos off, so the arm falls and must be held.
- The pose age on the trajectory of `../pose_age/README.md`, with a time column.
- With 1 to 13 samples the safety rows give a range, not a p99 or a max.
- J1 reads falsely hot in single status frames with a good checksum: 24 frames 10 degC or more
  over its 43 degC in the 10 min tap, 68 degC the highest. The cut (65 degC for 1 s) does not
  trip on one frame.

## How to make the numbers again

```bash
T=docs/03_verification
python3 $T/rt_profile/tools/analyze_rt.py idle/cycles.csv load/cycles.csv steps/cycles.csv \
  --rate 30 --figure-dir $T/timing_budget/figures
python3 $T/timing_budget/tools/plot_turn.py tap_B1.csv \
  --png $T/timing_budget/figures/turn_period_2026-12-03.png --title '3 Dec 2026'
python3 $T/write_sweep/tools/tap_turns.py tap_B1.csv
python3 $T/timing_budget/tools/tap_temps.py tap_D.csv tap_D0.csv
python3 $T/timing_budget/tools/tap_tracking.py tracking_1/tap.csv tracking_2/tap.csv \
  tracking_3/tap.csv
```

## Tests

```bash
python3 -m pytest docs/03_verification/timing_budget/tools
```

71 tests, no ROS and no arm. Each tool is run on an excerpt of a real tap (the normal case),
on taps that are missing, empty, cut in the middle of a frame or without the frames it looks
for (the failure path), and at its edges: an interval exactly at a threshold, a reply exactly
at the end of the wait, a lag exactly at the limit, lost status frames within and past the
driver's 100 ms bridge, a bad checksum, a voltage or a temperature just inside and just outside
the driver's range.
