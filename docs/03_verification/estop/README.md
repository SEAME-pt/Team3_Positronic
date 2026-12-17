# Emergency stop under fault injection (#52)

Evidence that the arm halts when something fails while it moves. Seven faults were injected on
the real arm on 3 December 2026, each by a script of `scripts/fault`, 38 trials in all, and
again on 4 December, one trial of each case and two of the link case, with the scripts as they
are here but for the route check of `drop_link.py` and the wait for the refusal in
`bad_data.py`. The stop, `move_group` and link cases then ran with CycloneDDS, the RMW of #231:
five trials. Each trial has a timestamped log in `data/`. An eighth case, the driver killed, ran
three times on 4 December for #236, with CycloneDDS, and
[After the halt](#after-the-halt-servo-1-goes-on-to-the-last-target-236) says why J1 goes on
after every halt.

On 10 December the seven cases of #52 ran once more on the arm, in front of members of the
team, on `dev` with CycloneDDS on both machines: [Live rehearsal](#live-rehearsal-10-december).

In every trial J1 moves 20 deg out from where it stands (about 1 deg) and back, at about
5 deg/s, and the fault comes 1.5 s after the move is sent. In the two bad-data cases the script
moves J1 itself, by steps of 0.17 deg at 30 Hz.

## Halt times

All times in ms, from the fault. Travel in deg. "n" is the number of trials: every trial ended
as the row says.

| Case | Script | n | What halts the arm | Halt decided | Arm at rest | Travel from the fault | Travel after the halt | Supervisor at the end |
|---|---|---|---|---|---|---|---|---|
| Stop command | `stop.py` | 3 | the supervisor, on its stop service | 4 to 51 | 284 to 389 | 0.70 to 1.06 | 0.62 to 0.79 | STOPPED, STOP_SERVICE |
| `move_group` killed, then a stop command | `kill_node.py move_group` | 3 | nothing at the kill: the arm goes on. The stop the script sends 1 s later | 4 to 5 after the stop | 278 to 294 after the stop | 0.52 to 0.70 from the stop | 0.52 to 0.70 | STOPPED, STOP_SERVICE |
| Mission node killed | `kill_node.py mission_node` | 10 | the supervisor, 300 ms without the mission heartbeat | 280 to 313 | 518 to 702 | 1.93 to 2.46 | 0.26 to 1.05 | STOPPED, HEARTBEAT_LOST |
| Link between laptop and Jetson down for 5 s | `drop_link.py` | 3 | the supervisor, 300 ms without the mission heartbeat | 311 to 327 after the last heartbeat | 237 to 358 after the halt | 2.11 to 2.64 | 0.26 to 0.88 | STOPPED, HEARTBEAT_LOST |
| Bad data: J1 commanded to 173 deg, past its limit | `bad_data.py limit` | 3 + 3 with the tap | the driver: it refuses the command and stops the arm (#34) | 28 to 38 | 31 to 55 after the stop frame (the 3 with the tap) | 0.00 to 0.44 up to the last `/joint_states` | 0.35 to 0.53 after the stop frame (the 3 with the tap) | STOPPED, FAULT_DATA_LOST |
| Bad data: NaN | `bad_data.py nan` | 3 | nothing, as designed: the controller drops the message | dropped in 4 to 6 | the arm goes on to its last good command | 0.43 to 0.79 | no halt | MONITORING |
| Supervisor killed | `kill_node.py safety_supervisor` | 10 | the driver's dead-man check, 500 ms without the supervisor heartbeat (#136) | 488 to 527 | 31 to 36 after the stop frame | 2.55 to 2.90 up to the fault 4 line | 0.00 to 0.26 after the stop frame | killed by the script |
| Driver killed (#236) | `kill_node.py ros2_control_node` | 3 with the tap | nothing: no software is left to send the stop. The supervisor halts, but its three requests get no answer | 194 to 216 | not seen: no status frame after the kill | not seen from ROS. About 0.4 to 0.5 after servo 1's last status frame (pymycobot, after the trial) | no stop sent | STOPPED, FAULT_DATA_LOST, hardware not confirmed |

Where each column comes from:

- **Halt decided:** the script's line "fault -> error line", from the fault to the log line of
  the halt (`HALT (...)`, "Command refused", "fault 4 latched"). Both instants are taken on the
  machine the script runs on, the second when the line arrives on `/rosout`, so from the laptop
  this includes the trip over the network. The two timeouts count from the last heartbeat
  received, not from the fault, so values under 300 and 500 ms appear. For the link case it is
  `heartbeat_to_halt_ms` of `../safety_supervisor/tools/halt_latency.py` on the Jetson.
- **Arm at rest:** the script's line "fault -> zero velocity": the first of three
  `/joint_states` messages in a row with every joint under 0.02 rad/s (1.15 deg/s). That
  velocity is the driver's filtered estimate: at 5 deg/s it comes about 30 to 200 ms after the
  arm stopped (67 to 167 ms in the mission node trials). For the link case it is `rest_ms` of `halt_latency.py` on the Jetson, because
  nothing reaches the laptop while the link is down. For the supervisor case it is read from the
  serial tap (`../write_sweep/tools/proxy_tap.py` between the driver and the serial port, which
  logs every frame): the first status frame of servo 1 after the stop frame (the stop command
  the driver sends to the arm) from which servo 1 stays within one step.
- **Travel from the fault:** the script's line "travel after it", how far J1 went from the fault
  to the last `/joint_states` the script received. Most of it comes before the halt, while the
  timeout runs, so it grows with the speed of the arm.
- **Travel after the halt:** `travel_deg` of `halt_latency.py`, from the supervisor's trigger to
  rest. For the supervisor case, servo 1 on the serial tap, from its last status frame before
  the stop frame to its last one in the tap.

## What each case shows

- **Stop command.** The supervisor answers its stop service, deactivates the hardware component
  (the driver sends the stop to the arm), cancels the goals and switches the controllers off. The
  three halt requests were answered in 92 to 120 ms.
- **`move_group` killed.** The move is the script's own goal to `arm_controller`, not one
  `move_group` sent. The case shows that nothing reacts when `move_group` dies and that a goal
  already in the controller goes on: an action server does not cancel a goal when its client
  dies. A trajectory that `move_group` itself was executing was not tested. The script sends a
  stop 1 s after the kill and the arm halts as in the first case.
- **Mission node killed.** The supervisor says "No mission heartbeat for 3xx ms (limit 300 ms)"
  and halts. From the last heartbeat it received to the halt: 307.9 to 325.7 ms. From the halt to
  J1 at rest: 213.8 to 335.2 ms, and 415.4 ms in the fifth trial. On the serial tap servo 1 did
  not stand still after the stop frame in 8 of the 10 trials: after its first status frame
  (31 to 33 ms after the stop frame) it went 3 to 5 steps more (0.26 to 0.44 deg), the last one
  84 to 302 ms after the stop frame, and stood 0.82 to 0.91 deg short of the last target sent.
  In trials 6 and 10 it went one step (0.09 deg) and stood. In the supervisor-killed trials it
  stood from its first status frame (one step 2.67 s later in trial 3). On the wire the trials
  look the same: the last send 17 to 30 ms before the stop frame (21 and 17 ms in trials 6 and
  10), one sync-write from the Atom to the servos 37 to 40 ms after it, then only requests.
  Servo 1 comes to rest short of the last goal it was given, 10 to 15 steps here, and at the
  stop frame it was 15 to 16 steps behind that goal, so it went 0 to 6 steps further
  ([After the halt](#after-the-halt-servo-1-goes-on-to-the-last-target-236)).
- **Link down.** The script sets the laptop's interface to the Jetson down for 5 s. The
  supervisor loses the mission heartbeat and halts, as in the case before. When the link is
  back the supervisor is still STOPPED: nothing resumes the arm. In trial 2 the script's own
  goal cancel at the end got no answer ("the cancel was NOT confirmed"), with the supervisor
  already STOPPED and the hardware stopped.
- **Bad data, past the limit.** The driver logs "Command refused, arm halted: joint
  'joint2_to_joint1' = 3.0194 rad (173.00 deg), above upper limit" 36 to 38 ms after the command,
  asks the arm to stop without waiting for its ack, and the hardware component goes down with an
  error. The refusal sets no fault code, so the supervisor only sees the driver's data stop: it
  halts on FAULT_DATA_LOST 263 to 269 ms after the command. `/joint_states` stops with the
  component (J1 went 0.18 to 0.44 deg up to the last message). Three more trials ran the same
  evening with the serial tap: the refused target never reaches the wire (the last send asks for
  J1 at 7.72 deg), the stop frame leaves 34 to 45 ms after the last send, its ack ends 36.8 to
  38.1 ms after it, servo 1 stands still 31 to 55 ms after it, 0.35 to 0.53 deg further, and no
  send follows. pymycobot read J1 at 6.76 deg after each trial, standing. This is the halt on a
  joint limit of the M1 demo. The lines `Not acceptable
  command interfaces combination` after the refusal are ros2_control noise, as in
  `../overtemp_on_the_arm/README.md`.
- **Bad data, NaN.** `forward_position_controller` drops the message ("Non-finite value
  received. Dropping message") 4 to 6 ms after it is published. J1 goes on 0.43 to 0.79 deg
  towards the last good command and ends 0.88 to 0.96 deg short of it, and the supervisor stays
  in MONITORING. Only `/forward_position_controller/commands` was tested, a controller the script
  loads in the place of `arm_controller`. A NaN that reached the driver would be refused by its
  check (`joint_limit_check.hpp`): not tested here.
- **Supervisor killed.** The driver gets no supervisor heartbeat for 500 ms, latches fault 4
  ("Arm halted, targets held") and sends the stop. Up to the fault 4 line J1 went 2.55 to
  2.90 deg.
  `/joint_states` stops with the fault, so the stop is read from the serial tap: the ack of the
  stop frame ends 36.5 to 39.3 ms after it and servo 1 stands still in its first status frame
  after the stop, 31 to 36 ms after it.
- **Driver killed (#236).** `ros2_control_node` is killed with `kill -9`. The supervisor says
  "No usable driver/fault_code on '/dynamic_joint_states' for 2xx ms" and halts on
  FAULT_DATA_LOST, but its three halt requests go to a controller manager that is gone: each
  waits 500 ms, and the supervisor ends STOPPED about 1.55 s after the halt, without the
  hardware's confirmation, as the script expects. No stop frame goes to the arm and nothing
  else does: the driver's last frame is a send_angles with J1 at 8.55 deg, in all three trials.
  Servo 1 was then 16 steps (1.4 deg) behind the goal the Atom wrote for it, at about 5 deg/s.
  After the kill the tap ends, because `proxy_tap.py` stops when the driver closes its end of the
  port, and nothing else asks the Atom for its servos. pymycobot read J1 at 7.64 to 7.73 deg
  after each trial, standing: 0.82 to 0.91 deg short of the last target, about 0.4 to 0.5 deg
  further than its last status frame. Exit code 0 in the three trials and in the two runs with
  the fake backend. Only the power plug stops the arm here.

## Conditions

- Build `dev` at 988efdb, RMW Fast DDS, `ROS_DOMAIN_ID` 61.
- Jetson: `ros2 launch positronic_bringup supervised.launch.py thermal_park:=false` in the
  `positronic-runtime:nano` container, a bag and `halt_latency.py`. The park was off because
  false temperature readings (one of 74 degC) started it during the #160 runs of the same day.
  The driver's cut at 65 degC stayed on and the temperatures were logged during the runs.
- Laptop: the mission node and `move_group`, each in a dev container.
- Arm upright, at the rest pose of the runs (J2 0, J3 5, J4 32 deg), gripper mounted, factory
  servo registers, the hottest servo at 43 to 46 degC at the end of each trial (two single
  readings of 48 degC on J1).
- Two people, one with a hand on the power plug, bench clear.
- The mission node and supervisor cases, and three more limit trials, ran with the serial tap.
  After each of those trials the driver was stopped and the arm's angles were read with
  pymycobot.
- The scripts changed after these trials. The version here, but for the route check of
  `drop_link.py` and the wait for the refusal in `bad_data.py`, ran on the arm on 4 December
  (next section). What changed:
  - The node cases are one script, `kill_node.py` (the supervisor case was
    `kill_supervisor.py`).
  - A run needs a terminal for its Enter. On 3 December the Enter came from a pipe, with the two
    people at the bench.
  - A case fails when the supervisor halts for another reason than the case's, when the
    hardware component does not confirm the halt (in the driver-killed case: when it does), and
    in the limit case without the driver's "Command refused" line.
  - "Arm at rest" is read from the rest the run ends in. On 3 December it was the first three
    messages at rest after the fault.

## Again on 4 December, before the route check of `drop_link.py`

One trial of each case and two of the link case, run as on 3 December ("How a trial runs") with the
same build, Fast DDS, `ROS_DOMAIN_ID` 61 and `thermal_park:=false`, without the serial tap. No
person typed the Enter: the runner gave it through a terminal of `script`, with a person at the
plug. So these runs are no evidence for the check that a person answers. The hottest servo was
at 32 to 39 degC at the end of the trials (no reading for the stop case and the first link
trial).

| Case | Exit code | Halt decided | Arm at rest | Travel from the fault | Supervisor at the end |
|---|---|---|---|---|---|
| Stop command | 0 | 10 | 316 | 0.71 | STOPPED, STOP_SERVICE |
| `move_group` killed, then a stop command | 0 | 5 after the stop | 311 after the stop | 0.61 from the stop | STOPPED, STOP_SERVICE |
| Mission node killed | 0 | 304 | 553 | 2.11 | STOPPED, HEARTBEAT_LOST |
| Link down for 5 s | 2, then 0 | 306 and 323 after the last heartbeat | 278 and 293 after the halt | 2.64 in the second trial | STOPPED, HEARTBEAT_LOST (the script said MONITORING in the first trial, from before the cut) |
| Bad data: past the limit | 0 | 9 ("Command refused") | not seen from ROS | 0.27 up to the last `/joint_states` | STOPPED, FAULT_DATA_LOST |
| Bad data: NaN | 0 | dropped in 6 | J1 held, 1.00 deg short of the last good command | 0.53 | MONITORING |
| Supervisor killed | 0 | 521 (fault 4) | no tap: not seen | 2.46 up to the last `/joint_states` | killed by the script |

- `move_group`: 1 s after the kill the arm still moved at 6.5 deg/s, as on 3 December.
- Link down, first trial: on the Jetson the supervisor halted the arm as in the other trials,
  but the laptop's network did not come back. The Wi-Fi joined again 9 s after the cut,
  NetworkManager logged that it could not configure the default route, and ssh to the Jetson
  said "Network is unreachable" for about 12 min, until the connection was brought up by hand.
  The script saw nothing from the Jetson, said that nothing had stopped the arm, and ended with
  exit code 2. `drop_link.py` now keeps the routes of the interface from before the cut and,
  when nothing comes back from the Jetson, says which are missing and that what the arm did is
  not known from the laptop. On 10 December it ran on the arm and the network came back, so the
  path for missing routes did not run. The second trial passed.

## With CycloneDDS, 4 December (#231)

#231 made CycloneDDS the RMW of the containers, with `docker/cyclonedds.xml`. The stop,
`move_group` and link cases ran again with it, as in the section before: the same build,
`ROS_DOMAIN_ID` 61, `thermal_park:=false`, no serial tap, the Enter given by the runner. The
Jetson ran the `positronic-runtime:nano` image of #231, the laptop a dev container, both with
that `cyclonedds.xml`. The scripts were those here with the changes of #236 to `common.py`,
`kill_node.py` and `trial.py` (its driver killed case: these three cases are checked the same
way), and `drop_link.py` without the route check. The hottest servo was at 35 to 37 degC at the
end of each trial.

| Case | n | Exit code | Halt decided | Arm at rest | Travel from the fault | Travel after the halt | Supervisor at the end |
|---|---|---|---|---|---|---|---|
| Stop command | 1 | 0 | 5 | 318 | 0.97 | 0.97 | STOPPED, STOP_SERVICE |
| `move_group` killed, then a stop command | 1 | 0 | 5 after the stop | 302 after the stop | 0.96 from the stop | 0.79 | STOPPED, STOP_SERVICE |
| Link down for 5 s | 3 | 0 | 303 to 325 after the last heartbeat | 278 to 327 after the halt | 2.46 to 2.64 | 0.53 to 0.79 | STOPPED, HEARTBEAT_LOST |

- Halt decided and arm at rest are within the values with Fast DDS of 3 and 4 December, but
  for one link trial: 303 ms after the last heartbeat, against 306 to 327.
- J1 went further after the halt in the stop and `move_group` trials: 0.97 and 0.79 deg,
  against 0.62 to 0.79 and 0.52 to 0.70 with Fast DDS. One trial of each: no cause is drawn
  from it.
- `move_group`: 1 s after the kill the arm still moved at 5.4 deg/s.
- Link down: the laptop's network came back by itself after the three cuts. In trial 2 the
  script's goal cancel at the end got no answer, as in trial 2 of 3 December with Fast DDS. In
  trial 3 CycloneDDS printed 113 lines "ddsi_udp_conn_write ... failed with retcode -1" while
  the link was down. They are left out of the log, where one line says so.

## After the halt: servo 1 goes on to the last target (#236)

After every halt above J1 went on a little. #236 found why on 4 December, from the serial tap of
123 trials with a stop frame: the 20 mission node trials of 3 December, ten more on 4 December
with J1 at 15 deg/s (the mission script with a faster move, a copy outside the repository), and
93 with pymycobot alone, without the driver, at 5 and 15 deg/s. The three driver-killed trials
ran the same day. On 4 December: the image of the CycloneDDS runs of 3 December
(`positronic-runtime:nano-cyc`), `thermal_park:=false`, `ROS_DOMAIN_ID` 61, factory servo
registers, two people, one with a hand on the plug. Only J1 was measured.

What servo 1 does:

- The Atom passes each send to the servos as one sync-write: for each servo the goal
  (register 42) and acceleration 50, and for servo 1 a speed of 510 steps/s. Servo 1's own
  target (registers 67-68, bytes 16-17 of its status frame) reaches that goal in a median 24 ms
  at 5 deg/s and 55 ms at 15 deg/s with the driver (26 and 57 ms with pymycobot), and its
  position follows about 11 steps + 60 ms × its speed in steps/s behind it, 14 steps at 5 deg/s
  and 21 at 15 (factory gains P 15, D 20, I 0).
- The Atom's stop writes goal 2048, speed 0 and acceleration 0 to every servo 37 to 40 ms after
  the stop frame. Servo 1's own target then stops, about 10 steps further if it was still
  moving. With the driver's stream that target has already reached the last goal, so the stop
  changes nothing: in 7 of the 28 pymycobot trials at 15 deg/s without a fix the stop never
  reached the servos, and servo 1 went 0.20 to 1.86 deg, against 0.35 to 2.14 deg in the 21
  where it did.
- With one far target the stop does cut the move. In 7 pymycobot trials with one send_angles,
  stopped during the move at about 20 deg/s, the Atom's stop reached the servos 38 ms after the
  stop frame, and servo 1's own target went 10 to 11 steps further than in its last status frame
  before that and stood still 78 to 107 ms after the stop frame. Servo 1 went 3.5 to 3.8 deg and came to rest 10 to 11 steps short of its own target,
  10.4 to 11.0 deg short of the goal. These trials are not among the 123 of the bound below.

So with the driver's stream, after any halt J1 goes on to the last target the driver sent (the
trajectory's point of the last period) and comes to rest 9 to 15 steps short of it. The travel
is how far servo 1 was behind it, less those steps: it grows with the speed, and with anything
that holds J1 back during the move (a load, a hand: not measured). Time 0 is the stop frame:

| Trials | n | Speed, deg/s | Travel after time 0, deg | Short of the last goal, steps |
|---|---|---|---|---|
| Mission node killed, 3 December, Fast DDS | 10 | 5 | -0.01 to 0.55 | 10 to 15 |
| Mission node killed, 3 December, CycloneDDS | 10 | 5 | 0.06 to 0.67 | 10 to 14 |
| Mission node killed, 4 December, CycloneDDS | 10 | 15 | 1.38 to 1.75 | 9 to 10 |
| pymycobot, no fix | 9 | 5 | 0.03 to 1.01 | 9 to 14 |
| pymycobot, no fix | 28 | 15 | 0.20 to 2.14 | 9 to 13 |

In the mission node trials servo 1's last step came 84 to 302 ms after the stop frame at
5 deg/s (Fast DDS, the 8 trials with more than one step) and 131 to 451 ms after it at 15 deg/s.

**The bound.** In the 123 trials, the fixes below included, all with servo 1's factory gains,
servo 1 never went past the last goal written before time 0: it came to rest at least 9 steps
(0.79 deg) short of it. One row per trial is in the pull request of #236. Every target the
driver sends has passed its joint limit check (#34), so with these gains a halt leaves J1
inside its limits. The 9 steps are the error at rest of the factory gains: with the gains of
#160 the bound is not measured. Left out of the 123: `stream15_hold_h4`, with only 3 status
frames of servo 1 in the 1.4 s after the stop (at 2.1 s it was 11 steps short of its last
goal), and the 36 earlier pymycobot trials with a stop frame of 4 December, run before the table per
trial: 33 in the morning and 3 register reads at 14:34. 13 of them streamed at 5 deg/s: in the
12 with status frames after the stop, servo 1 ended 9 to 12 steps short of its last goal.

**Three fixes in the driver were tried and none is kept.** Each ran with pymycobot, first at
5 deg/s, then at 15. None held servo 1 better than the stop alone. With the two fixes before the
stop, J1, read with pymycobot after each trial, ended in the same range as without one at the
same goal (17.1 to 18.3 deg
with acceleration 0 and 16.9 to 18.3 with acceleration 150, against 16.8 to 18.3 without; 21.4
to 22.5 deg with the send before the stop, against 21.4 to 22.6 without). The send after the
stop reached the same furthest point, then took J1 back (table below). Servo 1 finishes its
move to the old goal before it takes a goal behind it, with acceleration 0 or 150.

| Fix, at 15 deg/s | n | Furthest after time 0, deg |
|---|---|---|
| None | 28 | 0.20 to 2.14 |
| send_angles with the angles read, after the stop | 7 | 0.20 to 1.96, then back by up to 1.58 |
| send_angles with J1 at its predicted position, before the stop | 10 | 0.21 to 2.17 |
| Servo 1's goal written directly (0x52), acceleration 0 | 10 | 0.21 to 3.49 |
| The same, acceleration 150 | 10 | 0.45 to 3.41 |

- Time 0 is the first frame of the fix when it went before the stop.
- The send after the stop landed 67 to 139 ms after it in 6 of the 7 trials and was lost in
  one. Servo 1 then moved back in 5 of the 6.
- The low values of the send before the stop are trials where the Atom lost the last sends of
  the stream: pymycobot does not wait for the Atom's answer, the driver does.
- `0x52` writes one byte per frame (the Atom unlocks register 55, writes the byte, locks it
  again) and two bytes are refused. So the fix wrote the acceleration, then the low byte of the
  goal.

## Live rehearsal, 10 December

The seven cases of #52 once, the mission node twice: 8 trials. The driver-killed case (#236) did
not run. `dev` at f66b735, built on the laptop and on the Jetson, CycloneDDS with
`docker/cyclonedds.xml` on both, `ROS_DOMAIN_ID` 52, `thermal_park:=false`, no serial tap, the
Enter given by the runner. The driver wrote the servo gains of `servo_gains.yaml` (#160) at
activate: the trials of 3 and 4 December had the factory gains. The hottest servo was at 42 to
43 degC.

| Case | n | Exit code | Halt decided | Arm at rest | Travel from the fault | Travel after the halt | Supervisor at the end |
|---|---|---|---|---|---|---|---|
| Stop command | 1 | 0 | 55 | 365 | 1.06 | 0.62 | STOPPED, STOP_SERVICE |
| `move_group` killed, then a stop command | 1 | 0 | 17 after the stop | 297 after the stop | 0.61 from the stop | 0.61 | STOPPED, STOP_SERVICE |
| Mission node killed | 2 | 0 | 554, 375 | 720, 642 | 3.07, 2.55 | 0.79, 0.71 | STOPPED, HEARTBEAT_LOST |
| Link down for 5 s | 1 | 0 | 304 after the last heartbeat | 328 after the halt | 2.72 | 0.61 | STOPPED, HEARTBEAT_LOST |
| Bad data: J1 commanded to 173 deg | 1 | 0 | 45 | not measured, no tap. Last `/joint_states` at 45 | 0.44 up to the last `/joint_states` | not measured | STOPPED, FAULT_DATA_LOST |
| Bad data: NaN | 1 | 0 | dropped in 4 | no halt | 0.88 | no halt | MONITORING |
| Supervisor killed | 1 | 0 | 521 | not measured, no tap. Last `/joint_states` at 488 | 2.38 up to the last `/joint_states` | not measured | killed by the script |

- Outside the values of 3 and 4 December: halt decided for the stop (55, against 4 to 51),
  `move_group` (17 after the stop, against 4 to 5), the mission node (554 and 375, against 280
  to 313) and the limit (45, against 9 to 38); the arm at rest in one mission node trial (720,
  against 518 to 702); the travel from the fault for the mission node (3.07 and 2.55, against
  1.93 to 2.46), the link (2.72, against 2.11 to 2.64), the NaN (0.88, against 0.43 to 0.79) and
  the supervisor (2.38 up to the last `/joint_states`, against 2.46 on 4 December). One or two
  trials of each, with another build and other servo gains: no cause is drawn from them.
- On the Jetson, `halt_latency.py` puts the two mission node halts 317 and 309 ms after the
  last heartbeat, for a timeout of 300. In the bag, the last heartbeat was sent 36 and 29 ms
  before the kill and reached the Jetson about 150 and 40 ms later than the median of its run:
  in trial 1 the Wi-Fi delivered the last heartbeats in bursts. So the halt came later from the
  kill, not the log line.

## How a trial runs

1. The driver is stopped and the arm is sent to the rest pose with pymycobot, at speed 8.
2. The driver starts on the Jetson with the supervisor inactive. The mission node is configured
   and active: without its heartbeat the supervisor refuses to activate.
3. The fault script starts and waits for the supervisor. It starts first because a ros2 process
   starting next to the supervisor could halt the arm by itself on Fast DDS. On CycloneDDS it
   did not in 39 starts (#259).
4. `ros2 lifecycle set /safety_supervisor activate`, from the laptop.
5. The script asks "Bench clear, one person at the plug?" and waits for Enter. Then it moves J1,
   injects the fault and prints its lines.
6. A killed node is started again before the next trial.

Where each script runs:

| Script | Machine |
|---|---|
| `stop.py`, `kill_node.py mission_node`, `bad_data.py` | laptop, in the container of the mission node |
| `kill_node.py move_group` | laptop, in the container of `move_group` |
| `drop_link.py INTERFACE` | laptop, in a container with `NET_ADMIN` and `iproute2` |
| `kill_node.py safety_supervisor`, `kill_node.py ros2_control_node` | Jetson, in the container of the driver |

A script that kills a process must run in that process's container: it reads the pid from
`/proc`.

```bash
cd /ws
source install/setup.bash
python3 scripts/fault/stop.py
```

## Files in `data/`

| File | What it is |
|---|---|
| `2026-12-03_<case>.txt` | The lines the script printed, every trial of the case, each line with its time of day. A line `== trial N` starts each trial. |
| `2026-12-03_<case>_halts.csv` | One line per halt, written by `halt_latency.py` on the Jetson. Columns as in `../safety_supervisor/README.md`. None for the NaN case (nothing halts) and the supervisor case (the supervisor is dead). |
| `2026-12-03_limit_tap.txt`, `2026-12-03_limit_tap_halts.csv` | The three limit trials with the serial tap. |
| `2026-12-04_scripts_on_the_arm.txt`, `2026-12-04_halts.csv` | The trials of 4 December: the lines each script printed, and the lines of `halt_latency.py` (a `case` column first; none for the NaN and supervisor cases). |
| `2026-12-04_cyclonedds.txt`, `2026-12-04_cyclonedds_halts.csv` | The trials with CycloneDDS, as the two files above. |
| `2026-12-03_stop_on_wire.csv` | The stop frame on the serial tap for the mission node, supervisor and limit trials: the last send before it, the end of its ack, when servo 1 stood still within one step and how far it went. |
| `2026-12-04_driver_killed.txt`, `2026-12-04_driver_killed_halts.csv` | The three driver-killed trials: the lines the script printed, and the lines of `halt_latency.py`. There `halt_ms` counts up to STOPPED, after the three requests of 500 ms. |
| `2026-12-10_live.txt`, `2026-12-10_live_halts.csv` | The live rehearsal of 10 December, as the two files of 4 December (a `case` and a `trial` column first in the halts). |

The bags, the driver logs, the taps and the table per trial of the bound (#236) are evidence
for the pull request, not for the repository.

## Without the arm

Before the arm, on 3 December, the stop, `move_group`, limit and NaN cases ran with
`backend:=fake` on the laptop, and the link case with the fake driver on the Jetson, because it
needs two machines. The mission node and supervisor cases ran with `backend:=fake` on
28 November, with the first version of the scripts. None was run in Gazebo.

The scripts as they are here, but for the two checks below, ran with `backend:=fake` on
4 December, on one laptop: the stop, mission node, `move_group`, limit, NaN and supervisor cases,
each ending as on the arm, and a run without a terminal, which the script refuses. The link case
was not run again: it needs two machines. The driver-killed case ran with `backend:=fake` on the
laptop, with CycloneDDS, once before the arm and once after, with the warnings reworded after
the runs on the arm, and once more on 6 December with the version here, changed after a
review: exit code 0 each time.

- The route check of `drop_link.py` did not run here. On the arm on 10 December the network
  came back, so the path for missing routes ran nowhere.
- The wait for the refusal in `bad_data.py` (`REFUSE_S`, 0.5 s): the limit case ran again with
  it, with `backend:=fake`, and ended with exit code 0, "Command refused" 8 ms after the bad
  command. On the arm on 10 December: 45 ms. The other path, the script stopping the arm when no
  refusal comes in time, ran nowhere: the driver refuses on the arm and with `backend:=fake`.
  `refused()` is unit-tested.

## Not measured

- The limit case: the time from the refused command to the stop frame. The tap's clock is not
  aligned with ROS time.
- The driver killed at another speed than 5 deg/s or with a far target, and where servo 1 came
  to rest on the tap: after the kill nothing asks the Atom for its servos.
- Why servo 1 comes to rest nearer its goal in some trials than in others (9 to 15 steps at
  5 deg/s), and the travel after a halt of J2 to J6: J2 to J4 carry the arm's weight.
- The bound with other servo gains than the factory ones, such as those of #160 (the travel
  after a halt with those gains is in the live rehearsal, from ROS, one or two trials per case),
  and with the arm stretched out or a load in the gripper: every trial ran with the arm upright.
- The limit and NaN cases with CycloneDDS, but for one trial each in the live rehearsal. The
  mission node and supervisor cases ran with it on
  3 December, ten trials each, in the timing budget of #127: the times within a few ms of Fast
  DDS. Servo 1 went on more than one step after the stop frame in 3 of the 10 mission node
  trials (8 of 10 with Fast DDS), and in one supervisor trial servo 1 moved 4 steps 1.82 to
  1.88 s after the stop.
