# Evidence: the 0.3 s pauses of `/joint_states` while the JTC executes (#124)

Spike #124: `/joint_states` showed gaps of 0.3 s in the bags of 9 and 10 Nov, while
`arm_controller` was executing trajectories. This file says what the gap is, what it is not,
what triggers it and what it does to the rest of the system. Runs of 2026-11-16 on the Jetson.

## Verdict

**The control loop never pauses. The publication of `/joint_states` does**, for 10 cycles
(333 ms) at a time, and only right after a trajectory goal is sent to `arm_controller` by a
process that creates its action client for that goal (the `ros2 action send_goal` CLI, one new
process per goal). The 10 messages are not late, they are never published: the broadcaster's
`RealtimePublisher` skips the cycle while its publishing thread is still inside the previous
`publish()`, and that `publish()` blocks for about 300 ms inside Fast DDS.

| What was checked | Result |
|---|---|
| The loop (`write()` cadence) during a pause | runs: the next cycle stamp is exactly 10 periods later, and the controller_manager threads run their usual 0.2 ms every 33 ms (thread sampler) |
| CPU, memory, I/O (vmstat), wall clock (reference clock at 10 ms) | clean in every run, no thread waits for CPU |
| Wi-Fi, DDS over the network | not the cause: same pauses with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (run X1) |
| The serial link and the arm | not the cause: same pauses with `backend:=fake` (run X2) |
| Discovery of a new DDS participant alone | not tested: `run124.sh` starts the ros2 daemon first (`ros2 topic list`), so each `ros2 node list` of run C1 asked the daemon and no participant joined. On CycloneDDS see #259 |
| Goals from one persistent node, no new endpoints (run C2) | **0 pauses in 27 goals**: the trigger is the new action client of each CLI process, not the goal itself |
| Fast DDS asynchronous publishing (run M1) | does not help: 7 pauses in 24 goals, the writer blocks before the send |
| CycloneDDS instead of Fast DDS (run M2) | **0 pauses in 26 goals**, same CLI goals: the block is inside Fast DDS |

## Runs

Same recipe in every run: driver up, `rt_record.py` keeps every `/joint_states` message
(arrival time, cycle stamp), a reference process writes the monotonic and wall clock every
10 ms, `vmstat 1`, `thread_sampler.py` reads `/proc/<pid>/task/*/stat` of `ros2_control_node`
every ~17 ms. 10 min each, then a goal or a `ros2 node list` every ~23 s. Pause = cycle stamp gap
above 100 ms.

Runs are named by the question they answer: R reproduces the pause, X excludes a cause, C finds the
trigger, D measures the damage to the system, M tries another middleware.

| Run | Backend | DDS | What arrives every 23 s | Goals | Pauses | Pause length |
|---|---|---|---|---|---|---|
| R1 15:52 | serial, arm | open (Wi-Fi) | T2 goal from `ros2 action send_goal` | 25 | 1 | 337 ms |
| R2 16:16 | serial, arm | open | same | 25 | 6 | 333 to 334 ms |
| X1 18:28 | serial, arm | localhost | same | 26 | 3 | 333 ms |
| X2 19:06 | fake | localhost | same | 26 | 5 | 333 to 335 ms |
| C1 19:20 | fake | localhost | `ros2 node list` through the ros2 daemon: no new participant, no goal | 0 | 0 | |
| C2 19:32 | fake | localhost | T2 goal from one persistent node (`goals_node.py`) | 27 | 0 | |
| D1 19:43 | fake | localhost | same as X2, `/dynamic_joint_states` recorded too | 26 | 3 | 333 ms |
| M1 20:12 | fake | localhost, Fast DDS `ASYNCHRONOUS` publish mode | same as X2 | 24 | 7 | 267 to 333 ms |
| M2 20:25 | fake | localhost, `rmw_cyclonedds_cpp` | same as X2 | 26 | 0 | |

![Header period of /joint_states against time, one panel per run](figures/pauses_runs.png)

Every pause of R2, X1, X2, D1 and M1 sits 3.0 to 3.4 s after a `send_goal` command starts
(orange marks), never elsewhere, and the one pause of R1 sits 4.1 s after one (open Wi-Fi, a
slower CLI start). The CLI takes about 2 s to start, create its action client and send the goal,
so the pause falls within a second of the goal being accepted. Only 1 to 7 goals in 24 to 26
trigger it (table above). (D1 also shows two arrival-only gaps in its first 20 s, stamps intact:
messages delivered late while the recorders were still starting, not the pause.)

## What the pause is

Per pause, in every run: one message arrives 300 to 340 ms late, its cycle stamp is 33 ms after
the previous one (it was produced on time), and the message after it carries a stamp 333 ms
later. So the loop produced every cycle, 10 messages were never published, and one waited.

`joint_state_broadcaster` publishes through `realtime_tools::RealtimePublisher` (3.13.0).
Its `trylock()` returns false while the publishing thread is between taking the message and
finishing `publish()`:

```
bool trylock() { return turn_ == State::REALTIME && msg_mutex_.try_lock(); }
```

A `publish()` that blocks for 300 ms therefore drops the next 9 cycles and delays the one it
was called with. The thread sampler shows exactly that: during the pause no controller_manager
thread is runnable-and-waiting, the loop thread keeps its 33 ms rhythm, and the DDS threads
are idle. The time goes inside the `publish()` call of the broadcaster's thread.

## What triggers it

Run X2 rules out the serial link. Run C1 does not rule out participant discovery by itself:
its `ros2 node list` went through the ros2 daemon (see the table). What remains, common to R1,
R2, X1 and X2, is the goal: a new action client (5 endpoints: goal,
cancel and result services, feedback and status topics) matched by the action server of
`arm_controller`, and the goal accepted and executed, both within the same second.
Run C2 separates the two: 27 goals from one node whose action client exists from the start,
0 pauses. **The trigger is the new action client**: when a `ros2 action send_goal` process
appears, the action server of `arm_controller` matches its five endpoints, and while Fast DDS
does that matching inside the driver process a `publish()` of the broadcaster can wait on it
for about 300 ms. Whether a new participant without action endpoints does it too was not
tested here, since run C1 created none.

Why only 1 to 7 goals in 24 to 26: the match happens once per new client, and only a `publish()`
that falls inside that window waits. The window is a few hundred ms in a 23 s cycle.

Two more runs place the block inside Fast DDS. M1 set the writers to `ASYNCHRONOUS` publish
mode through a Fast DDS XML profile (`RMW_FASTRTPS_USE_QOS_FROM_XML=1`): the sending moved to
the `dds.asyn` thread (5 times its usual CPU time) and the pauses stayed, 267 to 333 ms, so the
wait is before the send, when the sample enters the writer. M2 ran the same driver and the
same CLI goals on `rmw_cyclonedds_cpp`: **0 pauses, max stamp period 40.9 ms in 10 min.**

## What it does to the system

- **`arm_controller` is not affected.** The JTC checks its path tolerance on the hardware
  state it reads in the same cycle, not on `/joint_states`. The 10 goals that carried a pause
  on the arm (R1 1, R2 6, X1 3) ended `SUCCEEDED`, and no goal of any run was aborted.
- **The supervisor can be.** It feeds its fault watchdog from `/dynamic_joint_states` and halts
  with `FAULT_DATA_LOST` after 200 ms without a usable message. `/dynamic_joint_states` is
  published by the same broadcaster through its own `RealtimePublisher`. Run D1 recorded both topics: **the three
  pauses of `/joint_states` are also pauses of `/dynamic_joint_states`**, same instants, 343 to
  357 ms without a message, 333 ms between stamps. A supervisor in `MONITORING` at that moment
  halts the arm with `FAULT_DATA_LOST` (200 ms), a false halt: safe, but it stops a run.
- **Anyone reading `/joint_states`** (MoveIt's state monitor, RViz, recorders) sees a gap of
  335 to 370 ms, 10 to 11 messages, a few times per 10 min of goals sent this way.

## Recommendation

1. **Nothing to change in the driver.** The loop and the JTC are not involved. The 15 deg/s
   limit and the tolerances of `jetson_controllers.yaml` stay as measured in #33.
2. **Do not send goals to the real arm from a new process per goal** when something watches
   `/joint_states` or `/dynamic_joint_states` with a timeout. The mission node and MoveIt keep
   one action client, so they do not trigger it after they start. Bench scripts that loop
   `ros2 action send_goal` do, and so do the HIL tests if they create a client per test.
3. **Expect one pause when a node with an action client starts** (the mission node, MoveIt's
   `move_group`, RViz). If the supervisor is already `MONITORING` at that moment it
   halts with `FAULT_DATA_LOST`. Two ways out, for the owner of the supervisor to pick: start
   the nodes before the supervisor enters `MONITORING` (the order `supervised.launch.py`
   already uses), or raise `fault_timeout_ms` from 200 (6 messages) to 500 (15 messages), which
   still catches a dead broadcaster within half a second.
4. **A fix exists if one is wanted: CycloneDDS.** `rmw_cyclonedds_cpp` on the Jetson removes
   the pause (run M2). It is a team decision, not a driver one, taken in #142: the RMW is set per process by
   `RMW_IMPLEMENTATION`, the package has to enter the runtime image, and the laptops that talk
   to the Jetson should run the same RMW (the two interoperate on the wire, but mixed setups are
   less tested). Not needed for M1: the pause does not touch motion, and points 2 and 3 cover
   the one reader it affects.

## Limits of the method

- The thread sampler reads `/proc` every ~17 ms: it sees states and run time, not stack
  traces. Where inside Fast DDS `publish()` waits is inferred from what is excluded, not seen.
- Only T2 (joints 1 and 2, 5 deg/s) was used. The pause is not tied to the motion (run X2 has no
  motion), so other trajectories were not run.
- One Jetson, Fast DDS 2.14.6, rmw_fastrtps_cpp 8.4.4, realtime_tools 3.13.0,
  joint_state_broadcaster 4.42.1.

## Files

| File | What |
|---|---|
| `tools/thread_sampler.py` | per-thread state, wchan and run time of one process from `/proc`, every ~17 ms |
| `tools/pauses_124.py` | finds the pauses in the run folders, prints what happened around each one, draws the figure (`--figure`) |
| `tools/bench/run124.sh` | the runs: variant A (goals through the CLI: R1, R2, X1, X2, D1, M1, M2), G (`ros2 node list` in a loop, no goal: C1), H (goals from one node: C2) |
| `tools/bench/goals_node.py` | the persistent action client of run C2 |
| `tools/bench/moveit_142.sh` | #142: MoveIt in Gazebo on the RMW of the environment, the cases of `positronic_mission/README.md` whose result does not depend on timing by hand, one summary line per case |

`rt_record.py` is the recorder of #39. The 10 ms reference clock and the `/dynamic_joint_states`
recorder of run D1 were one-off checks and are not kept here.

## CycloneDDS against Fast DDS (#142)

Point 4 of the recommendation, measured. Each test was run on both RMWs on the same day with the
same code (branch of #142), so only the RMW differs. CycloneDDS used `docker/cyclonedds.xml`
(interface pinned: `wlan0` on the Jetson, `wlp0s20f3` on the laptop) and was installed in the
test container only (`ros-jazzy-rmw-cyclonedds-cpp`). `ROS_DOMAIN_ID=88` for every run, to stay
out of the team's domain 17.

| Test (pass criterion) | Fast DDS | CycloneDDS |
|---|---|---|
| Config file: laptop and Jetson see each other | | pass: Jetson picks `wlan0` without setting it; 14 msgs in 15 s Jetson to laptop, 18 in 20 s back |
| #23 `/joint_states` 10 min at rest, arm powered, read-only (no period above 66.7 ms) | pass: 630.9 s, 30.00 Hz, max 43.0 ms, p99 34.9 ms | pass: 630.2 s, 30.00 Hz, max 41.4 ms, p99 35.8 ms |
| #124 run A on the arm: a T2 goal per CLI process for 10 min (pauses above 100 ms) | **6 pauses** (333 to 339 ms) in 25 goals, all SUCCEEDED, max stamp period 338.9 ms | **0 pauses** in 26 goals, all SUCCEEDED, max stamp period 39.9 ms |
| MoveIt in Gazebo on a laptop: cases 1, 3, 5, 7, 8, 9, 10 of `positronic_mission/README.md` (`tools/bench/moveit_142.sh`) | pass, 1 run of 1 | pass in 1 run of 2 (see below) |
| #24 mirror delay on a laptop over Wi-Fi, 5 min, arm moved by hand (below 100 ms) | fail: median 3.8 ms, p99 25.9 ms, max 195.9 ms, 31 messages above 100 ms in 3 bursts | fail: median 4.4 ms, p99 58.4 ms, max 212.4 ms, 50 messages above 100 ms in 2 bursts |
| On the arm, 3 Dec: mission heartbeat lost, last heartbeat received to the halt, 10 trials each | 307.9 to 325.7 ms | 301.8 to 318.9 ms |
| On the arm, 3 Dec: supervisor killed, last supervisor heartbeat to the driver's fault 4, 10 trials each | 501.5 to 527.3 ms | 501.4 to 528.9 ms |
| On the arm, 3 Dec: stop frame to the end of its ack on the serial tap, 20 trials each | 36.5 to 40.0 ms | 36.5 to 39.2 ms |
**Decision:** switch to CycloneDDS on every machine (team decision, #142). It removes the
333 ms pauses of run A, which Fast DDS has every time a new action client joins, and is not worse
on the other measurements: #23 passes on both, and #24 over Wi-Fi fails on both for the same
reason, the network. `rmw-cyclonedds-cpp` is in every image (`core` stage of `docker/Dockerfile`);
`RMW_IMPLEMENTATION` and `CYCLONEDDS_URI` are set in `compose.yaml`, in the Makefile's `NANO_RUN`
and in `docker/jetson/positronic-driver.service`. Tests run on loopback
(`POSITRONIC_DDS_INTERFACE=lo`). Rollback: `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

#24 was run over Wi-Fi, not over the direct cable of the original measurement: no cable was at
hand. Both RMWs fail the 100 ms criterion in the same way as the Wi-Fi run of #24 did in October
(17 above 100 ms, worst 202 ms): a few bursts of 1 to 3 s where the network holds the messages
and releases them together, and single-digit milliseconds the rest of the time. One run each
cannot separate the RMW from the Wi-Fi of that minute; CycloneDDS was not better here, and its
p99 was higher. The cable measurement is not repeated. Driver read-only
(`start_inactive:=true`), servos released with `release_all_servos`, `joint_states_delay.py
--duration 300` on the laptop, both clocks NTP-synchronised. RViz did not show on the laptop
(no GPU in the container), which does not touch the delay measurement.

Runs of 2026-11-30 on the Jetson and the laptop. #23 and run A: driver read-only
(`start_inactive:=true`) for #23, active for run A, arm unfolded first to the start pose of
`T0_to_start` in 60 s. The CycloneDDS run A also had no arrival-only gap (Fast DDS: 2, up to
330 ms); its largest arrival gap was 97.6 ms, one late message with an on-time stamp.

**The failed MoveIt run.** In the first CycloneDDS run, case 1 planned (0.03 s) and
`arm_controller` accepted the trajectory, but never reported it finished: MoveIt stopped it after
32.8 s (`TIMED_OUT`, code 2), and the mission node rejected the next goals until the reset. In
that run only, Gazebo's `controller_manager` received the robot description a second time in the
middle of the motion, and three requests to load a controller with an empty name, which nothing
in the test sends. Likely cause, not proven: another ROS 2 system on the network on domain 88
joined the simulation. The logs do not say from which host. The second run passed every case.
Lesson for the tests: run simulations with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` or on a
domain nobody else uses.
