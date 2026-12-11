<a id="top"></a>
<p align="right">
  <img src="../../assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# Verification — mission chain on the real arm

<!-- nav:auto -->
<p align="left">
  <a href="../../../README.md"><b>Home</b></a>
</p>

Evidence for #218. The full chain runs on the real arm: mission node, MoveIt, driver, and the safety supervisor. Three cases: a GoToPose to 3 poses, the mission node killed while it commands a MoveIt goal, and a stop requested from the mission node. The mock-hardware version of the chain is the CI launch test of #104 (`src/positronic_moveit_config/test/test_mission_chain.py`).

## Setup

| Item | Value |
| :--- | :--- |
| Date | 30 Nov 2026, 19:36 to 19:55 (session bag start and stop) |
| Commit | `eb360ca` (dev), on the Jetson and on the laptop |
| Driver | `backend:=serial`: `Backend 'serial', port /dev/ttyTHS1 at 1000000 baud` (`supervised_218.log`, line 26) |
| Supervisor | `supervised.launch.py` on the Jetson, running and active for every run |
| MoveIt and mission node | `move_group.launch.py use_sim_time:=false` and `mission.launch.py use_sim_time:=false` on the laptop |
| Velocity scaling | 0.3: the `joint_limits.yaml` default at `eb360ca`, which `test_mission_launch.py` checks (#214) |
| Network | `ROS_DOMAIN_ID` 88, gripper mounted |
| Halt timing | `halt_latency.py` (`docs/03_verification/safety_supervisor/tools/`) on the Jetson during the kill runs |
| Rehearsal on `backend:=fake` | `not done` |

Times are Lisbon time (UTC+0). The bag and the Jetson log use the Jetson's clock, and the script outputs use the laptop's clock. A kill sent from the laptop shows up in the Jetson's heartbeat 30–44 ms later, so the two clocks agree to within a few tens of ms.

## Procedure

The procedure follows `mission_chain_real_arm_procedure.md`. The runs were scripted: `data/goals/stop_run.sh` and `data/goals/kill_run.sh`.

- **Test 1:** goals to poses A, B and C, in that order, with `ros2 action send_goal --feedback`. The reached pose is read with `ros2 run tf2_ros tf2_echo g_base joint6_flange` after each goal.
- **Test 2, each run:**
  1. goal to pose A
  2. goal to pose B
  3. `/mission/stop`, called 4 s after B is sent
  4. goal to pose A while the node is stopped
  5. `/mission/reset`
- **Test 3, each run:**
  1. goal to pose A
  2. goal to pose C
  3. `pkill -9 -x mission_node`, 4 s after C is sent
  4. recovery: start `mission.launch.py` again, configure and activate it, then `ros2 lifecycle set /safety_supervisor activate`

Poses, in `g_base`, for `joint6_flange`:

| Pose | Position (m) | Orientation (xyzw) |
| :--- | :--- | :--- |
| A | (0.1683, −0.0428, 0.3764) | (−0.43534, 0.69380, −0.01436, 0.57352) |
| B | (0.1479, 0.0909, 0.3764) | (−0.67115, 0.46950, 0.21012, 0.53383) |
| C | (0.0865, −0.1505, 0.3764) | (−0.13080, 0.80856, −0.23656, 0.52265) |

## Test 1: GoToPose to 3 poses

| Pose | Feedback | Status, result | Reached (m) | Reached orientation (xyzw) | Position error | Orientation error | Duration |
| :--- | :--- | :--- | :--- | :--- | ---: | ---: | ---: |
| A | `stage: executing` | SUCCEEDED, code 0, success true | (0.179, −0.039, 0.368) | (−0.434, 0.721, 0.005, 0.540) | 14.1 mm | 5.4° | 14 s |
| B | `stage: executing` | SUCCEEDED, code 0, success true | (0.163, 0.098, 0.360) | (0.671, −0.529, −0.207, −0.477) | 23.4 mm | 9.4° | 12 s |
| C | `stage: executing` | SUCCEEDED, code 0, success true | (0.101, −0.160, 0.362) | (−0.118, 0.840, −0.198, 0.492) | 22.5 mm | 6.9° | 23 s |

The duration runs from sending the goal to the result, to the second (`data/goals/poses_*.time`). The errors come from `tf2_echo`'s output, which is rounded to 1 mm and 0.001. The outputs are in `data/goals/poses_*.txt` and `poses_*_tf.txt`.

## Test 2: stop from the mission node (3 runs)

| Run | Stop call issued (laptop) | Trajectory cancelled (Jetson) | Arm speed at the cancel | Goal B | Heartbeat | At rest | Pose A while stopped | After reset |
| :--- | :--- | :--- | ---: | :--- | :---: | :--- | :--- | :---: |
| 1 | 19:43:54.110 | 19:43:56.908 | 4.4 °/s | ABORTED, code 4 (STOPPED) | 3 | 19:43:57.487 (+579 ms) | Goal was rejected | 0 |
| 2 | 19:44:40.177 | 19:44:41.720 | 4.4 °/s | ABORTED, code 4 (STOPPED) | 3 | 19:44:42.323 (+603 ms) | Goal was rejected | 0 |
| 3 | 19:45:13.923 | 19:45:15.123 | 2.6 °/s | ABORTED, code 4 (STOPPED) | 3 | 19:45:15.620 (+497 ms) | Goal was rejected | 0 |

- **Stop call issued** is when the script launched `ros2 service call`. The stop landed when the `ros2` CLI had started, 1.2–2.8 s later. **Trajectory cancelled** is that moment, from `arm_controller`'s `Got request to cancel goal` (`supervised_218.log`, lines 123, 140 and 156).
- The arm was moving when the stop landed (the speed column, largest joint speed from `/joint_states`), and it was at rest about 0.5–0.6 s later.
- **Heartbeat** is the `state` field of `/mission/heartbeat` after the stop: 3 is STOPPED. It returned to 0 (IDLE) after `/mission/reset`.

**Note: joint changes after the stop (#183).** In every run, about 2 s after the arm comes to rest, the driver's load relief (#183) moves a few joints by about 1 degree. When a still joint keeps pushing against its target, the driver moves the target to where the joint stands, so the servo stops pushing and heating. This is the only change after the stop. The arm does not move on or resume the trajectory.

| Run | Change after rest, largest per joint | When | Load relief log lines |
| :--- | :--- | :--- | :--- |
| 1 | J2 0.97°, J4 1.32° | 19:43:59.4–59.6 | 29–31 (lines 125–127) |
| 1 | J5 −0.79°, J6 +0.70°, then J6 within ±0.6° until the reset | 19:44:06.2, 19:44:11.6–12.5 | no line at 19:44:06; 32 (line 128, J6) at 19:44:08.2 |
| 2 | J2 0.96°, J4 1.32°, J5 0.79° | 19:44:44.1–44.6 | 39–41 (lines 142–144) |
| 3 | J2 0.96°, J4 1.40°, J5 0.71° | 19:45:17.5–18.2 | 48–50 (lines 158–160) |

In runs 2 and 3, after the load relief, `/joint_states` does not change at all (0.00°) until the next goal: 19.9 s in run 2 and 74.8 s in run 3. Both windows include the rejected goal and the reset. Run 1 has the extra change at 19:44:06, which isn't matched by a load-relief line at that moment.

## Test 3: mission node killed mid-trajectory (3 runs)

From `halt_latency.py` on the Jetson (`data/halts_218.csv`, rows 1, 2 and 7). "Halted" is `heartbeat_to_halt_ms + halt_ms`, with `hardware_stopped` 1.

| Run | Kill (laptop) | Arm speed at the trigger | `heartbeat_to_halt_ms` | `halt_ms` | Halted after the last heartbeat | `hardware_stopped` | At rest after the last heartbeat | Supervisor log |
| :--- | :--- | ---: | ---: | ---: | ---: | :---: | ---: | :--- |
| 1 | 19:46:41.866 | 4.21 °/s | 316.1 ms | 97.2 ms | 413.3 ms | 1 | 678.4 ms | `No mission heartbeat for 313 ms (limit 300 ms)`, HALT (HEARTBEAT_LOST) |
| 2 | 19:47:47.353 | 4.13 °/s | 320.7 ms | 116.3 ms | 437.0 ms | 1 | 602.0 ms | `No mission heartbeat for 318 ms (limit 300 ms)`, HALT (HEARTBEAT_LOST) |
| 3 | 19:52:47.943 | 5.63 °/s | 317.8 ms | 115.4 ms | 433.2 ms | 1 | 597.0 ms | `No mission heartbeat for 313 ms (limit 300 ms)`, HALT (HEARTBEAT_LOST) |

| Criterion | Measured | Result |
| :--- | :--- | :---: |
| Halt at the supervisor's 300 ms heartbeat timeout | HEARTBEAT_LOST after 313–318 ms without a heartbeat. The last heartbeat to the halt takes 316–321 ms, which includes the supervisor's check period. | ✅ |
| Halt requests answered within 150 ms | `halt_ms` 97.2–116.3 ms | ✅ |
| Arm halted within 500 ms of the last heartbeat | 413.3–437.0 ms, `hardware_stopped` 1 | ✅ |

**At rest after the last heartbeat** is `heartbeat_to_halt_ms + rest_ms`: the arm stops moving 597–678 ms after the last heartbeat. It isn't a criterion, but it's here so the gap between "halted" (stop sent) and "at rest" (arm still) is visible. The arm traveled 0.53–0.88° after the trigger (`travel_deg`).

**Order of the halt**, the same in all 3 runs (run 1 shown, `supervised_218.log`, lines 166–180; run 2: lines 207–221; run 3: lines 418–432):

1. `HALT (HEARTBEAT_LOST)`
2. `'deactivate' hardware 'positronic_arm'` → `Successful 'deactivate'`. The stop goes out to the arm.
3. `arm_controller`: `Got request to cancel goal`
4. `Deactivated controllers: [ arm_controller gripper_action_controller ]`
5. `CONTROLLERS_OFF: done`

The hardware component is set inactive first, then `arm_controller` is deactivated. After each kill, `ros2 control list_controllers` and `list_hardware_components` showed `arm_controller` inactive and `positronic_arm` inactive.

**Rows 3–6 of `halts_218.csv`** (RESUME_FAILED) are not kills. They are recovery attempts the driver refused while J4 was at 56–58 °C: `Not activated: joint 'joint5_to_joint4' is at 56 degC`, because activation needs every servo under 55 °C (`supervised_218.log`, lines 224, 268 and 310). Run 3 was done once J4 had cooled.

## Deviations from #218

- **One bag for the whole session**, not one per run. A `ros2 bag record` started next to an active supervisor could halt the arm by itself, so the bag was started on the Jetson (`record_session.py` of #198) before the supervisor was activated. The run times above locate each run in it.
- **Bag topics:**
  - recorded: `/joint_states`, `/mission/heartbeat`, `/safety_supervisor/status`, `/safety_supervisor/heartbeat`, `/arm_controller/controller_state`, `/dynamic_joint_states` and `/diagnostics`
  - not recorded: `/rosout`. The Jetson launch log (`supervised_218.log`) and `move_group.log` replace it.
- **Kill output:** `kill_run1.txt`, the goal output of kill run 1, is empty. The CSV, the Jetson log and the bag cover that run.
- **Before pose A**, the arm was moved out of its folded pose with one trajectory sent straight to `arm_controller`. MoveIt refused the folded start pose (`CheckStartStateCollision`, joint1–joint3 in contact in the model).

## Found on the way

- **Folded start pose:** MoveIt refuses it (`CheckStartStateCollision`, joint1–joint3), even though the pose is free on the bench.
- **J3 over its limit:** a folded pose put J3 at 153°, over its 150° limit, and the driver refused to activate, as it should.
- **Trajectory from the laptop:** a `JointTrajectory` published from the laptop to `/arm_controller/joint_trajectory` never reached the controller (no log line, no motion). The same message published on the Jetson did. Goals through MoveIt's action reached it every time.
- **Servo heat:** the servos heat fast while holding a pose. J4 was at 51–58 °C during the session.

## Data

| File | What it is |
| :--- | :--- |
| `data/supervised_218.log` | Jetson launch log: driver, controllers, supervisor |
| `data/halts_218.csv` | `halt_latency.py`, one line per supervisor halt |
| `data/goals/` | Output of each goal and service call, the run times, `stop_run.sh`, `kill_run.sh`, `move_group.log` |
| Session bag | Not in the repo: Vinicius keeps it, ask him to verify the Test 2 numbers. 19:36:25 to 19:55:20, `session.txt` with the topics |

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
