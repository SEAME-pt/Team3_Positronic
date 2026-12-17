# Evidence: ros2 commands next to an active supervisor, on CycloneDDS (#259)

## Verdict

PASS. On CycloneDDS, 39 starts of ros2 commands next to an active supervisor, 20 on the Jetson
and 19 on a laptop, halted the arm 0 times. The commands were `ros2 topic echo`,
`ros2 lifecycle get`, `ros2 node list` and the session recorder, with the arm still. The largest
`/dynamic_joint_states` gap in a trial window was 45.7 ms, against 42.9 ms with no command. The
largest mission heartbeat gap was 153.1 ms, against 152.2 ms. 0 in 39 puts the halt rate per
start below 7.4 % (one-sided, 95 %).

The other case is a new action client while the arm moves. On Fast DDS it paused
`/dynamic_joint_states` for 333 ms, past the 200 ms of the supervisor's `FAULT_DATA_LOST` (#124,
[pauses.md](../rt_profile/pauses.md)). #142 measured it on CycloneDDS: 0 pauses in 26
`ros2 action send_goal` processes. So the warning "a ros2 process starting next to an active
supervisor can halt the arm by itself" is replaced in the READMEs and scripts that repeated it.

## Setup

| | |
|---|---|
| Date | 2026-12-14, 18:12 to 18:27 |
| Arm | myCobot 280 Jetson Nano, gripper mounted, standing still and upright, servos on |
| Build | `dev` at 273ab23 with the tools of this folder, CycloneDDS, `ROS_DOMAIN_ID` 17. Jetson image of the sessions before #270 |
| Chain | Jetson: `supervised.launch.py` (`idle_park_s` 0, off). Laptop: `move_group.launch.py`, `mission.launch.py`, mission node active. Supervisor MONITORING for the whole run |
| Commands | [`tools/run_commands.py`](tools/run_commands.py), 20 trials per machine in rounds of `topic echo --once`, `lifecycle get`, `node list` (all `--no-daemon`, so each creates its own participant) and `record_session.py` cut by `timeout -s INT 10`, 10 s between trials. Jetson 18:15 to 18:20, then laptop 18:20 to 18:25 |
| Analysis | [`tools/halts_and_gaps.py`](tools/halts_and_gaps.py): a window is the command plus 5 s. A trial counts when the supervisor was MONITORING at its start, the command exited 0 and the window is inside the bag |
| Recording | `record_session.py --issue 259`, bag `bags/2026-12-14_181256_issue-259` (not in git). `timedatectl` on both machines: clock synchronized, NTP active |

## Results

| Command | Machine | Counted | Halts | Largest `/dynamic_joint_states` gap (ms) | Largest heartbeat gap (ms) |
|---|---|---|---|---|---|
| `ros2 topic echo /joint_states --once` | Jetson | 5 | 0 | 41.1 | 153.1 |
| | laptop | 5 | 0 | 41.6 | 142.8 |
| `ros2 lifecycle get /safety_supervisor` | Jetson | 5 | 0 | 42.7 | 88.9 |
| | laptop | 4 | 0 | 45.7 | 91.1 |
| `ros2 node list` | Jetson | 5 | 0 | 41.0 | 98.3 |
| | laptop | 5 | 0 | 41.3 | 91.1 |
| `record_session.py`, cut after 10 s | Jetson | 5 | 0 | 42.5 | 86.0 |
| | laptop | 5 | 0 | 42.5 | 89.6 |
| No command (MONITORING, outside every window) | - | - | 0 | 42.9 | 152.2 |

`/dynamic_joint_states` is published at 30 Hz (33.3 ms). The largest gaps with and without a
command are the same within 3 ms. The only halt in the bag is the `STOP_SERVICE` asked on purpose
after the last trial.

## Deviations

- **39 of 40.** Laptop trial 18 (`ros2 lifecycle get`) exited 1 and does not count. Its stderr
  was not saved. Its window had no halt either, and the largest heartbeat gap of the session,
  154.7 ms. Of the 30 trials #259 asks for (three commands, five times on each machine), 29
  count. The 10 recorder starts were added to them.
- **An earlier session is left out.** The session of 17:55 had two halts. At 17:56:37 the
  activation failed (`RESUME_FAILED`): the arm answered 255 when asked for the gripper, until
  the gripper cable was reseated. At 18:00:33 `HEARTBEAT_LOST`: an automatic update of `docker-ce` and `containerd`
  on the laptop (`/var/log/dpkg.log`, 17:58:52) restarted Docker and stopped the mission node,
  whose heartbeat the supervisor watches. That bag is not used.
- **Arm pose.** The arm stood upright, not in the SRDF `rest` pose. No goal was sent.

## Run it again

Arm still, one person at the plug. Start the driver with the supervisor inactive, the recorder,
`move_group` and the mission node (active), then activate the supervisor. On each machine, one
after the other:

```bash
python3 docs/03_verification/ros2_command_halt/tools/run_commands.py | tee bags/259_<machine>.csv
```

Wait 2 min with no command before and after, stop the supervisor
(`ros2 service call /safety_supervisor/stop std_srvs/srv/Trigger`), close the recorder, then:

```bash
python3 docs/03_verification/ros2_command_halt/tools/halts_and_gaps.py \
  bags/<session> bags/259_jetson.csv bags/259_laptop.csv
```
