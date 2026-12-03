# Emergency stop under fault injection (#52)

Evidence that the arm halts when something fails while it moves. Eight faults were injected on
the real arm on 3 December 2026, each by a script of `scripts/fault`, 38 trials in all. Each
trial has a timestamped log in `data/`.

In every trial J1 moves from 1 deg towards 20 deg at 5 deg/s and the fault comes about 2 s into
the move.

## Halt times

All times in ms, from the fault. "n" is the number of trials: every trial ended as the row says.

| Case | Script | n | What halts the arm | Halt decided | Arm at rest | Travel after the halt | Supervisor at the end |
|---|---|---|---|---|---|---|---|
| Stop command | `stop.py` | 3 | the supervisor, on its stop service | 4 to 51 | 284 to 389 | 0.62 to 0.79 deg | STOPPED, STOP_SERVICE |
| `move_group` killed, then a stop command | `kill_node.py move_group` | 3 | nothing at the kill: the arm goes on. The stop the script sends 1 s later | 4 to 5 after the stop | 278 to 294 after the stop | 0.52 to 0.70 deg | STOPPED, STOP_SERVICE |
| Mission node killed | `kill_node.py mission_node` | 10 | the supervisor, 300 ms without the mission heartbeat | 280 to 313 | 518 to 702 | 0.26 to 1.05 deg | STOPPED, HEARTBEAT_LOST |
| Link between laptop and Jetson down for 5 s | `drop_link.py` | 3 | the supervisor, 300 ms without the mission heartbeat | 311 to 327 after the last heartbeat | 237 to 358 after the halt | 0.26 to 0.88 deg | STOPPED, HEARTBEAT_LOST |
| Bad data: J1 commanded to 173 deg, past its limit | `bad_data.py limit` | 3 | the driver: it refuses the command and stops the arm (#34) | 36 to 38 | not seen from ROS | not seen from ROS | STOPPED, FAULT_DATA_LOST |
| Bad data: NaN | `bad_data.py nan` | 3 | nothing, as designed: the controller drops the message | dropped in 4 to 6 | the arm holds its last good command | none | MONITORING |
| Supervisor killed | `kill_supervisor.py` | 10 | the driver's dead-man check, 500 ms without the supervisor heartbeat (#136) | 488 to 527 | 31 to 36 after the stop frame | 0.00 to 0.26 deg | killed by the script |
| Driver killed (not in the issue) | `kill_driver.py` | 3 | nothing: no software is left to stop it | the supervisor sees it in 191 to 212 | the arm goes to the last target sent | up to that target | STOPPED, FAULT_DATA_LOST, hardware not stopped |

Where each column comes from:

- **Halt decided:** the script's line "fault -> error line", the time from the fault to the log
  line of the halt (`HALT (...)`, "Command refused", "fault 4 latched"). The script and the
  supervisor run on two machines in most cases, so this includes the difference of their clocks.
- **Arm at rest:** the script's line "fault -> zero velocity", from `/joint_states`. For the link
  case it is `rest_ms` of `halt_latency.py` on the Jetson, because nothing reaches the laptop
  while the link is down. For the supervisor case it is read from the serial tap.
- **Travel after the halt:** `travel_deg` of `halt_latency.py`, from the supervisor's trigger to
  rest. For the supervisor case, servo 1 on the serial tap, after the stop frame.

## What each case shows

- **Stop command.** The supervisor answers its stop service, deactivates the hardware component
  (the driver sends the stop to the arm), cancels the goals and switches the controllers off. The
  three halt requests were answered in 92 to 120 ms.
- **`move_group` killed.** The controller already has the trajectory, so the arm goes on after
  the kill. The script sends a stop 1 s later and the arm halts as in the first case.
- **Mission node killed.** The supervisor says "No mission heartbeat for 3xx ms (limit 300 ms)"
  and halts. From the last heartbeat it received to the halt: 307.9 to 325.7 ms. From the halt to
  J1 at rest: 213.8 to 335.2 ms, and 415.4 ms in the fifth trial. In that trial servo 1 stood
  still, then went 0.35 deg further about 200 ms after the stop frame, with no command on the
  wire: see `../timing_budget/README.md`.
- **Link down.** The script sets the laptop's interface to the Jetson down for 5 s. The
  supervisor loses the mission heartbeat and halts, as in the case before. When the link is
  back the supervisor is still STOPPED: nothing resumes the arm.
- **Bad data, past the limit.** The driver logs "Command refused, arm halted: joint
  'joint2_to_joint1' = 3.0194 rad (173.00 deg), above upper limit" 36 to 38 ms after the command
  and the hardware component goes down with an error. `/joint_states` stops with it, so the
  script cannot see the arm come to rest; the supervisor halts on FAULT_DATA_LOST 263 to 269 ms
  after the command. This case ran without the serial tap, so the stop itself was not timed.
  This is the halt on a joint limit of the M1 demo.
- **Bad data, NaN.** `forward_position_controller` drops the message ("Non-finite value
  received. Dropping message") 4 to 6 ms after it is published. J1 ends between its pose at the
  NaN and the last good command, and the supervisor stays in MONITORING.
- **Supervisor killed.** The driver gets no supervisor heartbeat for 500 ms, latches fault 4
  ("Arm halted, targets held") and sends the stop. `/joint_states` stops with the fault, so the
  stop is read from the serial tap: the ack of the stop frame ends 36.5 to 39.3 ms after it and
  servo 1 stands still in the first status frame after the stop, 31 to 36 ms after it.
- **Driver killed.** Added to the issue's list to see the worst case. `ros2_control_node` is
  killed with `kill -9`. The supervisor sees the driver's data stop and halts on FAULT_DATA_LOST
  in about 200 ms, but its three halt requests get no answer (500 ms each) and it ends with
  "Stopped (FAULT_DATA_LOST), but the hardware component did not confirm it: THE ARM MAY STILL
  MOVE. Cut the servo power." No stop frame goes to the arm. The arm went to the last target the
  driver had sent and stood there: J1 read at 7.64 to 7.73 deg with pymycobot, for a last target
  of 8.55 deg. The power plug is what stops the arm in this case.

## Conditions

- Build `dev` at 988efdb, RMW Fast DDS, `ROS_DOMAIN_ID` 61.
- Jetson: `ros2 launch positronic_bringup supervised.launch.py thermal_park:=false` in the
  `positronic-runtime:nano` container, a bag and
  `../safety_supervisor/tools/halt_latency.py`.
- Laptop: the mission node and `move_group`, each in a dev container.
- Arm folded at its rest pose, gripper mounted, factory servo registers, servos at 43 to 46 degC.
- Two people, one with a hand on the power plug, bench clear.
- The mission node, supervisor and driver cases ran with `../write_sweep/tools/proxy_tap.py`
  between the driver and the serial port. After each of those trials the driver was stopped and
  the arm's angles were read with pymycobot.

## How a trial runs

1. The driver is stopped and the arm goes to the rest pose.
2. The driver starts on the Jetson with the supervisor inactive.
3. The fault script starts and waits for the supervisor.
4. `ros2 lifecycle set /safety_supervisor activate`, from the laptop.
5. The script moves J1, injects the fault and prints its lines.

Where each script runs:

| Script | Machine |
|---|---|
| `stop.py`, `kill_node.py mission_node`, `bad_data.py` | laptop, next to the mission node |
| `kill_node.py move_group` | laptop, next to `move_group` |
| `drop_link.py INTERFACE` | laptop, in a container with `NET_ADMIN` and `iproute2` |
| `kill_supervisor.py`, `kill_driver.py` | Jetson, next to the driver |

```bash
source install/setup.bash
python3 scripts/fault/stop.py
```

## Files in `data/`

| File | What it is |
|---|---|
| `2026-12-03_<case>.txt` | The lines the script printed, every trial of the case, each line with its time of day. |
| `2026-12-03_<case>_halts.csv` | One line per halt, written by `halt_latency.py` on the Jetson. Columns as in `../safety_supervisor/README.md`. None for the NaN case (nothing halts) and the supervisor case (the supervisor is dead). |
| `2026-12-03_stop_on_wire.csv` | The stop frame on the serial tap for the mission node and supervisor trials: the last send before it, the end of its ack, when servo 1 stood still and how far it went. |

The bags, the driver logs and the taps are evidence for the pull request, not for the
repository.

## Without the arm

Before the arm, on 3 December, the stop, `move_group`, limit, NaN and driver cases ran with
`backend:=fake` on the laptop, and the link case with the fake driver on the Jetson, because it
needs two machines. The mission node and supervisor cases ran with `backend:=fake` on
28 November, with the first version of the scripts. None was run in Gazebo.

## Not measured

- The limit case with the serial tap: the time from the refused command to the arm at rest.
- Every case with CycloneDDS. The mission node and supervisor cases are the heartbeat and
  dead-man rows of `../timing_budget/README.md`, which are to be repeated with it.
