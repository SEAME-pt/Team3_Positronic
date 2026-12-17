# positronic_safety

The safety supervisor of the arm (#45): a lifecycle node on the Jetson, next to the driver
(ADR 0006), started by `positronic_bringup/launch/supervised.launch.py`.

- **ACTIVE**: the arm may move and is watched.
- Any trigger runs the one halt path, then the supervisor **deactivates itself**.
- The arm stays stopped until a person runs `ros2 lifecycle set /safety_supervisor activate`.

## Triggers

| Trigger | Reason in the status | How it is seen |
|---|---|---|
| Stop request | `STOP_SERVICE` | `~/stop` (`std_srvs/Trigger`) |
| Mission heartbeat lost | `HEARTBEAT_LOST` | no heartbeat that counts on `/mission/heartbeat` for 300 ms (see "Who may send the heartbeat") |
| Driver fault | `DRIVER_FAULT` | `driver/fault_code` ≠ 0 on `/dynamic_joint_states` (#35) |
| Fault data lost or bad | `FAULT_DATA_LOST` | no usable fault code for 200 ms |
| Supervisor deactivated | `DEACTIVATED` | `ros2 lifecycle set ... deactivate` |
| Resume failed | `RESUME_FAILED` | a resume request failed or was not answered |

Why the driver faulted comes on `/diagnostics` (#121), the hardware component's own status
(`hardware_id` = `hardware_component`), within 50 ms of the code, before or after it: the
supervisor logs it once when it comes, "The driver says why: LINK_TIMEOUT: no valid reply from
the arm; targets held.", and again only after an OK. It decides nothing.

"Fault data lost" exists because the controller manager deactivates the broadcaster too when
the driver's `read()`/`write()` returns ERROR: a supervisor watching only the code would be
blind exactly then.

## Halt and resume

| Path | Order | Why |
|---|---|---|
| Halt | hardware `positronic_arm` inactive → cancel `arm_controller` goals → deactivate the command controllers | The driver sends the stop in `on_deactivate`, so the arm stops first |
| Resume | hardware active → controllers | The other way, a controller writes its old target as soon as the driver is active |

Every request is asynchronous, one at a time. A halt never stops half way; a failed resume
becomes a halt. Activation is refused during a halt, after a halt on a dead link (below),
while `/controller_manager/activity` shows a command controller active (#291: run `~/stop`
again to switch it off), without a heartbeat, or without the controller manager. A cleanup is
refused during a halt (#291). Each rule is a unit test of `SupervisorLogic` or of the node.

**A halt on a dead link** (#202). The driver's stop cannot leave the port, its deactivate
fails and the hardware component ends UNCONFIGURED. It sends nothing to the arm, so the halt
counts as stopped (`hardware_stopped` true). But the controller manager does not switch the
controllers of a component that is neither INACTIVE nor ACTIVE: `arm_controller` and
`gripper_action_controller` stay active, and a resume would configure and activate the
component under them, so they write their old target and the arm moves to it. So the
supervisor refuses every activate, with "The serial link died during the last halt ...
Restart the driver, then activate again.", until the controller manager's
`/controller_manager/activity` shows `positronic_arm` INACTIVE and none of
`controllers_to_stop` ACTIVE. A driver restart does that: fix the cable, restart the driver,
then one activate resumes, without restarting the supervisor. A supervisor started or
configured while the activity shows the component UNCONFIGURED with a command controller
active refuses the same way. On the arm the driver and the supervisor come from one
`supervised.launch.py`, so restarting the driver means: stop that launch (Ctrl+C), fix the
cable, `ros2 launch positronic_bringup supervised.launch.py` again, then activate. The new
supervisor reads the fresh controller manager's latched activity. The clear without a
supervisor restart is for a driver launched on its own.

## Who may send the heartbeat (#209)

ADR 0009 (`docs/02_architecture/adr/0009-heartbeat-from-the-expected-node.md`). A mission
heartbeat counts only while `heartbeat_node` (default `/mission_node`, by full name) is the
**only publisher** on `heartbeat_topic`. A timer reads the topic's publishers every 100 ms
(`get_publishers_info_by_topic()`); the heartbeat callback feeds the 300 ms deadline only while
that check says so. Otherwise no heartbeat counts, the deadline runs out and the arm halts
(`HEARTBEAT_LOST`), or the supervisor refuses to activate:

| On the topic | Heartbeats count? |
|---|---|
| `/mission_node` alone | yes |
| `/mission_node` and anything else (a bag being played, `ros2 topic pub`, another node) | no |
| two `/mission_node` | no: the supervisor cannot tell the real one |
| another node alone (the mission node dead, a bag playing) | no |
| nobody | no |

- **The log.** While another node is on the topic: one WARN a second, "Mission heartbeats on
  '/mission/heartbeat' do not count: ... (publishers: ...). Only /mission_node may publish
  there.", and one INFO, "... count again", when it is gone. The halt's own line says the reason
  too, as does a refused activate.
- **A node killed with `kill -9`** (or a crash) stays in the graph until its DDS lease runs out:
  about 10 s with CycloneDDS, 18 to 20 s with Fast DDS. A mission node restarted before that is
  not alone, and the supervisor refuses to activate until the old entry is gone. A clean exit
  (Ctrl-C) leaves the graph at once.
- **`heartbeat_source.py` (#45)** publishes under its own name: run the supervisor with
  `heartbeat_node:=/heartbeat_source` for its campaign.

## Interfaces and parameters

- `~/status` (`positronic_interfaces/SafetyStatus`, latched): mode, reason, last fault code,
  `hardware_stopped`. `hardware_stopped` false after a halt means the hardware did not confirm
  it left ACTIVE: cut the power.
- `~/stop` (`std_srvs/Trigger`): starts a halt and answers at once.
- `~/heartbeat` (`positronic_interfaces/Heartbeat`, best effort): published at every check
  (20 ms) while resuming, monitoring or halting; silent when stopped. The driver's dead-man
  check (#136) halts the arm when it stops while the arm may move, and refuses an activate
  without it, so a `set_hardware_component_state active` by hand while the supervisor is stopped
  fails. The mode, not the lifecycle state: a deactivate is INACTIVE at once while its halt
  still runs. Published from the check timer itself, so a stuck executor goes silent too. The driver listens on `/safety_supervisor/heartbeat`: renaming the
  node breaks it, and the driver then refuses to activate.
- **Ctrl+C** on the supervisor alone runs no lifecycle transition, so `on_shutdown` never comes.
  A pre-shutdown hook in `main()` (`halt_before_exit()`) starts the halt while the supervisor is
  ACTIVE and waits until the hardware component is inactive, at most `halt_step_timeout_ms`;
  while STOPPED it sends nothing.
- `heartbeat_node` (default `/mission_node`): the only node whose mission heartbeats count, by
  full name (#209). A name without the leading `/` fails the configure.
- Parameters, with the reason for each value: `positronic_bringup/config/safety_supervisor.yaml`.
  `controllers_to_stop` must list every controller that writes a command interface; a
  `positronic_bringup` test checks it against `jetson_controllers.yaml`.

## Tests

`make test`; no arm, no controller manager: `test_supervisor_logic` (the decisions),
`test_deadline_watchdog` (timeouts), `test_fault_code` (reading the fault code and its reason),
`test_heartbeat_senders` (who may send the heartbeat, #209), `test_safety_supervisor` (the node
against a fake controller manager, trajectory controller and mission node; #209: another node
next to the mission node halts, two mission nodes halt, another node alone cannot activate, the
heartbeats count again once it leaves). Results on the arm: `docs/03_verification/safety_supervisor/`.

## Known limits

- **A dead serial line:** the halt goes through the driver; if its stop cannot reach the arm,
  the arm finishes its last move. The supervisor then waits for a driver restart before it
  resumes (see "Halt and resume").
- **The supervisor dying** (`kill -9`, a crash, a hang): the driver stops the arm by itself
  once the heartbeat has been missing for `supervisor_timeout_ms` (500 ms), with fault 4, and
  takes the component out of ACTIVE (#136). Until then the arm keeps moving: 500 ms plus a
  control period and the serial turn: 509-528 ms after the last heartbeat on the arm. Start
  the supervisor again and activate it to resume: one activate, the driver's fault clears when
  its component activates.
- **A deliberate fake is not covered** (#209): a bag played under the expected name
  (`ros2 bag play ... --ros-args -r __node:=mission_node`) with the real node dead is the only
  publisher, and counts. The same holds for the driver and `/safety_supervisor`.
- **The heartbeat crosses the Wi-Fi:** the 300 ms limit holds only with the mission node at
  **25 Hz** and the Jetson's **Wi-Fi power saving off**
  (`docs/03_verification/heartbeat_link`). Detection takes up to 320 ms.
- **`driver.launch.py` alone** starts everything active with no supervisor, and the driver's
  dead-man check off (`supervisor_timeout_ms:=0`).
