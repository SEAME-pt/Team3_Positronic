# 0009. A heartbeat counts only from the publisher of the expected node

2026-12-10, proposed (issue #209).

## Context

Two dead-man checks keep the arm alive on heartbeats:

- the safety supervisor (#45) watches `/mission/heartbeat`, published by `/mission_node` at
  25 Hz, and halts the arm after `heartbeat_timeout_ms` (300) without one;
- the driver (#136) watches `/safety_supervisor/heartbeat`, published by `/safety_supervisor`
  every 20 ms, and halts after `supervisor_timeout_ms` (500) without one.

Both callbacks ignore the message and take only its arrival (`safety_supervisor.cpp`,
`positronic_hardware.cpp`). So anything else that publishes on the topic keeps the arm alive
with the real node dead:

- **a bag being played** (`record_session.py` records both topics), or
- **a second node left running** (a second supervisor, or a second mission node, on the same
  `ROS_DOMAIN_ID`; on 10 Dec 2026 two full driver stacks shared the Jetson's domain and
  `/joint_states` carried both).

`Heartbeat.msg` has a `node_name` field, filled by both senders with `get_name()`. It does not
tell a bag from the real node: a bag replays the recorded messages unchanged, `node_name`
included. The `stamp` does not either without trusting a clock across machines (the mission node
runs on a laptop, ADR 0003), and both checks measure time on the receiver's steady clock on
purpose, so clock jumps and sim time can neither fake nor hide a heartbeat.

What a heartbeat proves is that **the expected node's process is alive and can reach the
receiver**. Only the sender's identity on the middleware proves that, not the message's content.

## Decision

- **Who sent it.** The receiver takes each heartbeat with its `rclcpp::MessageInfo` and reads the
  publisher's GID (`publisher_gid`). It accepts the heartbeat only when that GID belongs to a
  publisher of the topic whose node is the expected one, by full name: `/mission_node` for the
  supervisor (a parameter, `heartbeat_node`, next to `heartbeat_topic`), `/safety_supervisor` for
  the driver (a constant, next to `SUPERVISOR_HEARTBEAT_TOPIC`). The publishers come from
  `get_publishers_info_by_topic()`, which gives each one's node name, namespace and GID.
- **Two senders of the expected node** (two processes with the same node name, both sending):
  **no heartbeat counts** while a heartbeat from another GID of the expected node came within
  the timeout (300 ms for the supervisor, 500 ms for the driver). The receiver cannot tell which
  one is real, so the deadline runs out and the arm halts. Halting is the safe side; the log
  says why. What counts is two that **send**, not two in the graph: a process that died stays
  in the graph until its DDS lease runs out (seconds), but sends nothing, so a restarted node is
  not blocked by the entry of the one it replaces.
- **Any other publisher** (`/rosbag2_player`, a node with another name, one whose name is not
  known yet) never resets the deadline, alone or next to the expected node. The expected node's
  own heartbeats keep counting when another publisher is on the topic.
- **The list of publishers** is cached per GID and read again only when a heartbeat comes from a
  GID that is not in it (a node that just started, or a new publisher), at most once every
  100 ms. A publisher is often discovered just before its first message; until it is, its
  heartbeats do not count, which delays the first one by a few at worst.
- **The log.** A heartbeat that is not counted is logged with `_THROTTLE` (1 s), with the
  sender's node name when the graph knows it, or "unknown publisher" when it does not, and the
  reason (not the expected node, or two senders of the expected node).
- **The driver's real-time path does not change.** The check runs in the subscription callback,
  on the executor; it feeds the watchdog as today. `read()` keeps to one atomic load and one
  clock read.
- `node_name` and `stamp` stay in `Heartbeat.msg` for logs and bags; no receiver decides on them.

## Consequences

- A bag played, a forgotten second supervisor or a second mission node can no longer keep the
  arm alive. A second node with the expected name halts it instead.
- **A stricter check can halt an arm that runs today:** a mission node launched under another
  name or namespace, or a supervisor started twice, now stops the arm. The launch files name
  both nodes; the log names the publisher that was refused.
- One `get_publishers_info_by_topic()` call when a new publisher appears, on the executor, never
  in `read()`. Its cost on the Jetson is to be measured in the implementation PR.
- The GID in `MessageInfo` must be filled by the middleware. The implementation PR checks it
  with CycloneDDS, the project's RMW, and with Fast DDS, its rollback.
- **Not covered:** a bag played under the expected node's name (`ros2 bag play ... --ros-args
  -r __node:=mission_node`) with the real node dead is accepted: its publisher then belongs to
  `/mission_node`. That takes a deliberate remap.
- The cases of #52 run again after the implementation is merged.

## Revisit when

- The project models a deliberate fake on its network (a node or a bag that pretends to be the
  expected one on purpose).
- A node is made to run twice on purpose (redundancy): the "two of the expected node" rule then
  needs another answer.
- Another machine joins the cell (M3, the car), as for ADR 0006.
