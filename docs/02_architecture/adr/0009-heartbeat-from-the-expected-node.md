# 0009. A heartbeat counts only while the expected node is its topic's only publisher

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
receiver**. The message's content cannot prove that, and the middleware cannot say which node
sent a given message: on CycloneDDS, the project's RMW, the `publisher_gid` in
`rclcpp::MessageInfo` is not the GID that `get_publishers_info_by_topic()` gives for the same
publisher (measured on 11 Dec 2026, Jazzy: `7d7a19dfce55545d0000000000000000` in the message,
`01108aa54a943ecaecb4519300002803` in the graph). What the receiver can know is **who publishes
on the topic**.

## Decision

- **Who is on the topic.** A heartbeat counts only while the topic has **exactly one
  publisher**, and that publisher's node is the expected one, by full name: `/mission_node` for
  the supervisor (a parameter, `heartbeat_node`, next to `heartbeat_topic`), `/safety_supervisor`
  for the driver (a constant, next to `SUPERVISOR_HEARTBEAT_TOPIC`). The publishers come from
  `get_publishers_info_by_topic()`, which gives each one's node name and namespace.
- **Anything else halts.** No publisher of the expected node, another publisher next to it
  (`/rosbag2_player`, a node with another name), or two publishers of the expected node: no
  heartbeat counts, the deadline runs out (300 ms for the supervisor, 500 ms for the driver) and
  the arm halts. The receiver cannot tell the real sender from the other one, and halting is the
  safe side.
- **When the topic is read.** A timer on the receiver's executor reads the publishers every
  100 ms and stores the answer (topic good or not) in an atomic flag. The heartbeat callback reads
  the flag and feeds the deadline only when it is set. The callback never reads the graph.
- **The log.** While another node is on the topic, the receiver logs with `_THROTTLE` (1 s) the
  reason and the publishers it sees, by node name, and once when the heartbeats count again. No
  publisher at all is left to the logs of the timeout and of a refused activate, which now give
  the reason too.
- **The driver's real-time path does not change.** The timer and the callback run on the
  executor; the callback feeds the watchdog as today. `read()` keeps to one atomic load and one
  clock read.
- `node_name` and `stamp` stay in `Heartbeat.msg` for logs and bags; no receiver decides on them.

## Consequences

- A bag played, a forgotten second supervisor or a second mission node can no longer keep the
  arm alive: each one halts it, with the real node alive or dead.
- **A stricter check can halt an arm that runs today:** a mission node launched under another
  name or namespace, a supervisor started twice, or any tool that publishes on a heartbeat topic
  (`ros2 topic pub`, a bag with that topic) now stops the arm. The launch files name both nodes;
  the log names the publishers it saw.
- **A node killed without a clean shutdown** (`kill -9`, a crash, a lost network) stays in the
  graph until its DDS lease runs out: about 10 s with CycloneDDS and 18 to 20 s with Fast DDS
  (measured on 11 Dec 2026). A restarted node is not the only publisher until then, so the arm
  stays halted for that time after a restart. A clean shutdown (Ctrl-C, `ros2 launch` stopping)
  leaves the graph at once. `scripts/fault/kill_node.py` (#52) kills with `kill -9`: after it,
  the node restarted waits for that time before the arm can move.
- **Up to 100 ms plus discovery** pass between a new publisher appearing and the flag going
  down; the arm halts one timeout later. In that window the new publisher's heartbeats count,
  but only while the expected node is the only one seen, so it is alive and sending too. With
  the expected node dead the flag is already down, and a new publisher cannot raise it unless
  its node has the expected name.
- **A new publisher is first seen without its name** (`_NODE_NAME_UNKNOWN_`) for up to about
  400 ms, until its node's name is discovered. It is not the expected node, so the topic is not
  good then: a mission node or a supervisor that just started has its first heartbeats ignored.
- One `get_publishers_info_by_topic()` call every 100 ms per receiver, on the executor, never in
  `read()`: 23 to 30 us on average, 46 us at most, on a laptop. Its cost on the Jetson is
  measured in the implementation PR.
- `heartbeat_source.py` (#45) stands in for the mission node under its own name: the supervisor
  is then run with `heartbeat_node:=/heartbeat_source`. The tests that publish a heartbeat name
  their node as the receiver expects.
- The rule uses only the graph's node names, so it works the same with CycloneDDS, the project's
  RMW, and with Fast DDS, its rollback. The implementation PR runs its tests with both.
- **Not covered:** a bag played under the expected node's name (`ros2 bag play ... --ros-args
  -r __node:=mission_node`) with the real node dead is accepted: it is then the only publisher,
  and its node is `/mission_node`. That takes a deliberate remap.
- The cases of #52 run again after the implementation is merged.

## Revisit when

- The project models a deliberate fake on its network (a node or a bag that pretends to be the
  expected one on purpose).
- A node is made to run twice on purpose (redundancy): the "exactly one publisher" rule then
  needs another answer.
- Another machine joins the cell (M3, the car), as for ADR 0006.
