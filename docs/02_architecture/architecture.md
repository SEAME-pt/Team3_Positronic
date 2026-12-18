# Architecture v1

**Status:** the M1 architecture document (#54). Not accepted until one reviewer from each block has signed off (see [Review](#review)).

**How to read it.** Each section is one view of the same system, named as in ISO/IEC/IEEE 42010
and arc42: the logical view (layers, §2), the deployment view (which node runs where, §3), the
interfaces between nodes (§4, §5), the timing budget (§6), the runtime views (threads, a goal and a
halt step by step, lifecycle states, §7), the safety view (§8), and the three rules of the M1
architecture (§9). Every row says where its claim comes from: a file and line on `dev`, an issue, or
a measured run. The node graph and the interface tables were checked on the running system
(`backend:=fake`, CycloneDDS, `dev` at a0b14ce, 9 December 2026); the launch used is in §4.

## 1. Terminology: real-time vs low-latency

Use these terms exactly, in docs, code comments and reviews.

| Term | Meaning in this project |
|---|---|
| **Real-time** | Correctness depends on meeting a deadline, and the worst case is bounded and guaranteed. Hard: a miss is a failure. Firm: a late result is worthless. Soft: a late result is degraded. |
| **Low-latency** | Delay is small in the typical case. No upper bound is guaranteed. Reported as percentiles (p50, p95, p99, max). |
| **Period / rate** | How often a loop is scheduled (33 ms = 30 Hz). |
| **Deadline** | When a result is needed. Missing it is counted, not hidden. |
| **Stall** | When a response from the arm takes more than 0.45s. A success never took more than 0.1s while testing. |
| **Jitter** | Variation of actual start time against the schedule. Reported as lateness (actual start minus intended start), p99. |
| **Staleness (age)** | Time since a value (command or state) was produced. |

**This system is low-latency with soft deadlines. It is not real-time.** The host runs a general-purpose Linux kernel, and the serial calls were measured blocking for up to 1.5 s in sprints 1 and 2 (see `docs/03_verification/serial_measurement/docs/serial_link.md`). Nothing in this stack may be described as "real-time" or "hard real-time". Say "30 Hz command stream", "p99 send to sync-write 26.9 ms" or "soft deadline" instead. If the project later adopts an RT-patched kernel, revisit this section. That would not bound firmware or serial stalls.

## 2. Layers (logical view)

Our nodes in the five layers of the Module 1 reference architecture: [diagram](diagrams/layers.svg)
(source: `diagrams/layers.drawio`).

| Layer | What it does here | Our nodes and parts | Runs on | Evidence |
|---|---|---|---|---|
| Mission | Turns a goal into a planned, collision-free trajectory | mission_node (with its node positronic_mission_moveit), move_group (MoveIt 2), rviz2, planning_scene.py, go_to_point.py, send_goals.py | laptop; move_group, planning_scene.py and mission_node also on the Jetson | ADRs 0003, 0011; `src/positronic_moveit_config/launch/move_group.launch.py:40-67`; `src/positronic_bringup/launch/mission.launch.py:88` |
| ROS 2 middleware | Carries every topic, action and service. The only layer that crosses the network between laptop and Jetson | DDS: CycloneDDS on every machine since #231 | both | `docker/cyclonedds.xml`; §4 |
| Hardware abstraction | ros2_control: samples the trajectory every cycle and shows the arm as command and state interfaces | controller_manager (`ros2_control_node`, 30 Hz) with arm_controller, gripper_action_controller, joint_state_broadcaster; robot_state_publisher; wrist_camera.py | Jetson | `src/positronic_bringup/config/jetson_controllers.yaml:16`; `src/positronic_bringup/launch/driver.launch.py:217-265` |
| Real-time layer (low-latency, soft deadlines: §1) | Everything with a deadline: the control loop, the plugin's `read()` and `write()`, the serial thread that alone owns the port | positronic_hardware plugin (the driver), its SerialArm thread, positronic_protocol frames; the Atom firmware in the arm's base | Jetson, arm | §6, §7.1; `src/positronic_hardware/README.md` |
| Sensors and actuators | Move and sense | 6 joint servos, the gripper servo, the USB wrist camera | arm | `diagrams/layers.svg` |

Across the layers, on the Jetson: **safety_supervisor** watches the mission and the driver and halts
the hardware layer, and **thermal_park** parks a hot arm (or, with `idle_park_s` set, an idle one),
then asks the supervisor to stop (§8).

Rules:
- Each layer talks only to the layer directly below it, through ROS interfaces. Two exceptions, on
  purpose: the supervisor commands the hardware layer from the side (§8), and thermal_park sends its
  park straight to arm_controller.
- Only the real-time layer touches the serial port: `/dev/ttyTHS1`, opened exclusive, used by one
  thread (§7.1).
- Degrees and firmware units exist only below the plugin; SI units above it (REP 103,
  `docs/CONTRIBUTING.md`, Units).
- Silence does not stop the arm (measured, #20): if commands stop mid-motion, the arm finishes the
  move to its last target. Every stop has to be sent (§8, §9).

## 3. Nodes (deployment view)

Every node of the running system, the machine it runs on and who starts it. RViz and Gazebo run on
the laptops; move_group and the mission node run on a laptop or on the Jetson, one of the two
(ADRs 0003, 0011); everything that touches or guards the arm runs on the Jetson, so a laptop or
Wi-Fi failure cannot leave the arm unguarded (ADR 0006).

| Node | Package | Machine | Lifecycle node? | Started by | What it does | Evidence |
|---|---|---|---|---|---|---|
| mission_node | positronic_mission | laptop or Jetson | yes | `mission.launch.py`; a person configures and activates it | Serves `/mission/go_to_pose`, sends the 25 Hz mission heartbeat, serves `/mission/stop` and `/mission/reset` | `src/positronic_mission/include/positronic_mission/mission_node.hpp:74`; `src/positronic_mission/src/mission_node.cpp:121-158` |
| positronic_mission_moveit | positronic_mission | laptop or Jetson, inside mission_node's process | no: a plain node the MoveIt backend makes for `MoveGroupInterface` | mission_node | Checks the planning scene, plans, executes, stops | `src/positronic_mission/src/moveit_backend.cpp:52-54` |
| move_group | moveit_ros_move_group | laptop or Jetson | no | `move_group.launch.py` | Plans (OMPL by default, Pilz since #253); hands the trajectory to arm_controller | `src/positronic_moveit_config/launch/move_group.launch.py:30-31,40` |
| rviz2 | rviz2 | laptop | no | `move_group.launch.py` (`rviz:=true`) | Shows the arm; its MotionPlanning panel can send goals to move_group | `move_group.launch.py:50`; `src/positronic_moveit_config/config/moveit.rviz` |
| planning_scene.py | positronic_moveit_config | laptop or Jetson | no, one-shot | `move_group.launch.py` | Loads the bench and five walls into the planning scene, then exits | `move_group.launch.py:65`; `src/positronic_moveit_config/scripts/planning_scene.py:95` |
| go_to_point.py | positronic_moveit_config | laptop | no | a person | Sends a GoToPose goal for each x y z typed in cm from a jog zero, with a fixed orientation. On quit, the all-zero joint pose, through `/compute_fk` | `src/positronic_moveit_config/scripts/go_to_point.py:65-66` (#229) |
| send_goals.py | positronic_moveit_config | laptop | no, a test tool | a person | The sim-to-real goals of #53: plans with Pilz PTP, checks each plan, then executes it on move_group, without the mission node. It reads the servo temperatures first (#261) | `src/positronic_moveit_config/scripts/send_goals.py:81-84,436-439,557-558` (#253, from the code: merged after the check) |
| `ros2_control_node`: controller_manager, arm_controller, gripper_action_controller, joint_state_broadcaster, and the hardware component positronic_arm | controller_manager, positronic_hardware | Jetson | no: the controllers and the hardware component have the ros2_control lifecycle, driven through controller_manager's services | `driver.launch.py`, the hardware component left inactive under `supervised.launch.py` | The 30 Hz control loop and the driver; one process (§7.1) | `src/positronic_bringup/launch/driver.launch.py:229-265` |
| robot_state_publisher | robot_state_publisher | Jetson | no | `driver.launch.py` | Publishes the URDF and `/tf` from `/joint_states` | `driver.launch.py:217` |
| thermal_park | positronic_bringup | Jetson | no | `driver.launch.py` | Parks the arm when a servo stays at 65 degC, or after `idle_park_s` without motion (off by default, #208), then calls the supervisor's stop; while it parks, `/thermal_park/parking` is true and mission_node refuses goals | `driver.launch.py:293`; `src/positronic_bringup/scripts/thermal_park.py:335,405-429` |
| safety_supervisor | positronic_safety | Jetson | yes | `supervised.launch.py` configures it; a person activates it | Watches the mission heartbeat and the driver's faults, halts the arm, resumes it | `src/positronic_safety/include/positronic_safety/safety_supervisor.hpp:81`; `src/positronic_bringup/launch/supervised.launch.py:70-82` |
| wrist_camera.py | positronic_bringup | Jetson | no | `camera.launch.py` (`camera:=true`) | Publishes the USB wrist camera | `src/positronic_bringup/launch/camera.launch.py:98-100` |

`ros2 node list` also shows nodes that launch, tf2 and MoveIt make for themselves
(`/launch_ros_*`, `/transform_listener_impl_*`, `/move_group_private_*`, `/moveit_*`,
`/moveit_simple_controller_manager`): they are not ours and have no row here.

## 4. Node graph and interface contracts

What runs on the laptop and what runs on the Jetson (ADR 0003), and the topics, actions and services
between them: [diagram](diagrams/nodes_and_topics.svg) (source: `diagrams/nodes_and_topics.drawio`).

The tables below are the interface control document: every topic, action and service between our
nodes, with its type, its QoS, who publishes or serves it and who subscribes or calls it. QoS is
what `ros2 topic info --verbose` showed on the running system, per endpoint; the history depth is
from the code where DDS does not report it. Deadline, lifespan and liveliness lease were infinite
and liveliness automatic on every endpoint. "System default" means the node asks for
`rclcpp::SystemDefaultsQoS()` and the RMW decides (§5).

How it was checked (each in its own terminal of the dev container, `backend:=fake`, CycloneDDS):

```bash
ros2 launch positronic_bringup supervised.launch.py backend:=fake
ros2 launch positronic_moveit_config move_group.launch.py rviz:=false
ros2 launch positronic_bringup mission.launch.py
ros2 lifecycle set /mission_node configure
ros2 lifecycle set /mission_node activate
ros2 lifecycle set /safety_supervisor activate
ros2 node list; ros2 topic list -t; ros2 action list -t; ros2 service list -t
```

RViz and the wrist camera did not run (no display in the container, `camera:=false` is the
default): their rows come from the code. So do send_goals.py's (#253, merged after the check), a
test tool the node graph does not draw.

### Topics

| Topic | Type | Publisher (QoS) | Subscribers (QoS) | Rate | Evidence |
|---|---|---|---|---|---|
| `/mission/heartbeat` | `positronic_interfaces/msg/Heartbeat` | mission_node (best effort, volatile, keep last 1) | safety_supervisor (best effort, volatile, keep last 1); thermal_park (best effort, keep last 1), only with `idle_park_s` above 0: MOVING counts as motion (#208, from the code). The supervisor counts a heartbeat only while `/mission_node` is the topic's only publisher (#258, ADR 0009) | 25 Hz, only while the mission node is active | `src/positronic_mission/src/mission_node.cpp:121,158`; `thermal_park.py:425-428`; `src/positronic_safety/src/safety_supervisor.cpp:202-203,578-586`; `src/positronic_bringup/config/safety_supervisor.yaml:40-41` |
| `/safety_supervisor/heartbeat` | `positronic_interfaces/msg/Heartbeat` | safety_supervisor (best effort, volatile, keep last 1) | positronic_arm, the hardware component's node (best effort, volatile, keep last 1): counts only while `/safety_supervisor` is the only publisher (#258) | 50 Hz, not while STOPPED | `safety_supervisor.cpp:223-224`; `src/positronic_hardware/src/positronic_hardware.cpp:285-293`; #136 |
| `/safety_supervisor/status` | `positronic_interfaces/msg/SafetyStatus` | safety_supervisor (reliable, transient local, keep last 1) | thermal_park (reliable, transient local, keep last 1) | on every mode change, latched | `safety_supervisor.cpp:221-222`; `src/positronic_bringup/scripts/thermal_park.py:414-415` |
| `/thermal_park/parking` | `std_msgs/msg/Bool` | thermal_park (reliable, transient local, keep last 1) | mission_node (reliable, transient local, keep last 1): refuses goals while true | from just before a park until the supervisor's stop answers, latched | `thermal_park.py:417-419`; `mission_node.cpp:123-127,311`; #208, from the code (merged after the check) |
| `/controller_manager/activity` | `controller_manager_msgs/msg/ControllerManagerActivity` | controller_manager (reliable, transient local, keep last 1) | safety_supervisor (reliable, transient local, keep last 1) | on every hardware or controller state change, latched | `safety_supervisor.cpp:214-215`; `src/positronic_safety/include/positronic_safety/supervisor_logic.hpp:101`; #228 |
| `/dynamic_joint_states` (carries the driver's `fault_code`) | `control_msgs/msg/DynamicJointState` | joint_state_broadcaster (system default) | safety_supervisor (best effort, volatile, keep last 1) | 30 Hz | `src/positronic_bringup/config/jetson_controllers.yaml:17-24`; `safety_supervisor.cpp:204`; `safety_supervisor.yaml:47`; #35, #45 |
| `/joint_states` | `sensor_msgs/msg/JointState` | joint_state_broadcaster (system default) | robot_state_publisher (best effort, volatile, keep last 5); thermal_park (reliable, volatile, keep last 10); move_group (system default) | 30 Hz | `src/positronic_bringup/launch/driver.launch.py:217,247`; `thermal_park.py:408` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | positronic_arm (reliable, volatile): fault and servo temperatures, 1 Hz and at once on a fault change; controller_manager (reliable, volatile) | safety_supervisor (reliable, volatile, keep last 10); thermal_park (reliable, volatile, keep last 10); send_goals.py (reliable, volatile, keep last 10), only before a run | 2 Hz on the topic | `positronic_hardware.cpp:1009-1017`; `safety_supervisor.cpp:208-209`; `thermal_park.py:409`; `send_goals.py:557-558`; #121, #261 |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | thermal_park (reliable, volatile, keep last 10), only to park | arm_controller (system default); thermal_park (reliable, volatile, keep last 10): someone else's trajectory is motion, and replaces a park | on a park | `thermal_park.py:405,423-424` |
| `/arm_controller/follow_joint_trajectory/_action/status` | `action_msgs/msg/GoalStatusArray` | arm_controller (the action's status topic) | thermal_park (reliable, transient local, keep last 1): a goal accepted or executing is motion | on every goal change | `thermal_park.py:359,421-422`; #208, from the code |
| `/robot_description` | `std_msgs/msg/String` | robot_state_publisher (reliable, transient local) | controller_manager (reliable, transient local); rviz2 | latched | `driver.launch.py:217` |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | robot_state_publisher (reliable; volatile and transient local, keep last 100) | move_group; rviz2 | 30 Hz, latched | `driver.launch.py:217` |
| `/trajectory_execution_event` | `std_msgs/msg/String` | positronic_mission_moveit (reliable, volatile): `MoveGroupInterface::stop()` | move_group (reliable, volatile, keep last 10) | on a mission stop or cancel | `src/positronic_mission/src/moveit_backend.cpp:157-161` |
| `/wrist_camera/image_raw` | `sensor_msgs/msg/Image` | wrist_camera.py, or Gazebo's bridge in simulation | rviz2 | camera rate | `src/positronic_bringup/launch/camera.launch.py:98-100`; not run |

Inside `ros2_control_node`, not over DDS: the controllers write the six joint positions and
`gripper_controller/position` into positronic_arm's command interfaces, and joint_state_broadcaster
reads its state interfaces (positions, velocities, `driver/fault_code`, `driver/pose_age_s`). These
are shared memory in one process, read and written once per cycle (§7.1).

### Actions

| Action | Type | Server | Clients | Evidence |
|---|---|---|---|---|
| `/mission/go_to_pose` | `positronic_interfaces/action/GoToPose` | mission_node | a person (`ros2 action send_goal`); go_to_point.py | `mission_node.cpp:141`; `go_to_point.py:65`; `src/positronic_interfaces/action/GoToPose.action` |
| `/move_action` | `moveit_msgs/action/MoveGroup` | move_group | positronic_mission_moveit (plan) | `moveit_backend.cpp:96` |
| `/execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | move_group | positronic_mission_moveit (execute); send_goals.py | `moveit_backend.cpp:106,146`; `send_goals.py:84` |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | arm_controller | move_group (its moveit_simple_controller_manager); safety_supervisor, to cancel every goal in a halt | `src/positronic_moveit_config/config/moveit_controllers.yaml:24-34`; `safety_supervisor.cpp:245`; `safety_supervisor.yaml:13` |
| `/gripper_action_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | gripper_action_controller | move_group (moveit_simple_controller_manager) | `moveit_controllers.yaml:36-40` |

### Services

| Service | Type | Server | Clients | Evidence |
|---|---|---|---|---|
| `/safety_supervisor/stop` | `std_srvs/srv/Trigger` | safety_supervisor | thermal_park, after a park; a person | `safety_supervisor.cpp:238`; `thermal_park.py:407` |
| `/controller_manager/set_hardware_component_state` | `controller_manager_msgs/srv/SetHardwareComponentState` | controller_manager | safety_supervisor: inactive in a halt, active in a resume | `safety_supervisor.cpp:240` |
| `/controller_manager/switch_controller` | `controller_manager_msgs/srv/SwitchController` | controller_manager | safety_supervisor: controllers off in a halt, on in a resume | `safety_supervisor.cpp:243`; `safety_supervisor.yaml:25` |
| `/mission/stop`, `/mission/reset` | `positronic_interfaces/srv/StateTrigger` | mission_node | a person | `mission_node.cpp:128,134` |
| `/get_planning_scene` | `moveit_msgs/srv/GetPlanningScene` | move_group | positronic_mission_moveit, before every goal: a goal is refused while an object of the scene is missing; send_goals.py, the same check | `moveit_backend.cpp:219-252`; `send_goals.py:83`; #230 |
| `/plan_kinematic_path` | `moveit_msgs/srv/GetMotionPlan` | move_group | send_goals.py (Pilz PTP) | `send_goals.py:81` |
| `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | move_group | send_goals.py (`--solve-ik`) | `send_goals.py:82` |
| `/compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` | move_group | positronic_mission_moveit (GoToPose mode 1, straight line) | `moveit_backend.cpp:133` |
| `/apply_planning_scene` | `moveit_msgs/srv/ApplyPlanningScene` | move_group | planning_scene.py, once at launch | `planning_scene.py:95` |
| `/compute_fk` | `moveit_msgs/srv/GetPositionFK` | move_group | go_to_point.py | `go_to_point.py:66` |
| `/mission_node/change_state`, `/safety_supervisor/change_state` | `lifecycle_msgs/srv/ChangeState` | the two lifecycle nodes | a person (`ros2 lifecycle set`); `supervised.launch.py` configures the supervisor | `supervised.launch.py:78-82` |

Services and actions use the default service QoS (reliable, volatile). The parameter, logger and
type-description services every node has are left out.

## 5. QoS

Why each kind of topic has the QoS of §4. Checked with `ros2 topic info --verbose <topic>`.

| Kind | Topics | QoS | Why | Evidence |
|---|---|---|---|---|
| Heartbeats | `/mission/heartbeat`, `/safety_supervisor/heartbeat` | best effort, volatile, keep last 1, both ends | Only the arrival matters: an old heartbeat resent late would hide the gap the receiver is timing. The receiver times the gap itself (300 ms in the supervisor, 500 ms in the driver), not the DDS deadline QoS. Since #258 an arrival counts only while the expected node is the topic's only publisher, read from the graph every 100 ms (ADR 0009) | `safety_supervisor.cpp:202,224,578-586`; `safety_supervisor.yaml:41`; #45, #136, #258 |
| Fault data | `/dynamic_joint_states` at the supervisor | best effort, volatile, keep last 1 | The newest fault code is all the supervisor needs. 200 ms with none is a fault of its own (FAULT_DATA_LOST) | `safety_supervisor.cpp:204`; `safety_supervisor.yaml:47` |
| Latched state | `/safety_supervisor/status`, `/controller_manager/activity`, `/thermal_park/parking`, `/robot_description`, `/tf_static` | reliable, transient local, keep last 1 | A node that starts later gets the current state at once, without waiting for the next change: a mission node configured mid-park refuses goals at once | `safety_supervisor.cpp:215,222`; `thermal_park.py:411-419`; `mission_node.cpp:123-127` |
| Reasons and temperatures | `/diagnostics` | reliable, volatile, keep last 10 | A fault reason or a temperature must not be dropped; a new subscriber does not need old ones | `safety_supervisor.cpp:209`; `thermal_park.py:409`; `send_goals.py:557-558` |
| ros2_control and MoveIt defaults | `/joint_states`, `/dynamic_joint_states` (publisher), `/arm_controller/joint_trajectory` (subscriber), move_group's `/joint_states` | system default: on CycloneDDS reliable, volatile, keep last 1 | Upstream code asks for `SystemDefaultsQoS()`, so the RMW decides. On Fast DDS the same endpoints were reliable and transient local (publishers) and best effort (subscribers). A move back to Fast DDS changes these three rows | joint_state_broadcaster 4.43.1 `joint_state_broadcaster.cpp:141-152`; joint_trajectory_controller `joint_trajectory_controller.cpp:1036-1037`; #231 |
| Services and actions | all of §4 | default service QoS: reliable, volatile | Every request needs its answer | rclcpp defaults |

The halt does not depend on any of this crossing the network: the supervisor, controller_manager
and the driver are all on the Jetson (ADR 0006). The only safety traffic over Wi-Fi is the mission
heartbeat, and losing it is itself a halt.

## 6. Timing budget

The path of a goal from MoveIt to the arm, step by step: [diagram](diagrams/goal_path.svg)
(source: `diagrams/goal_path.drawio`).

All numbers are **low-latency, soft-deadline** figures: a mean, a p99 and the largest value seen, not a guaranteed bound. They were measured on the arm on 3 December 2026, on the Jetson, with `dev` at 988efdb (after #186 and #188): SCHED_FIFO 50 for the control loop and 45 for the serial thread, the gripper mounted, factory servo registers. The runs, the tools and the data are in [`docs/03_verification/timing_budget`](../03_verification/timing_budget/README.md). The rows marked DDS cross the middleware and were measured with Fast DDS, then again with CycloneDDS, which every machine runs since #231 (4 December): every one within a few ms of the Fast DDS figure, but for one of the 20 steps of the end to end, a cycle later (199.5 ms).

All times are in ms.

### Per loop

| Loop | Period | Deadline | Mean | p99 | Max | Report |
|---|---|---|---|---|---|---|
| controller_manager update loop (`update_rate` 30 Hz), 10 min idle. DDS | 33.3 | no period over 50 (#39) | 33.3 | 34.3 | 36.7 | `timing_budget`, from `rt_profile` |
| The same with the CPUs busy, 2 min. DDS | 33.3 | the same | 33.3 | 33.4 | 33.5 | the same |
| Serial turn, one `send_angles` to the next, 10 min | 33.3 | one period | 33.3 | 37.8 | 50.2 | `timing_budget` |
| Serial turn, `send_angles` to the end of the Atom's sync-write | each turn | `echo_timeout`, 60 | 18.1 | 26.9 | 44.0 | `timing_budget` |
| Age of the pose sample at `read()` (#120) | each cycle | under one period, 33.3 | 12.5 | 21.7 | 51.4 | `timing_budget`, from `pose_age` |
| Temperature from the poll frames, while sends go out, 10 min | one per send, 33.3 | the overheat cut needs 1 s of readings | 33.3 | 41.4 | 70.1 | `timing_budget` |
| Temperature from `get_servo_temps`, when no send goes out | 1000 | the same | 1006.1 | 1016.4 | 1017.3 | `timing_budget` |

- **Jitter of the control loop (#39):** as the glossary defines it, the lateness of each stamp against the 30 Hz schedule: p99 1.12 ms idle, 0.08 ms with the CPUs busy and 1.07 ms during the steps (max 3.53, 0.14 and 1.62). The standard deviation of the period is 0.37 ms idle. No period was over 50 ms, idle, with the CPUs busy or during 20 steps of 5 deg.
- **Pauses of `/joint_states` (#124):** about ten cycles without a message, 333 to 337 ms, seen on Fast DDS and not on CycloneDDS ([`rt_profile/pauses.md`](../03_verification/rt_profile/pauses.md)). On 3 December the Fast DDS bags had twelve: 333.3 and 366.7 ms in the afternoon, and ten of 233 to 333 ms in the evening fault trials (supervisor 7, mission node 2, `move_group` 1), all before the supervisor was monitoring. The twenty CycloneDDS trials of the same evening had none.
- **Serial turn:** 30 of the 18483 intervals were over 40 ms and none over 50.2 ms. The cause of those 30 was not isolated.
- **Pose age:** six of the 1730 samples were between 48 and 52 ms, a pose one turn old.

### The serial turn on the tap of 24 November 2026

The tap of #182 (13 min, 18097 sends, before #186 and #188) read with the tools of 3 December. This replaces the numbers of #32, measured before #170.

| | 24 Nov 2026 | 3 Dec 2026 |
|---|---|---|
| Period of the turn, every interval | mean 43.7, p99 75.7, max 104.5 | mean 33.3, p99 37.8, max 50.2 |
| Period, with no other request between two sends | mean 30.7, p99 36.2, max 52.8 | the same as above |
| Standard deviation of the period | 19.5 | 1.4 |
| `send_angles` to the end of the sync-write | mean 19.0, p99 27.1, max 65.3 | mean 18.1, p99 26.9, max 44.0 |
| Sync-write later than `echo_timeout` (60 ms) | 1 of 18097, at 65.3 | 0 of 18484 |
| No sync-write at all before the next send | 0 | 0 |

![Period of the serial turn, 24 Nov 2026](../03_verification/timing_budget/figures/turn_period_2026-11-24.png)

![Period of the serial turn, 3 Dec 2026](../03_verification/timing_budget/figures/turn_period_2026-12-03.png)

On 24 November one interval in three had the gripper's own request between two sends, which made it 72 ms long. #188 removed that request. When a send gets no sync-write within `echo_timeout`, the driver sends an unchanged target again only after `REPEAT_RETRY` (1 s); a new target goes out at once. Over the eleven taps of 24 November, 30 November and 3 December a sync-write came that late after 4 of 129891 sends. Three were followed by the 1 s wait. After the fourth (119.7 ms, 30 November) the target of J1 had changed, and the next send came 127 ms after it.

### Safety reactions

| Reaction | Configured limit | Measured | n | Report |
|---|---|---|---|---|
| Link watchdog: last bytes from the arm to the timeout flag | 200 | 193.7 to 201.0, mean 198.5 | 6 | `timing_budget`, from `link_timeout` |
| Stop: stop frame to the end of its ack (#103) | 80 (`ACK_TIMEOUT`), then the stop goes out again | 36.4 to 40.0 | 38 | `timing_budget` |
| Overheat cut (#182): stop frame to the end of its ack | 70 degC for 1 s (47 in the run of 24 Nov); the ack within 80 | 37.3 | 1 | `timing_budget`, tap of 24 Nov |
| Overheat cut: stop frame to the power off frame | after the stop's ack | 38.6 | 1 | the same |
| Overheat cut: stop frame to torque off on the servo bus | none | 99.5 | 1 | the same |
| Tracking fault: the `read()` that saw the lag to the stop frame | 8 deg for 300 (1 deg in these runs) | 299.7 to 304.4 in nine trials, 331.8 to 338.2 in four | 13 | `timing_budget` |
| Tracking fault: the send that put the target over the limit to the stop frame | none | 334.2 to 339.3 in nine trials, 368.1 to 372.6 in four | 13 | the same |
| Supervisor heartbeat (25 Hz, #45): last mission heartbeat to the halt. DDS | 300 | 300.6 to 325.7 | 15 | `timing_budget`, from `safety_supervisor` |
| Supervisor heartbeat: halt to J1 at rest. DDS | none | 213.8 to 335.2, and 415.4 and 488.8 once each | 15 | the same |
| Supervisor heartbeat: stop frame to servo 1 standing still | none | 31.7 to 122.8, and 240.8 once | 10 | `timing_budget` |
| Dead-man check (#136): last supervisor heartbeat to fault 4. DDS | `supervisor_timeout_ms`, 500 | 501.5 to 530.6 | 15 | `timing_budget` |
| Dead-man check: stop frame to servo 1 standing still | none | 31.3 to 35.7 | 10 | the same |

- **Link watchdog:** the plugin reads the flag once per `read()`, so fault 1 comes up to one period (33 ms) later. That step was not timed.
- **Overheat cut:** not run again on 3 December, because it powers the servos off and the arm falls. The row is the cut of 24 November.
- **Tracking fault:** measured with `tracking_error_deg:=1`, so that the lag of a normal move trips it and nobody has to hold the arm. The check runs once per `read()`: the stop came nine periods (300 ms) after the `read()` that saw the lag in nine of the thirteen trials, and ten periods (333 ms) after it in four.
- **Supervisor heartbeat:** on the serial tap servo 1 did not stand still after the stop frame in 8 of the 10 trials: it went 3 to 5 steps more (0.26 to 0.44 deg), the last one 84 to 302 ms after the stop frame. Why is not known (#236). On `/joint_states` two of the fifteen trials stood still, then went 0.35 and 0.53 deg further.
- With 1 to 15 samples these rows give a range, not a p99.

### End to end

From a trajectory point to the `/joint_states` message that shows the arm moving, measured in one piece with 20 steps of 5 deg on J1 (DDS):

| Path | ms |
|---|---|
| The cycle whose `write()` took the point to the first `/joint_states` that shows motion | 166.8 mean, 167.6 max: five cycles in all 20 steps |
| A point that arrives just before a cycle, to a subscriber on the Jetson: 166.8 + 4.0 | 171 |
| A point that arrives just after a cycle: 166.8 + 33.3 + 4.0 | 204 |
| The same with a pause of #124 (333 ms) at that moment | 537 |

The last row is a sum: no step of 3 December fell in a pause. The serial turn and the control loop take one of the five cycles. The other four are the arm; the steps had no tap, so they were not timed there. On the tracking ramp, whose first target was only 0.33 deg ahead, servo 1's first new position came 177 to 210 ms after the first new target.

The measurements of sprints 1 and 2 (pymycobot calls, stalls, the port budget) describe the driver before #150, #170 and #182. They are in [`docs/03_verification/serial_measurement`](../03_verification/serial_measurement/docs/serial_link.md).

## 7. Runtime views

### 7.1 Threads (concurrency view)

Inside `ros2_control_node` on the Jetson, two threads share the driver. The control loop must never
wait on the serial port, so the port belongs to a thread of its own and the two meet only in
lock-free buffers: [diagram](diagrams/driver_inside.svg) (source: `diagrams/driver_inside.drawio`).

| Thread | Scheduling | Runs | Owns | Evidence |
|---|---|---|---|---|
| Control loop | SCHED_FIFO 50, 30 Hz | `read()`, every controller's `update()`, `write()`, once per cycle | the command and state interfaces, the joint limits, the fault code, the supervisor's dead-man check | §6; `jetson_controllers.yaml:16`; `src/positronic_hardware/README.md` |
| Serial thread (SerialArm) | SCHED_FIFO 45 (`serial_priority`, #186) | one turn: a pending stop or power on first, then the pose, the temperatures, the send | the port `/dev/ttyTHS1`, opened exclusive; the order of every request, so no reply can be taken for another's | `src/positronic_hardware/include/positronic_hardware/serial_arm.hpp`; `driver.launch.py:168` |

Between them: a buffer with the newest pose (serial thread → `read()`), a buffer with the newest
command (`write()` → serial thread, which `write()` also wakes), and a non-blocking halt request that
the serial thread serves first in its next turn. `write()` does no I/O, allocates nothing and throws
nothing (`docs/CONTRIBUTING.md`, the control loop rules).

### 7.2 A goal and a halt, step by step (dynamic view)

**A goal**, from MoveIt to the servos, with the time each step took on the arm:
[diagram](diagrams/goal_path.svg) (source: `diagrams/goal_path.drawio`).

1. A person, or go_to_point.py, sends a GoToPose goal to mission_node (`/mission/go_to_pose`).
2. positronic_mission_moveit checks the planning scene (`/get_planning_scene`), plans
   (`/move_action`), then executes (`/execute_trajectory`).
3. move_group sends the whole trajectory once to arm_controller
   (`/arm_controller/follow_joint_trajectory`).
4. arm_controller samples it every cycle and writes the targets into the driver's command
   interfaces; `write()` checks them and hands them to the serial thread.
5. The serial thread sends them to the Atom, which moves the servos. The pose comes back the same
   way, up to `/joint_states`. A point reaches `/joint_states` 171 to 204 ms after it reaches the
   Jetson (§6, End to end).

**A halt**, from any trigger (§8) to a stopped arm. The supervisor does three steps, in this order,
all on the Jetson:

1. `set_hardware_component_state` inactive: the driver's `on_deactivate` sends the stop and waits for
   the arm's ack.
2. Cancel every goal of arm_controller (`/arm_controller/follow_joint_trajectory`).
3. `switch_controller`: the command controllers off, so no trajectory has anywhere to go.

Then the supervisor deactivates itself (STOPPED). With the fake backend the three steps ended 3.0,
8.9 and 70.0 ms after the HALT line (9 December 2026); on the arm, from a stop command to the arm
at rest took 284 to 389 ms (`docs/03_verification/estop/README.md`). Resume is the reverse: a person
activates the supervisor, which activates the hardware component, then the controllers.

### 7.3 Lifecycle states (state view)

The hardware component and the safety supervisor, with what triggers each transition:
[diagram](diagrams/lifecycle.md). The supervisor's mode on `/safety_supervisor/status`
(STOPPED, RESUMING, MONITORING, HALTING) is finer than its lifecycle state: the halt runs while the
node is still active.

## 8. Safety view

What can stop the arm, from the closest to the servos outwards. A halt always ends as a stop frame
that the serial thread sends first in its next turn; nothing stops the arm by going silent (§2).

| Who | Trigger | What happens | Measured | Evidence |
|---|---|---|---|---|
| Driver | A joint or gripper command outside its limits (#34) | Refused: stop, ERROR, component unconfigured | refusal decided 28 to 38 ms | `positronic_hardware.cpp:918-940`; `docs/03_verification/estop/README.md` |
| Driver | No reply from the arm for 200 ms (#35) | Fault 1 latched, halt; the component stays active and the supervisor halts on the fault | 193.7 to 201.0 ms | §6 Safety reactions; `docs/03_verification/link_timeout/link_timeout.md` |
| Driver | A joint 8 deg behind its target for 300 ms (#103) | Fault 2 latched, halt | 299.7 to 338.2 ms from the `read()` that saw it | §6 Safety reactions |
| Driver | A servo at 70 degC for 1 s (#115, #199, #261) | Stop, then power off: the arm goes limp. ERROR | stop ack 37.3 ms | §6 Safety reactions |
| Driver | No supervisor heartbeat for 500 ms (#136) | Fault 4 latched, halt, ERROR: the driver stops the arm on its own | 488 to 527 ms from the kill | `docs/03_verification/estop/README.md` |
| Supervisor | No mission heartbeat for 300 ms (#45) | Halt (HEARTBEAT_LOST) | 280 to 313 ms (mission node killed), 311 to 327 ms (laptop link down) | `docs/03_verification/estop/README.md` |
| Supervisor | A driver fault on `/dynamic_joint_states`, or no fault data for 200 ms | Halt (DRIVER_FAULT, FAULT_DATA_LOST) | | `safety_supervisor.cpp:204`; `safety_supervisor.yaml:47` |
| Supervisor | `~/stop` from a person or from thermal_park | Halt (STOP_SERVICE) | decided 4 to 51 ms; arm at rest 284 to 389 ms | `docs/03_verification/estop/README.md` |
| thermal_park | A servo at 65 degC for 1 s, or (`idle_park_s` above 0) that long with no motion, while the supervisor is monitoring | Parks the arm, then calls `~/stop`; mission_node refuses goals meanwhile | | `thermal_park.py:14,47-59,335`; #208 |
| mission_node | `/mission/stop`, a cancel, or its deactivate | Stops its own MoveIt execution; nothing else | | `moveit_backend.cpp:157-161` |

What none of them covers:

- **If the driver's process dies, nothing stops the arm.** No software is left to send the stop:
  the supervisor halts in 194 to 216 ms, but its requests go to a controller manager that is gone
  ("hardware not confirmed"). In 3 trials J1 went on 0.4 to 0.5 deg after its last status frame and
  stopped short of the last target the driver sent, never past it (#236). The over-temperature cut
  and the thermal park die with the driver. The same holds if Linux on the Jetson dies. Until the
  hardware stop button (#27): the power plug (ADR 0006).
- **A dead serial line.** The driver sees it in 200 ms, but its stop cannot get through: the arm
  finishes the move to its last target, 6 times out of 6 (#35).
- **move_group killed.** Nothing halts: arm_controller goes on with the trajectory it has until a
  stop comes (`docs/03_verification/estop/README.md`).
- **NaN in a trajectory.** Tested on `forward_position_controller` only: it drops the message and
  the arm goes on to its last good command, no halt. Not tested on arm_controller: a NaN that
  reached `write()` would be refused by the driver's check (`joint_limit_check.hpp`), as a target
  past a limit is (`docs/03_verification/estop/README.md`).

Why the supervisor runs on the Jetson and not in the mission node, the driver or a controller:
ADR 0006.

## 9. The three rules of the M1 architecture

### Rule 1: what the arm does when Linux or the link dies

The arm keeps going to its last target, unless a stop reaches it. Measured case by case:

| What dies | What the arm does | Measured | Evidence |
|---|---|---|---|
| The command stream stops (a process, Linux or the link), no stop sent | Finishes the move to its last target, ending 0.5 to 0.7 deg short, never past it | 17 of 17 trials, 14 to 37 deg away at the cut | #20; `docs/03_verification/serial_measurement/docs/serial_link.md` |
| The serial link, while active | The driver raises fault 1 and the supervisor halts, but the stop cannot get through: the arm finishes its last target | timeout 194.0 to 201.3 ms; 6 of 6 trials | #35; `docs/03_verification/link_timeout/link_timeout.md` |
| The mission node, or the laptop's link | The supervisor halts after 300 ms without the mission heartbeat | 280 to 313 ms (kill, 10 trials); 311 to 327 ms (link down, 3) | #45, #52; `docs/03_verification/estop/README.md` |
| The supervisor | The driver's dead-man check halts after 500 ms | 488 to 527 ms (10 trials) | #136; `docs/03_verification/estop/README.md` |
| The driver's process, or Linux on the Jetson | Nothing in software stops it: it goes to its last target. Only the power plug | 3 trials, 0.4 to 0.5 deg after the last status frame | #236; ADR 0006 |
| A halt on a dead link, then someone resumes | Refused until the driver is restarted, so its old targets cannot go out | read from the code, not triggered live | #228; `safety_supervisor.cpp:262` |

### Rule 2: the same interface in simulation and on hardware

A node above the hardware layer cannot tell Gazebo from the arm. What is shared and what differs:
[diagram](diagrams/sim_vs_real.svg) (source: `diagrams/sim_vs_real.drawio`).

- **The same:** controller names, types and the 30 Hz rate, so the same
  `/arm_controller/follow_joint_trajectory` and `/gripper_action_controller/gripper_cmd`
  (`src/positronic_bringup/config/ros2_controllers.yaml`, `jetson_controllers.yaml:16`,
  `moveit_controllers.yaml`); the same MoveIt configuration and the same robot model for MoveIt and
  the mission node (`move_group.launch.py:18-32`, `mission.launch.py:51-58`); the same
  `/joint_states`, `/tf` and camera topics.
- **Different:** the hardware plugin (gz_ros2_control or `positronic_hardware/RobotSystem`), the
  clock (sim time), and what only the real arm has: the serial link, the temperatures, the fault code
  and the supervisor, which `gazebo.launch.py` does not start.
- **Measured gap:** the same three MoveIt routes on the arm stay within 3.9 deg of Gazebo on every
  joint, RMS at most 3.1 deg, and most of the gap is Gazebo's 0.30 s lag (#53,
  `docs/03_verification/sim_to_real/README.md`). Since #261 Gazebo's position gain is 0.2, not
  0.1: joint 1 lags 0.14 s, the arm's 0.18 s (`ros2_controllers.yaml`).

### Rule 3: every node that can move the arm

`docs/CONTRIBUTING.md` asks that every node that can move the arm be a lifecycle node. Two of them
are (mission_node, safety_supervisor); the ros2_control parts have their own lifecycle; the rest are
not, and the table says how the stop cuts each one.

| Node | Moves the arm through | Lifecycle? | How the stop cuts it | Evidence |
|---|---|---|---|---|
| mission_node (with positronic_mission_moveit) | GoToPose → `/move_action` + `/execute_trajectory` → move_group | yes. Activate is refused without MoveIt; a goal is refused without the planning scene (#230) or while thermal_park parks (#208) | Its own `/mission/stop` and its deactivate stop the MoveIt execution. Any halt cancels arm_controller's goals and switches the controllers off. If it dies, its heartbeat stops: halt in about 300 ms | `mission_node.hpp:74`; `moveit_backend.cpp:157-161,219-252`; `docs/03_verification/estop/README.md` |
| safety_supervisor | Activates the hardware component and the controllers in a resume; never sends a target | yes, activated only by a person | It is the stop. If it dies, the driver's dead-man check halts in about 500 ms | `safety_supervisor.hpp:81`; `supervised.launch.py:70-82` |
| The driver (hardware component positronic_arm) | Sends every target on the serial line | ros2_control lifecycle, not a ROS node; inactive at launch under `supervised.launch.py` | Deactivate is a stop with its ack; it refuses and halts on its own (§8). **If it dies, nothing stops the arm** | `positronic_hardware.cpp:564-579`; `driver.launch.py:237` |
| arm_controller, gripper_action_controller; forward_position_controller (only by hand) | The driver's command interfaces | ros2_control controller lifecycle | All three are switched off in every halt | `safety_supervisor.yaml:25-28`; `jetson_controllers.yaml:37` |
| move_group | `/arm_controller/follow_joint_trajectory`, `/gripper_action_controller/gripper_cmd` | no | Not by itself: the halt cancels arm_controller's goals and switches the controllers off, so its trajectory has nowhere to go. Killing it does not stop the arm | `moveit_controllers.yaml:24-40`; `docs/03_verification/estop/README.md` |
| rviz2 (MotionPlanning panel) | move_group's actions | no | The same as move_group | `src/positronic_moveit_config/config/moveit.rviz` |
| thermal_park | `/arm_controller/joint_trajectory` (its park), then `/safety_supervisor/stop` | no | Parks only while the supervisor reports MONITORING; with the controllers off its park goes nowhere. A goal sent straight to arm_controller replaces its park; the stop still comes | `thermal_park.py:55-59,405-429` |
| send_goals.py | `/execute_trajectory` → move_group, past the mission node: no parking flag, no heartbeat | no, a test tool (#53) | The same as move_group: any halt cancels arm_controller's goals and switches the controllers off. It refuses a plan faster than 15 deg/s or within 10 deg of a limit (unless no nearer than its start), and moves nothing with the scene objects missing, or with a servo at 55 degC or more (with `--platform arm` also without a temperature), and refuses `--platform gazebo` on domain 17 (#261); Ctrl+C cancels its goal | `send_goals.py:234,390,411,509-510,717-720,727,734-741`; `src/positronic_moveit_config/scripts/README.md` |
| go_to_point.py | `/mission/go_to_pose` only, so every check of the mission node applies; it also moves the arm at start and on quit | no | Every stop of the mission node and the supervisor; Ctrl+C cancels its goal | `go_to_point.py:65`; `src/positronic_moveit_config/scripts/README.md` |
| A person with the ros2 CLI | `ros2 action send_goal` to arm_controller, `ros2 topic pub /arm_controller/joint_trajectory` | n/a | The same as move_group: any halt switches the controllers off | §4 |

## Review

Acceptance requires one reviewer from each block.

| Block | Reviewer | Date | Status | Comments |
|---|---|---|---|---|
| A, Motion and safety | | | pending | |
| B, Planning and simulation | | | pending | |
| C, Quality and measurement | | | pending | |
