# Arm-belt contract

**Version 0.1.0, draft.** Agreed when 2 team members approve it, one of them the owner of #289.

This page says how the arm's software and the belt's software talk to each other: which topics
and services exist, what they carry, how fast, and what happens when something fails. The belt
node (item 43) and its firmware (item 42b) are built from it, before the parts arrive.

The same contract is in [`arm_belt.yaml`](arm_belt.yaml). The YAML is what the tests read
(`scripts/test_belt_contract.py`). If this page and the YAML disagree, the YAML wins, and the
page is fixed in the same PR. The frames on the serial cable are in the serial protocol page
(second PR of #290).

## Units

Every ROS interface uses SI units (REP 103, CONTRIBUTING 3.6): metres, seconds, m/s. Encoder
counts and the microcontroller's clock exist only inside the belt node and the firmware.

## Frame

| Frame | Parent | Origin | Axes |
|---|---|---|---|
| `belt` | `g_base` | the IR sensor's line, on the belt surface, in the middle of its width | x along the travel, z up, y to the left |

The pose of `belt` in `g_base` comes from the cell geometry file of #288, as a static transform.
A position on the belt is a distance along x.

## Node

`belt_node` is a lifecycle node on the Jetson, next to the safety supervisor, so the stop never
crosses Wi-Fi (ADR 0006). It talks to the microcontroller over USB serial.

## Topics

| Topic | Type | Publisher → subscribers | QoS | Rate |
|---|---|---|---|---|
| `/belt/status` | `positronic_interfaces/msg/ConveyorStatus` | belt_node → mission_node | reliable, transient local, keep last 1 | on change, latched |
| `/belt/position` | `positronic_interfaces/msg/ConveyorPosition` | belt_node → mission_node | best effort, volatile, keep last 1 | 50 Hz |
| `/belt/object_seen` | `positronic_interfaces/msg/ConveyorEvent` | belt_node → mission_node | reliable, volatile, keep last 10 | on each object |
| `/safety_supervisor/status` | `positronic_interfaces/msg/SafetyStatus` | safety_supervisor → belt_node | reliable, transient local, keep last 1 | on change, latched |
| `/safety_supervisor/heartbeat` | `positronic_interfaces/msg/Heartbeat` | safety_supervisor → belt_node | best effort, volatile, keep last 1 | 50 Hz, silent while STOPPED |

- `/belt/status`: the state (STOPPED, RUNNING, FAULT), the reason of the last stop and the speed
  in m/s. Latched, like the supervisor's status, so a node that starts later knows the state at
  once.
- `/belt/position`: how far the belt surface has moved along x since the node was activated (m),
  and its speed (m/s). The stamp is the time of the encoder count on the Jetson's ROS clock:
  belt_node maps the microcontroller's clock onto it, and the microcontroller's clock never
  leaves belt_node. So the arm knows where an object is at a given time. Best effort: only the
  newest position matters.
- `/belt/object_seen`: an object crossed the IR sensor's line, with the belt position and the
  stamp at that moment, on the same clock. Reliable: a lost event is a lost object.
- `/safety_supervisor/heartbeat`: a heartbeat counts only while `/safety_supervisor` is the
  topic's only publisher (ADR 0009, as in the arm driver since #258). A bag played back or a
  second supervisor does not keep the belt running.
- The three `Conveyor*` messages are created in item 43.

## Services

| Service | Type | Server | Clients | Meaning |
|---|---|---|---|---|
| `/belt/start` | `std_srvs/srv/Trigger` | belt_node | mission_node, a person | Refused unless belt_node is active and the supervisor is in MONITORING |
| `/belt/stop` | `std_srvs/srv/Trigger` | belt_node | mission_node, a person | Always accepted, also in FAULT |

The belt runs at one speed, a parameter of belt_node set from #289.

## Timeouts

| Timeout | Value | Who times it |
|---|---|---|
| Supervisor heartbeat | 0.5 s | belt_node. The same as the arm driver's (architecture §5) |
| Serial watchdog | 0.5 s | the microcontroller: no valid frame from the Jetson |
| Serial link | 0.5 s | belt_node: no valid frame from the microcontroller |
| Encoder stall | 0.5 s | the microcontroller: running and the count does not change |

## What each failure means

The rule: **when in doubt, the belt stops.** STOPPED is restarted with `/belt/start`; FAULT needs
the node to be deactivated and activated again, so a person looks first.

| Failure | Who sees it | Belt | State |
|---|---|---|---|
| Supervisor leaves MONITORING | belt_node | stops | STOPPED |
| No supervisor heartbeat for 0.5 s (a heartbeat counts only while `/safety_supervisor` is the only publisher) | belt_node | stops | STOPPED |
| No valid frame from the Jetson for 0.5 s (USB unplugged, node killed) | microcontroller | stops by itself | FAULT |
| No valid frame from the microcontroller for 0.5 s | belt_node | stops | FAULT |
| Frame with a wrong checksum or length | both ends | no change: the frame is dropped and is not a valid frame | unchanged |
| Running and the encoder count unchanged for 0.5 s | microcontroller | stops | FAULT |
| belt_node deactivated, cleaned up or shut down | belt_node | stops before the transition ends | STOPPED (the microcontroller's watchdog then puts it in FAULT; activating clears it) |
| Microcontroller rebooted (power flicker, its reset button) | microcontroller: starts in FAULT | stays stopped, even while belt_node asks it to run | FAULT |
| E-stop button pressed | hardware: cuts the motor's power | stops | FAULT |

## Version

`MAJOR.MINOR.PATCH`, in this page and in the YAML, changed in the same PR:
- MAJOR: a change that breaks the other side (a topic renamed or removed, a type or unit changed).
- MINOR: something added that the other side can ignore (a new topic, a new failure).
- PATCH: wording, or a value that does not change the behaviour of the other side.

A MAJOR change needs the same approvals as the first version.
