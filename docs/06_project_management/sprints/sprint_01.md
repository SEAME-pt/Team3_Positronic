# Sprint 1

19 Oct to 30 Oct 2026. Review on Friday 30 Oct.

Sprint goal: the real arm is visible in ROS 2 from any laptop, and every PR
is built and tested by CI.

| Role | Who |
|---|---|
| Scrum Master | |
| A, motion and safety | |
| B, planning and simulation | |
| C, quality and measurement | |

## Goals

| Goal | Done when | Issues |
|---|---|---|
| G1 Driver publishes joint states from the Jetson container | /joint_states at the rate fixed by G7 for 10 min, no period above 2x nominal, measured with ros2 topic hz and a bag | #19 #21 #22 #23 |
| G2 Real arm mirrored in RViz on a laptop | Arm moved by hand, RViz follows with less than 100 ms delay, no mirrored joint | #24 |
| G3 CI in the team image on every PR | Build, 1 GoogleTest, 1 pytest, ROS format check (ament lint), all green on a PR to dev | #28 |
| G4 Simulation baseline | URDF in RViz with sliders, MoveIt demo planning and executing with mock hardware, Gazebo running a 3-point trajectory | #25 #26 |
| G5 Architecture document v1 | Layers, node graph with topic names, message types, draft timing budget, reviewed by all three pairs | #29 |
| G6 Planning scene loaded | Table, base and workspace limits as collision objects from a yaml, a goal inside the table is rejected in simulation | #42 |
| G7 Serial link measured | Read rate and jitter over 10 min, write streaming at 20 to 50 Hz, silence test, update rate proposed | #20 |

Numbers are initial targets, confirmed with the first measurements (#20).

Not in this sprint: commands to the arm from ROS 2 (sprint 2), MoveIt on
hardware (sprint 3), HIL runner (sprint 3).

## Sprint backlog

Scrum Master: #31 Sprint 01 file.

A
- #21 Serial protocol library in C++
- #22 Hardware interface plugin: init and read with a fake backend
- #23 /joint_states at the measured rate from the Jetson container

B
- #24 Real arm mirrored in RViz on a laptop
- #25 mycobot description and MoveIt config building on Jazzy
- #26 Arm in Gazebo with ros2_control
- #42 Planning scene: table, base and workspace limits

C
- #19 Jetson driver image (arm64) starts on boot
- #20 Measure the serial link: read rate, write streaming, silence
- #28 CI in the team Docker image on every PR
- #29 Architecture document v1

Order inside the sprint: #20 first (two days, fixes the update rate for #22
and #23), #19 by Wednesday of week 1 so #23 can run on the Jetson in week 2,
#24 after #23.

## Definition of done

- PR to dev, 2 approvals (pair partner + one from another pair), CI green, `make format-check` clean
- Tests added or updated, or the PR says why not
- Docs updated if an interface or behaviour changed
- Numbers in the PR evidence section when the story has one

## Bench calendar

| | Mon | Tue | Wed | Thu | Fri |
|---|---|---|---|---|---|
| Morning | C (#20) | A | A | B (#24) | demo prep |
| Afternoon | A | B | C | A | review |

Outside the slot: simulation or fake backend.

## Daily log

One file per day in `../standups/sprint_01/`:
- [2026-10-19](../standups/sprint_01/2026-10-19.md)
- [2026-10-20](../standups/sprint_01/2026-10-20.md)
- [2026-10-21](../standups/sprint_01/2026-10-21.md)
- [2026-10-22](../standups/sprint_01/2026-10-22.md)
- [2026-10-23](../standups/sprint_01/2026-10-23.md)
- [2026-10-26](../standups/sprint_01/2026-10-26.md)
- [2026-10-27](../standups/sprint_01/2026-10-27.md)
- [2026-10-28](../standups/sprint_01/2026-10-28.md)
- [2026-10-29](../standups/sprint_01/2026-10-29.md)
- [2026-10-30](../standups/sprint_01/2026-10-30.md)

## Notes for the review

Add a line here during the sprint: anything measured, broken, learned or
worth showing on Friday.

-

## Review (30 Oct)

| Goal | Done | Evidence |
|---|---|---|
| G1 Driver publishes joint states from the Jetson container (#19 #21 #22 #23) | Yes | 10 min 30 s run on the real arm at the 30 Hz chosen in G7: 18905 messages, mean 30.00 Hz, 0 periods above 66.7 ms, max period 41.9 ms (`docs/03_verification/joint_states_rate/joint_states_rate.md`, PR #93). 50 Hz was also run and failed (88 periods above 40 ms, max 615.9 ms), so 30 Hz is the default. The arm did not move in either run. |
| G2 Real arm mirrored in RViz on a laptop (#24) | Yes | Every joint moved by hand, model followed, no mirrored joint. Over a direct cable, 5 min: 15000 messages, 0 above 100 ms, median 16.6 ms, p99 18.6 ms, worst 71.7 ms (`docs/03_verification/rviz_mirror/rviz_mirror.md`, PR #79). Over Wi-Fi the same test failed: 17 messages above 100 ms, worst 202.3 ms. The driver ran at 50 Hz for this test, not 30 Hz. |
| G3 CI in the team image on every PR (#28) | Yes | CI runs format-check, build and test in the team image on every PR to dev (`.github/workflows/ci.yml`, PR #75 merged 21 Oct). CI was green on PRs #76 (GoogleTest in `positronic_protocol`), #78, #79 and #93 (pytest in `positronic_bringup`). PR #75 itself merged with its own CI run failed. |
| G4 Simulation baseline (#25 #26) | Partly | Gazebo: 3-point 9 s trajectory ended `SUCCEEDED`, both controllers active, real-time factor 0.97 to 0.99 on a laptop (PR #78, `src/positronic_bringup/README.md`). RViz with sliders: PR #74 shows the arm and the slider steps. MoveIt planning against the planning scene works in Gazebo (PR #89) but no MoveIt demo executing with mock hardware was found, and `docs/setup/simulation.md` named in #25 is not in the repo. |
| G5 Architecture document v1 (#29) | Partly | `docs/02_architecture/architecture.md` merged 28 Oct (PR #90) with layers, terminology and a draft timing budget using the #20 numbers. Sections 3 Nodes, 4 Node graph and 5 QoS are still TODO. Sign-off table is empty (all three blocks `pending`). PR #90 had 2 approvals (blocks B and C). Node graph and review table were completed later (document rewritten in PR #255, 11 Dec). |
| G6 Planning scene loaded (#42) | Yes | `planning_scene.yaml` loads bench, four walls and roof as 6 collision objects (PR #89, 28 Oct). Goal folded into the bench was rejected (error_code 99999, contact bench vs gripper_base), goal above the bench planned (error_code 1). 2 tests in `test_planning_scene.py`. Done in Gazebo with MoveIt, as the PR describes. |
| G7 Serial link measured (#20) | Yes | Read alone 10 min: 60,800 reads, mean 101.3 Hz, p99 period 16.16 ms, max 26.79 ms, no stalls. Write streaming 16 to 50 Hz in fresh mode 1: 30 Hz clean in 5 of 5 runs (18,005 writes, 0 stalls), 40 Hz bad in 5 of 5, 50 Hz mean 47.4 Hz with bursts of stalls. Silence test: arm finishes the move after the stream stops (8 finished, 2 ambiguous of 10). Proposed 30 Hz, fresh mode 1 (`docs/03_verification/serial_measurement/docs/serial_link.md`, PR #84, measured 26 Oct). Not measured: read rate while a write stream runs. |

Demo: arm moved by hand, RViz follows. CI green on a PR. Gazebo trajectory.

Measured this sprint: joint state rate 30.00 Hz with max period 41.9 ms over 630.1 s
(`joint_states_rate.md`), mirror delay median 16.6 ms and worst 71.7 ms over cable, worst 202.3 ms
over Wi-Fi (`rviz_mirror.md`), serial link jitter on the read period std dev 1.96 ms, p99 16.16 ms
and max 26.79 ms, and write lateness p99 below 0.6 ms at 30 Hz (`serial_link.md`).

Challenges:

Areas to improve:

## Sprint 2 goals, draft

- Hardware interface write() and joint_trajectory_controller on the real arm
- Joint limit check and communication timeout in the driver
- Same 3-point trajectory in Gazebo and on hardware, difference plotted
- Real-time profile v1
