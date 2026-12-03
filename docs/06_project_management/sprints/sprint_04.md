# Sprint 4

30 Nov to 11 Dec 2026, the last sprint of M1. Planning presented on Friday 27 Nov, before the
sprint, as an exception. M1 review and retrospective on Friday 11 Dec.

Planning presentation: `07_presentations/sprint_04/planning`.

Sprint goal: M1 is delivered: every deliverable has measured evidence on the real arm.

Scrum Master: Rui Moura (@ruimouradev). One owner per issue on the board.

## Calendar

8 working days: 6 to build, 2 to rehearse and present.

| Day | What |
|---|---|
| Mon 30 Nov | Day 1 |
| Tue 1 Dec | Public holiday |
| Fri 4 Dec | Standups of week 1 to `dev` (one PR) |
| Tue 8 Dec | Public holiday |
| Wed 9 Dec | Everything M1 asks is merged to `dev` |
| Thu 10 Dec | Rehearsal of the demo, on `dev` as merged on 9 Dec |
| Fri 11 Dec | M1 review and retrospective, then `dev` to `main` and tag `v0.4.0` |

## Goals

The five M1 deliverables. A goal is **Yes** when its evidence is on `dev` by Wed 9 Dec with the
numbers below. Otherwise it is **No**, with what is missing. Evidence is filled in when the PR
merges.

| Goal | Done when | Issues | Owner | Evidence | Achieved |
|---|---|---|---|---|---|
| G1 Pose error | `docs/03_verification/pose_error/README.md`: 20 goals from the same start pose, position and orientation error of each at `tcp`, mean and max, on the arm and in Gazebo, with the method and its uncertainty | #44 | Leandro | | |
| G2 E-stop under fault injection | `docs/03_verification/estop/README.md`: stop command, node killed, link dropped, bad data and supervisor killed, each by a script in `scripts/fault`, with a timestamped log, a video and the time from the fault to zero velocity. The five run live at the rehearsal | #52 | Rui | | |
| G3 Sim-to-real report | `docs/03_verification/sim_to_real/README.md` final: the same 3 MoveIt goals in Gazebo and on the arm, after #160, with the max and mean difference per joint and a plot of each | #53 | Vinícius | | |
| G4 Architecture document | In `docs/02_architecture/`: layer diagram, node graph that matches `ros2 node list` and `ros2 topic list`, message contracts, the three M1 rules answered, and the timing budget of G5 | #54 | Felipe | | |
| G5 Timing budget and real-time profile | One row per loop (period, deadline, measured mean and max, source) and per safety reaction (limit, measured time), the end-to-end sum, and the period and jitter of the control loop and of the serial cycle plotted | #127 | Rui | | |

## Sprint backlog

The issues the goals depend on. Week as planned, status and PR kept current.

| Issue | What | Owner | Week | Status | PR |
|---|---|---|---|---|---|
| #201 | Joint zeros J1 to J5 | Wallace | 1 | Open | |
| #200 | TCP at the gripper tip | Vinícius | 1 | Open | |
| #160 | Servo gains of the six joints | Vinícius | 1 | Open | |
| #142 | RMW: CycloneDDS or Fast DDS | Wallace | 1 | Open | |
| #186 | Real-time priority | Rui | 1 | Closed 1 Dec | #222 |
| #188 | Gripper read from the poll | Pedro | 1 | Open | |
| #202 | Supervisor: no resume on a dead link | Felipe | 1 | Open | |
| #203 | CI: two asserts on two snapshots | Felipe | 1 | Open | |
| #204 | CI: GHA cache upload error | Felipe | 1 | Closed 30 Nov | #219 |
| #207 | Terminal script x, y, z | Leandro | 1 | Open | |
| #205 | Planning scene retried and checked | Wallace | 2 | Open | |
| #206 | get_angles replies checked | Pedro | 2 | Open | |
| #208 | Park after a minute without goals | Felipe | 2 | Open | |
| #209 | Heartbeat from the expected node, ADR | Pedro | 2 | Open | |
| #218 | Rosbag of the #104 chain on the arm | Vinícius | - | Open | |
| #56 | This file | Rui | 2 | Open | |

#134 and #185 are in the milestone but were closed on 25 Nov, before the sprint. #218 came from
#104 after the planning.

## Risks

| Risk | What we do | Status |
|---|---|---|
| The arm misses our own 5 mm target: joints stop 0.5 to 1.5 deg short, up to 2.7 deg on J4 | #201, #200 and #160. M1 asks for the error reported, the 5 mm is ours | Open |
| The arm halts with no fault when a ros2 command starts on the Jetson | Checked after #142 and #186. If it remains, it gets its own issue before #52 records | Open: switch to CycloneDDS decided on 2 Dec (0 pauses against 6 with Fast DDS in the #142 runs), checked again once it is merged |
| New servo gains heat a joint or make it oscillate | One joint at a time, temperature read after each change, a change that heats is undone | Open |
| One arm, and 15 of 20 issues need it | Slots from early morning to late evening | Open |

## Daily log

One file per day in `../standups/sprint_04/`.

- [2026-11-30](../standups/sprint_04/2026-11-30.md)
- [2026-12-01](../standups/sprint_04/2026-12-01.md) (public holiday)
- [2026-12-02](../standups/sprint_04/2026-12-02.md)
- [2026-12-03](../standups/sprint_04/2026-12-03.md)

## Notes for the review

Merged so far:

- 30 Nov: a GHA cache error no longer fails the CI image build (#219, closes #204).
- 30 Nov: a rosbag of every arm session by one script (#198).
- 30 Nov: the mission chain on the real arm (#217).
- 1 Dec: SCHED_FIFO for the control loop and the serial thread (#222, closes #186).
- 1 Dec: the arm parks at 63 degC and the cut is raised to 65 degC (#199).
- 1 Dec: the mission chain test waits for `/joint_states` before its first goal (#224).

## Review and retrospective (11 Dec 2026)

To fill on 11 Dec: the Achieved column of the goals, the demo, and the retrospective.

### Sprint 3 actions

| Action | Done |
|---|---|
| Book the arm in slots through the Scrum Master | |
| The Scrum Master writes the standup file the same day | |
| An issue that needs the arm records its evidence in the same session | |

### Went well

### Went badly

### Actions

## M1 retrospective

To fill on 11 Dec: goals met per sprint (1 to 4), what M2 inherits (open issues, open risks,
measured baseline), what we keep or drop, the facilitators' feedback, and at most three actions
with an owner each.
