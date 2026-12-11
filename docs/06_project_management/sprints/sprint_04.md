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

The five M1 deliverables. A goal is **Yes** when its evidence is on `dev` by the review on Fri
11 Dec with the numbers below, **Partly** when only part of it is, and **No** otherwise, with what
is missing. Evidence is filled in when the PR merges.

| Goal | Done when | Issues | Owner | Evidence | Achieved |
|---|---|---|---|---|---|
| G1 Pose error | `docs/03_verification/pose_error/README.md`: 20 goals from the same start pose, position and orientation error of each at `tcp`, mean and max, on the arm and in Gazebo, with the method and its uncertainty | #44 | Leandro | `pose_error/README.md`. Gazebo: 20 of 20 goals, 0.1 mm and 0.08 deg at most (#248). Arm: 10 of the 20 goals, all OK, 14.3 mm mean and 21.8 mm max by a ruler on 9 of them (about ±5 mm, up to ±10 mm on the far goals), 6.3 mm mean and 11.6 mm max from the FK of the joints, orientation 2.08 deg mean and 3.05 deg max (#254) | Partly: 10 of the 20 goals on the arm |
| G2 E-stop under fault injection | `docs/03_verification/estop/README.md`: stop command, node killed, link dropped, bad data and supervisor killed, each by a script in `scripts/fault`, with a timestamped log, a video and the time from the fault to zero velocity. The five run live at the rehearsal | #52 | Rui | `estop/README.md`: 54 trials of the six cases that halt the arm (the NaN case, which does not halt by design, is not counted), over four sessions (3 Dec, 4 Dec twice, 10 Dec), each by a script in `scripts/fault` with a timestamped log. Ranges over the four sessions. Stop command: halt in 4 to 55 ms, arm at rest in 284 to 389 ms. Mission node killed: halt in 280 to 554 ms. Supervisor killed: fault 4 in 488 to 527 ms (#237, #241). The seven cases of #52 ran live on 10 Dec (#252) | Yes |
| G3 Sim-to-real report | `docs/03_verification/sim_to_real/README.md` final: the same 3 MoveIt goals in Gazebo and on the arm, after #160, with the max and mean difference per joint and a plot of each | #53 | Vinícius | `sim_to_real/README.md`: the same three MoveIt goals, 9 runs in Gazebo and 9 on the arm, all reached. The arm stays within 3.9 deg of Gazebo on every joint, RMS at most 3.1 deg, and most of the gap is Gazebo's 0.30 s lag (#253) | Yes |
| G4 Architecture document | In `docs/02_architecture/`: layer diagram, node graph that matches `ros2 node list` and `ros2 topic list`, message contracts, the three M1 rules answered, and the timing budget of G5 | #54 | Felipe | `architecture.md`: layers, nodes, node graph with the interface contracts, QoS, the timing budget, the runtime and safety views, and the three M1 rules answered (#255) | Yes |
| G5 Timing budget and real-time profile | One row per loop (period, deadline, measured mean and max, source) and per safety reaction (limit, measured time), the end-to-end sum, and the period and jitter of the control loop and of the serial cycle plotted | #127 | Rui | `timing_budget/README.md` and section 6 of `architecture.md`: control loop 33.3 ms mean, p99 34.3 ms, max 36.7 ms over 10 min idle. Serial turn p99 37.8 ms, max 50.2 ms. Trajectory point to `/joint_states` 171 to 204 ms. Every safety reaction with its measured time (#238) | Yes |

## Sprint backlog

The issues the goals depend on. Week as planned, status and PR kept current.

| Issue | What | Owner | Week | Status | PR |
|---|---|---|---|---|---|
| #201 | Joint zeros J1 to J5 | Wallace | 1 | Closed 9 Dec | #246 |
| #200 | TCP at the gripper tip | Vinícius | 1 | Closed 11 Dec | #233, #257 |
| #160 | Servo gains of the six joints | Vinícius | 1 | Closed 9 Dec | #242 |
| #142 | RMW: CycloneDDS or Fast DDS | Wallace | 1 | Closed 4 Dec | #231 |
| #186 | Real-time priority | Rui | 1 | Closed 1 Dec | #222 |
| #188 | Gripper read from the poll | Pedro | 1 | Closed 2 Dec | #226 |
| #202 | Supervisor: no resume on a dead link | Felipe | 1 | Closed 4 Dec | #228 |
| #203 | CI: two asserts on two snapshots | Felipe | 1 | Closed 2 Dec | #227 |
| #204 | CI: GHA cache upload error | Felipe | 1 | Closed 30 Nov | #219 |
| #207 | Terminal script x, y, z | Leandro | 1 | Closed 7 Dec | #229 |
| #205 | Planning scene retried and checked | Wallace | 2 | Closed 4 Dec | #225, #230 |
| #206 | get_angles replies checked | Pedro | 2 | Closed 11 Dec (merged 10 Dec) | #249 |
| #208 | Park after a minute without goals | Felipe | 2 | Closed 10 Dec | #240 |
| #209 | Heartbeat from the expected node, ADR | Pedro | 2 | Closed 11 Dec | #251, #258 |
| #218 | Rosbag of the #104 chain on the arm | Vinícius | - | Closed 11 Dec | #256 |
| #56 | This file | Rui | 2 | Closed 11 Dec | this PR |

#134 and #185 are in the milestone but were closed on 25 Nov, before the sprint. #218 came from
#104 after the planning. #232, #236, #243 and #250 were added to the milestone during the sprint.

## Risks

| Risk | What we do | Status |
|---|---|---|
| The arm misses our own 5 mm target: joints stop 0.5 to 1.5 deg short, up to 2.7 deg on J4 | #201, #200 and #160. M1 asks for the error reported, the 5 mm is ours | Closed: the error is measured and reported in G1, 6.3 mm mean from the joints and 14.3 mm by a ruler (#254) |
| The arm halts with no fault when a ros2 command starts on the Jetson | Checked after #142 and #186. If it remains, it gets its own issue before #52 records | Open: CycloneDDS on every machine since 4 Dec (#231), decided from the #142 runs (0 pauses against 6 with Fast DDS). Not checked again since: the bringup README (#198, 30 Nov) still says a ros2 process starting next to an active supervisor can halt the arm, and the #250 runner followed it on 10 Dec. Followed in #259 |
| New servo gains heat a joint or make it oscillate | One joint at a time, temperature read after each change, a change that heats is undone | Closed: gains chosen and written at activate (#242). On 10 Dec J5 still reached 65 degC holding goals with the gripper, and the driver cut the torque (#250) |
| One arm, and 15 of 20 issues need it | Slots from early morning to late evening | Closed: no slots were booked, and the arm was shared with no conflicts |

## Daily log

One file per day in `../standups/sprint_04/`.

- [2026-11-30](../standups/sprint_04/2026-11-30.md)
- [2026-12-01](../standups/sprint_04/2026-12-01.md) (public holiday)
- [2026-12-02](../standups/sprint_04/2026-12-02.md)
- [2026-12-03](../standups/sprint_04/2026-12-03.md)
- [2026-12-04](../standups/sprint_04/2026-12-04.md)
- [2026-12-07](../standups/sprint_04/2026-12-07.md)
- [2026-12-08](../standups/sprint_04/2026-12-08.md) (public holiday)
- [2026-12-09](../standups/sprint_04/2026-12-09.md)
- [2026-12-10](../standups/sprint_04/2026-12-10.md)
- [2026-12-11](../standups/sprint_04/2026-12-11.md)

## Notes for the review

Merged in the sprint:

- 30 Nov: a GHA cache error no longer fails the CI image build (#219, closes #204).
- 30 Nov: a rosbag of every arm session by one script (#198).
- 30 Nov: the mission chain on the real arm (#217).
- 30 Nov: the Claude PR review runs on Opus 5.5 at medium effort by default (#221).
- 1 Dec: SCHED_FIFO for the control loop and the serial thread (#222, closes #186).
- 1 Dec: the arm parks at 63 degC and the cut is raised to 65 degC (#199).
- 1 Dec: the mission chain test waits for `/joint_states` before its first goal (#224).
- 2 Dec: a lost planning scene request is retried (#225).
- 2 Dec: the sprint 03 file and its standups (#220, closes #48).
- 2 Dec: the gripper read from servo 7's poll frame (#226, closes #188).
- 2 Dec: one snapshot of the fake arm per assert (#227, closes #203).
- 4 Dec: `make format-check` fails where `make format` would change a file (#235, closes #234).
- 4 Dec: CycloneDDS on every machine (#231, closes #142).
- 4 Dec: a goal is refused unless the planning scene is loaded (#230, closes #205).
- 4 Dec: no resume after a halt on a dead link (#228, closes #202).
- 4 Dec: pose goals placed at the gripper `tcp`, part 1 of #200 (#233).
- 5 Dec: the timing budget of every loop (#238, closes #127).
- 7 Dec: the e-stop fault scripts and results, part 1 of #52 (#237).
- 7 Dec: the terminal script, x y z typed and the arm goes there (#229, closes #207).
- 9 Dec: the chosen servo gains written at activate (#242, closes #160).
- 9 Dec: the driver-killed case and the halt bound of J1 (#241, closes #236).
- 9 Dec: thermal_park counts only new temperature readings (#244, closes #243).
- 9 Dec: the joint zeros read on the arm (#246, closes #201).
- 9 Dec: MoveIt goals at 15 deg/s with velocity scaling 1.0 (#247, closes #232).
- 10 Dec: get_angles replies checked for range and jumps (#249, closes #206).
- 10 Dec: the live e-stop rehearsal (#252, closes #52).
- 10 Dec: the pose error of 20 goals in Gazebo (#248, closes #44).
- 10 Dec: the arm parks after `idle_park_s` without motion (#240, closes #208).
- 11 Dec: ADR 0009, a heartbeat only from the expected node (#251).
- 11 Dec: the final sim-to-real report (#253, closes #53).
- 11 Dec: the mission chain results on the real arm (#256, closes #218).
- 11 Dec: the gripper `tcp` checked on the arm (#257, closes #200).
- 11 Dec: a heartbeat counts only from the expected node (#258, closes #209).
- 11 Dec: the pose error of 10 goals on the arm (#254, closes #250).
- 11 Dec: the M1 architecture document (#255, closes #54).

## Review and retrospective (11 Dec 2026)

G2 to G5 are **Yes**, G1 is **Partly** (table above). Review deck:
`07_presentations/sprint_04/review`.

Demo at the review on 11 Dec: the terminal script of #207 on the real arm, x y z typed and the
arm goes there.

### Sprint 3 actions

| Action | Done |
|---|---|
| Book the arm in slots through the Scrum Master | No. Not needed: the arm was shared with no conflicts |
| The Scrum Master writes the standup file the same day | Yes |
| An issue that needs the arm records its evidence in the same session | Yes |

### Went well

- All five M1 goals reached `dev` by the review, each with numbers from the arm, and every issue
  of the milestone is closed. G1 is Partly: 10 of its 20 goals ran on the arm.
- The e-stop: 54 trials in six cases on the arm, and a live rehearsal on 10 Dec.
- CycloneDDS was decided from measurements (0 pauses against 6 with Fast DDS) and runs on every
  machine since 4 Dec.
- With the new servo gains the rest error drops on every joint (#160), and MoveIt goals run at
  15 deg/s instead of 4.5 (#232).

### Went badly

- Of the 35 PRs merged in the sprint before this file, 11 went in on the last two days, 7 of
  them on review day. 10 of the 11 were opened from 9 Dec on, so the work finished late, it was
  not held in review. #160, planned for week 1, merged on 9 Dec, and G3 had to run after it.
  #258 merged after the review of #255 and moved the code lines that #255 points to.

### Actions

- At planning, mark the issues a goal waits for (like #160 for G3), and follow them at the
  standups. Owner: the Scrum Master of sprint 5.

## M1 retrospective

### Goals met per sprint

| Sprint | Goals | Met |
|---|---|---|
| 1 | 7 | 5 Yes, 2 Partly: G4 simulation baseline, G5 architecture document v1 |
| 2 | 6 | 6 Yes |
| 3 | 6 outcomes | 5 Yes, 1 Partly: O1 Cartesian moves on the arm, 4 of 5 goals |
| 4 | 5 | 4 Yes, 1 Partly: G1 pose error, 10 of the 20 goals on the arm |

### What M2 inherits

Risk 2 of this sprint, in #259.

### Keep and drop

- Keep: a measured number behind every goal, with its data under `docs/03_verification/`.
- Keep: an issue that needs the arm records its evidence in the same session.
- Drop: the merge deadline two days before the review. A goal counts when it is on `dev` by the
  review.

### Actions

- At planning, mark the issues a goal waits for, and follow them at the standups. Owner: the
  Scrum Master of sprint 5.
