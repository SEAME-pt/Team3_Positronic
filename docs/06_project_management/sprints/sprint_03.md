# Sprint 3

16 Nov to 27 Nov 2026. Planning on Monday 16 Nov; review and retrospective
on Friday 27 Nov.

Planning presentation: `07_presentations/sprint_03/planning`.

Sprint goal: the first functional version: Cartesian moves, gripper and
camera on the real arm.

| Role                                                       | Who                                                                    |
| ---------------------------------------------------------- | ---------------------------------------------------------------------- |
| Scrum Master (chair, scribe, weekly with the facilitators) | Wallace Lucas (@wlucas-f)                                              |
| Owners                                                     | One per issue on the board, and one person per outcome. No fixed teams |

Module: **M1**

## Outcomes

| Outcome | Done when | Issues | Owner |
|---|---|---|---|
| O1 Cartesian moves on arm | The same 5 Cartesian goals planned and executed in Gazebo, then from RViz on the real arm, MoveIt success and no JTC abort; GoToPose to 3 poses on the arm, and the mission node killed mid-trajectory halts the arm within 300 ms, 3 runs; launch test with `backend:=fake` in CI | #41 #104 | Vinícius |
| O2 Camera on the arm | Camera mount in the model matches the real arm; the wrist camera publishes images and `camera_info` from the Jetson in the URDF camera frame, calibrated (reprojection error in the README), `/joint_states` keeps 30 Hz with the camera on; age of the pose sample exported and recorded for 60 s | #97 #138 #120 | Leandro |
| O3 Gripper on the arm | Open, close and half through the gripper action, 5 runs each on the arm, within the recorded tolerance; MoveIt opens and closes it from RViz | #123 | Pedro |
| O4 Driver checks the arm | halt() and power_on() return only after the firmware ack; a command the arm does not follow raises TRACKING_ERROR; each fault's reason on `/diagnostics`; the 0.3 s loop pauses reproduced and explained in `pauses.md` | #103 #121 #124 | Rui |
| O5 Speed and dead-man | Firmware speed 30, 50 and 70 swept, with a table that keeps or lowers the 15 deg/s limit of #41; the driver stops on its own when the supervisor goes silent (SUPERVISOR_LOST), tested on the arm | #133 #136 | Felipe |
| O6 CI tests like the arm | FakeArm with the firmware behaviour measured in #33 (lag, wrist start-up, rest error, cut link) and a trajectory test in CI; coverage gate blocks below 80 % from the last day | #122 #46 | Wallace |

Also this sprint, outside the outcomes: `make format` idempotent and checked
in CI (#119, Felipe), architecture diagrams in the repo (#125, Felipe), the
sprint file (#48, Wallace).

Not in this sprint: servo temperature fault (moved to sprint 2 as the full
implementation of #115; #126 closed as not planned), pose error over 20 goals
(#44), e-stop demo (#52), final sim-to-real report (#53), final architecture
document (#54). Sprint 02 issues still open on 16 Nov are decided at the
planning.

## Sprint backlog

| Issue                                | Owner    | Week 1                                                              | Week 2                               | Days      | Depends on                                                |
| ------------------------------------ | -------- | ------------------------------------------------------------------- | ------------------------------------ | --------- | --------------------------------------------------------- |
| #41 MoveIt 2 on the real arm         | Vinícius | Part 1: real model with gripper and camera, yaml, 5 goals in Gazebo | Part 2: 5 goals on the arm           | 4         | #97; #124 for the limit (starts at 15 deg/s, scaling 0.3) |
| #104 Mission chain on the real arm   | Vinícius | Launch test in simulation                                           | 3 poses and node kill on the arm     | 2         | #41 part 1 (sim), part 2 (arm)                            |
| #97 Camera mount in the model        | Leandro  | Mount decided, URDF fixed (day 1)                                   | –                                    | 1         | –                                                         |
| #138 Wrist camera on the real arm    | Leandro  | Camera identified, driver in the Jetson image, launch               | Calibration, verification on the arm | 2–3 (USB) | #97                                                       |
| #120 Age of the pose sample          | Leandro  | –                                                                   | Interface, 60 s on the arm           | 1         | #103 (serial queue)                                       |
| #123 Gripper on the real arm         | Pedro    | Part 1: bytes recorded, frames                                      | Part 2: interface, controller, runs  | 5         | #41 part 1, serial queue, #122                            |
| #103 Stop confirmed by the firmware  | Rui      | Part 1: ack (by day 2); part 2: tracking fault (by day 5)           | –                                    | 3         | –                                                         |
| #124 Control-loop pauses             | Rui      | Runs alone on days 1–3, vmstat                                      | `pauses.md`, limit recommendation    | 2         | –                                                         |
| #121 Driver diagnostics              | Rui      | –                                                                   | Diagnostics node                     | 3         | #103                                                      |
| #119 make format idempotent in CI    | Felipe   | Format PR and CI step (day 1)                                       | –                                    | 0.5       | After PR 117, before any serial branch                    |
| #133 Firmware speed spike            | Felipe   | Parameter; one arm day, sweep 30/50/70                              | Table and `joint_limits.yaml` advice | 2         | #115 temperature request                                  |
| #136 Dead-man check                  | Felipe   | –                                                                   | Dead-man, last in the serial queue   | 2         | #45 merged, #35 FaultCode                                 |
| #125 Architecture diagrams           | Felipe   | –                                                                   | Six diagrams                         | 2         | #45 on dev                                                |
| #122 FakeArm with firmware behaviour | Wallace  | Lag, wrist, rest error, link cut                                    | –                                    | 4         | –                                                         |
| #46 Coverage gate at 80 %            | Wallace  | Missing tests                                                       | Gate blocks on the last day          | 1         | –                                                         |
| #48 Sprint 03 file                   | Wallace  | Goals, weekly notes                                                 | Review and retro                     | 1         | –                                                         |

Days are estimates from the Sprint 03 proposal and the issues. #138 assumes
a USB camera; a CSI camera means 4 to 5 days and is re-estimated first.
Whoever finishes early pulls one of the 1-day sprint 4 issues: #127, #128 or
#134.

Order inside the sprint:
- Day 1: #119 (`make format` on dev, CI fails when it changes anything,
  before any serial branch) and #97 (camera fixed before MoveIt moves the
  arm, because of the cable at +90 deg on joint 6).
- #97 before #41 and #138: the camera frame must be in the model first.
- #124 runs alone on days 1–3; its result keeps 15 deg/s or lowers it before
  `joint_limits.yaml` is closed. #133 gets its arm day before #41's.
- Serial queue, one PR at a time on `serial_arm.cpp` and the plugin: #103
  part 1 (day 2), #103 part 2 (day 5), #120, #123, #133, then #136 in week 2.
- FaultCode values are never renumbered: #103 uses TRACKING_ERROR = 2, #115
  appends its value, #136 appends SUPERVISOR_LOST.
- #122 closes in week 1, before #123 adds the gripper command to FakeArm.
- PRs in two parts: #103, #123, #133, #41. The others are one PR each.
- If #41 part 2 slips, the arm runs of #104 and the RViz part of #123 move to
  sprint 4; the rest of the sprint stands.

## How we work (new this sprint)

- **Weekly on Wednesday** (18 and 25 Nov), the whole team: how satisfied
  the group is, which the quick, technical dailies miss, and an agreed status
  the Scrum Master takes to the facilitators' weekly.
- **Blockers go to the Scrum Master**, the official channel: raised the day
  they appear, logged in the standup file.
- **Dependencies through the Scrum Master**: when an issue needs another
  first, or two issues touch the same file, the order is agreed through the
  SM. One PR at a time on a shared file.
- **AI review**: Claude reviews our PRs as a GitHub Action, on trial this
  sprint. Its comments are one more input; the two approvals and green CI
  still decide the merge. At the review we report what it caught.
- **Single point of follow-up: the SM.** Delays and dependencies are followed
  up by the Scrum Master with each owner, not chased informally between
  teammates, so the follow-up stays professional and in one place.

## Definition of done

- PR to dev, 2 approvals, CI green, `make format-check` clean
- Tests added or updated, or the PR says why not
- Docs updated if an interface or behaviour changed
- Numbers in the PR evidence section when the story has one

## Bench sessions

Every session needs the real arm: bench clear, hand on the plug, two people,
one person moving the arm.

| Issue | Session |
|---|---|
| #97 | Joint 6 to +90 deg once, photo next to Gazebo (day 1) |
| #124 | Days 1–3, JTC goals of #33, alone |
| #133 | One day, two people: 30 → 50 → 70, never 100 |
| #41 | 5 goals, after #97 fixed the camera |
| #138 | Joint 6 to +90 deg at speed 30 for the comparison image; 2 min of `rt_record.py` with the camera on |
| #103 | Ack delay, 20 samples; tracking fault |
| #121 + #120 | Fault injected; 60 s of pose age |
| #136 | Supervisor stopped, arm halts (week 2) |
| #104 | 3 poses, node kill, stop from the mission node |
| #123 | Twice: record the bytes; runs at the end |

Slots are booked through the Scrum Master.

## Daily log

One file per day in `../standups/sprint_03/`. The days nobody wrote down
(20, 24 to 27 Nov) were filled in from the commit history.

- [2026-11-16](../standups/sprint_03/2026-11-16.md)
- [2026-11-17](../standups/sprint_03/2026-11-17.md)
- [2026-11-18](../standups/sprint_03/2026-11-18.md)
- [2026-11-19](../standups/sprint_03/2026-11-19.md)
- [2026-11-20](../standups/sprint_03/2026-11-20.md)
- [2026-11-23](../standups/sprint_03/2026-11-23.md)
- [2026-11-24](../standups/sprint_03/2026-11-24.md)
- [2026-11-25](../standups/sprint_03/2026-11-25.md)
- [2026-11-26](../standups/sprint_03/2026-11-26.md)
- [2026-11-27](../standups/sprint_03/2026-11-27.md)

## Notes for the review

- Also delivered beyond the backlog: servo temperatures from the poll frames
  and the over-temperature cut by time (#182, the full #115), straight-line
  approach and retreat with `computeCartesianPath` (#140), the serial turn
  rebuilt on one request table and the Atom's poll (#149, #150, #170, #163),
  relief for a still joint pushing short of its target (#183), the grip kept
  on resume (#184), a rosbag of every arm session by script (#128), Wi-Fi
  power saving off on the Jetson (#167) and a shorter PR CI (#144, #145).
- Closed after the review: #104 on 30 Nov (its rosbag moved to #218), the
  arm parked at 63 degC with the cut raised to 65 degC on 1 Dec (#195, PR
  #199), and the architecture diagrams on 4 Dec (#125).
- AI review: Claude reviewed the PRs as a GitHub Action from this sprint on;
  since #221 it runs on Opus 5.5 at medium effort by default.

## Review & retrospective (27 Nov 2026)

| Outcome | Achieved | Evidence / reason |
|---|---|---|
| O1 Cartesian moves on arm | Partly | #41: 5/5 goals in Gazebo, 4/5 on the arm; goal 2 aborted twice on J5 at the 5° trajectory tolerance, because J5 does not start until its error passes 5° (#160 follows it). Peak tracking error 2.3–2.6°, final 0.4–1.8°, planned speed within the 0.3 scaling (`docs/03_verification/moveit_on_the_arm/`). #104: launch test with `backend:=fake` in CI (#217, 2 tests pass), chain run on the arm, but the node-kill halt time and the rosbag were not recorded (#218). |
| O2 Camera on the arm | Yes | #97: mount matches the real arm, photos next to Gazebo (`docs/03_verification/camera_mount/`). #138: 30 fps from the Jetson, reprojection RMS 0.800 px over 60 views, TF to `camera_link`; control loop holds 30.00 Hz with 0 late cycles with the camera on. #120: `pose_age_ms`, 60 s on the arm, 1801 samples, mean 26.4 ms, p99 32.9 ms, max 54.5 ms. |
| O3 Gripper on the arm | Yes | #123: 15/15 GripperCommand goals succeeded on the arm (open, closed, half, 5 each), largest error 0.0089 rad inside the 0.01 rad tolerance; opened and closed from RViz; recorded frames match pymycobot. |
| O4 Driver checks the arm | Yes | #103: `halt()` returns after the ack, 6–54 ms over 16 deactivates on the arm; TRACKING_ERROR (fault 2) raised on a held joint, stop on the wire 12 ms later. The 20-sample ack table is not in the README. #124: the loop does not pause; the broadcaster's publish blocks in Fast DDS, none with CycloneDDS (`docs/03_verification/rt_profile/pauses.md`). #121: reason on `/diagnostics` 16 ms after the fault, supervisor halted 3.9 ms after it. |
| O5 Speed and dead-man | Yes | #133: bytes 5 to 100 swept on the arm; above 30 the wrist aborts on J4, so the default stays 30 and the 15 deg/s limit stays (ADR 0008). #136: `kill -9` of the supervisor mid-move gives fault 4 in 509–532 ms, travel ≤ 0.52° over 7 trials; Ctrl+C makes the hardware inactive in 82–86 ms. |
| O6 CI tests like the arm | Yes | #122: FakeArm with lag, wrist start-up, rest error and link cut; trajectory test in CI (0.060 rad at 10 deg/s, 0.131 rad at 30 deg/s against 0.087). #46: coverage gate blocking from 23 Nov, every package ≥ 80 %. |

Demo: TODO, what was shown at the review on 27 Nov (no review deck in
`07_presentations/`).

Measured this sprint: MoveIt on the arm 4/5 goals, peak tracking error
2.3–2.6°; camera 0.800 px RMS at 30 fps with the loop at 30.00 Hz; pose age
p99 32.9 ms; gripper 15/15 within 0.0089 rad; stop ack 6–54 ms; fault reason
on `/diagnostics` in 16 ms; dead-man stop 509–532 ms; speed byte kept at 30.

### Went well

- 13 of the 16 backlog issues closed by 27 Nov, each with numbers from the
  arm, and much more beyond the backlog (see the notes above).
- The coverage gate became blocking on 23 Nov, ahead of the last day.

### Went badly

- One arm for six people: bench time was the blocker named most often in
  the standups (#133 on 24 and 25 Nov).
- Standups were not written on 20 and 24 to 27 Nov; they were filled in
  afterwards from the commits.
- #104 and #125 did not close by 27 Nov, and #104's halt time on the arm
  was not recorded.
- The Jetson's Wi-Fi power saving made the supervisor read a lost link
  (#147), found only on 20 Nov.

### Actions

- Book the arm in slots through the Scrum Master, from early morning to late
  evening (sprint 4 planning).
- The Scrum Master writes the standup file the same day, even when someone is
  absent.
- An issue that needs the arm records its evidence (numbers or a rosbag) in
  the same session, before the issue is closed.

## Sprint 4 goals

Planned on 30 Nov: `07_presentations/sprint_04/planning`. M1 is delivered:
every deliverable has measured evidence on the real arm (#44, #52, #53, #54,
#127), on 11 Dec.
