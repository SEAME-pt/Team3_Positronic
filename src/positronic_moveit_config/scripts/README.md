<a id="top"></a>
<p align="right">
  <img src="../../../docs/assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# Source — positronic_moveit_config — scripts

<!-- nav:auto -->
<p align="left">
  <a href="../../../README.md"><b>Home</b></a> &nbsp;|&nbsp;
  <a href="../launch/README.md"><b>&#8592; Back</b></a> &nbsp;|&nbsp;
  <a href="../test/README.md"><b>Forward &#8594;</b></a>
</p>

Three helpers: one teaches MoveIt the workcell that the robot is bolted into, the other sends the mission node a point typed in the terminal, and the third runs the sim-to-real goals of #53 through MoveIt with Pilz PTP.

## Files in this folder

| File | What it is | What it is for |
| :--- | :--- | :--- |
| `go_to_point.py` | Terminal jog tool for the mission node (#207) | Goes to a jog zero, then asks for x y z in centimetres from it, refuses a point not strictly inside the work box, and sends each one to `/mission/go_to_pose` with one fixed orientation, by a straight line (mode 1) or free planning (mode 0). Prints each result code. Ctrl-C during a move cancels it; on quit the arm goes to all joints at 0. See [go_to_point.py](#go_to_pointpy) below. |
| `planning_scene.py` | `planning_scene_loader` node, run once per launch | Reads `config/planning_scene.yaml` and sends the bench, four walls and roof to `/apply_planning_scene` as a diff. It retries until the service is available, accepts `scene_file`, `remove` and `timeout_sec` parameters, and exits after reporting success or failure. With `remove:=true` it deletes the same objects. |
| `send_goals.py` | Sim-to-real goal sender with Pilz PTP (#53) | Reads `goals.yaml` (pose goals of `tcp` in `g_base`). `--solve-ik` prints the IK joints of every goal; `--plan-only` plans home → goal → home, checks each plan and prints a digest, without moving; `--goal NAME --platform arm\|gazebo` **moves the arm**: home, the goal from exactly home, back home, each plan checked (10° inside the limits, ≤ 15°/s) before it runs; only with every servo under 55 °C. A goal with a `start` runs from that pose instead of home (#261). Talks to `move_group` directly and is not a lifecycle node: it is a test tool like #37's `run_trajectory.py`. |

The launch file starts it automatically with `planning_scene:=true`. The same YAML drives the collision checks in the guard, so a goal refused in RViz is also refused on hardware.

Run it through ros2:

```bash
source install/setup.bash
ros2 run positronic_moveit_config planning_scene.py --ros-args -p remove:=true
```

## go_to_point.py

> **Safety: this moves the arm**, on start and on quit too. Bench clear and the e-stop in reach
> before every run on the real arm. The speed is the one the mission node and the MoveIt config
> set (`joint_limits.yaml`); the script does not change it.

A jog tool: it stays open, moves to one point at a time, and waits for each move to end before it
asks for the next. It needs the mission chain up and the mission node active (see
`positronic_mission/README.md`).

```bash
source install/setup.bash
ros2 run positronic_moveit_config go_to_point.py
```

1. **Start:** the arm goes to the **jog zero**, x 0.264, y -0.022, z 0.22 m in `g_base` (`ZERO` in
   the script, the `NEAR_POSE` of `test/test_mission_chain.py`). If it does not get there, the
   script ends without moving the arm again.
2. **Jog:** type `x y z` in **centimetres from the jog zero**, whole numbers or decimals, spaces or
   commas between them. `0 0 0` goes back to the jog zero. An empty line asks again.
3. **Quit:** `q` (or `quit`, `exit`, or Ctrl-D) sends the arm to **all joints at 0**, so it is not
   left leaning, then the script ends. **Ctrl-C at the prompt** is an abort: it leaves the arm
   where it is and exits without moving.

Example session:

```
x y z cm from zero [straight line] (q quits): 2 4 5      # 2 cm in x, 4 cm in y, 5 cm up
x y z cm from zero [straight line] (q quits): 0 0 0      # back to the jog zero
x y z cm from zero [straight line] (q quits): line off   # switch to free planning
x y z cm from zero [free planning] (q quits): -1.5, 0, 2.25
x y z cm from zero [free planning] (q quits): q          # to all joints at 0, then exit
```

## send_goals.py

> **Safety: `--goal` moves the arm**, three times per run: to home (or the goal's `start`), to
> the goal and back. A goal with a `start` ends there, holding the load: send the arm to rest
> before it heats.
> On the real arm, follow the safety protocol of
> [`jtc_on_the_arm`](../../../docs/03_verification/jtc_on_the_arm/README.md) first: two people,
> one with a hand on the power plug for the whole session, bench clear, and the 5 deg test move
> (`run_trajectory.py --first-move`) as the first goal of the session. `--solve-ik` and
> `--plan-only` never move the arm.
>
> Every plan is checked before it runs: every point at least 10° inside the URDF limits (a joint
> that starts closer, as J3 at the rest pose, may only move away from its limit or stay), no joint
> faster than 15°/s, no NaN or infinite value, and the plan ends on the goal. A refused plan
> sends nothing. The speed is set by the script: velocity and acceleration scaling 1.0. Pilz PTP
> moves every joint at the lowest `max_velocity` of `joint_limits.yaml`: 0.26 rad/s = 14.9°/s,
> joints 4 and 5 since #261. Ctrl-C during a move cancels it; Ctrl-C between moves sends nothing
> more.
>
> Before moving, it reads the servo temperatures on `/diagnostics` for up to 5 s and sends
> nothing if one is at 55 °C or more: the thermal park moves the arm at 65 °C, and a measured
> move must not run into it. With `--platform arm` it also sends nothing when no reading comes
> or an arm servo has none. `--platform gazebo` is refused on domain 17, the arm's (exit code
> 2). Let the arm cool and run again.

Runs the sim-to-real goals of #53 through MoveIt with the Pilz PTP planner. The same start and
goal always give the same plan, so every run, in Gazebo or on the arm, gets the same commanded
route. It talks to `move_group` directly and is not a lifecycle node: like #37's
`run_trajectory.py`, it is a test tool that runs only during a sim-to-real session.

It needs `move_group` and `planning_scene.py` running, with Gazebo or the driver, on the same
`ROS_DOMAIN_ID`. Without the #42 scene objects it refuses to move.

```bash
source install/setup.bash
GOALS=docs/03_verification/sim_to_real/tools/goals.yaml
ros2 run positronic_moveit_config send_goals.py --goals $GOALS --solve-ik         # IK joints, no motion
ros2 run positronic_moveit_config send_goals.py --goals $GOALS --plan-only        # plan + digest, no motion
ros2 run positronic_moveit_config send_goals.py --goals $GOALS --goal G1 --platform arm   # MOVES THE ARM
```

1. **`--solve-ik`:** asks `/compute_ik` once per goal, from the goal's `seed`, and prints its
   `ik_joints` to paste into `goals.yaml` after checking them. It warns when a joint travels
   more than 120° and when J5 does not move in any goal.
2. **`--plan-only`:** plans home → goal → home for every goal and prints a digest of each plan.
   Two runs with the same digests show the route repeats.
3. **`--goal NAME --platform arm|gazebo`:** current pose → home, home → goal starting from exactly
   home, a 2 s hold, goal → home. A goal without `ik_joints` is refused.

A goal can have a `start` (six joints in rad, checked 10° inside the limits like `ik_joints`).
Its run is current pose → start, a 2 s hold, start → goal, a 2 s hold, goal → start, each move
planned from where the arm is: with a load a joint settles past `move_group`'s 0.04 rad (2.3°)
start tolerance, up to 3.5° on J2 (`docs/03_verification/j5_under_load`). `--plan-only` plans
from exactly the start, and the travel report counts from it. The run ends with a line saying the
arm may be in a loaded pose, also after a failure or Ctrl-C. The Pilz moves of #261 use it
([`joint_goals.yaml`](../../../docs/03_verification/j5_under_load/joint_goals.yaml)).

Exit code 0 when everything succeeded, 1 when something failed, 2 for bad input.

### Straight line or free planning

Each jog point is sent one of two ways, shown in the prompt:

- **Straight line (the default, `GoToPose` mode 1):** MoveIt moves the tip in a straight line from
  where it is now to the point. Lateral moves and descents go direct and predictable. If the whole
  line cannot be planned (out of reach part way, or a collision), nothing runs and the result is
  `REJECTED`.
- **Free planning (`GoToPose` mode 0):** only the end point is fixed; the planner (RRTConnect) is
  free to take any collision-free path, so it may swing wide to reach the same point. Use it when a
  straight line is refused but the point is reachable by going around.

Switch with `line off` (free planning) and `line on` (straight line); a bare `line` prints the
current mode. The two moves the script makes on its own — going to the jog zero on start and to the
joint-zero pose on quit — are **always free planning**, because a straight line from a folded start
is rarely feasible.

### Which point is placed, with which orientation

- **The point typed is where MoveIt puts `tcp`**, between the fingertips, the tip of the `arm`
  group in `config/positronic.srdf` (`TIP_LINK` in the script). The rest of the gripper is
  behind it, so a point near a face can be accepted here and still be refused by MoveIt
  (`REJECTED`).
- **Every goal has the same orientation**: quaternion (x, y, z, w) = (0, 0.70711, 0,
  0.70711) in `g_base`, a rotation of 90 deg about y (`ORIENTATION` in the script). In straight-line
  mode the orientation is held along the path too.

### Back to joint zero on quit

The mission takes poses, not joint angles. So on quit the script asks MoveIt's `/compute_fk`
where `TIP_LINK` is with the six arm joints at 0 (in the model `move_group` has loaded) and sends
that pose, with its own orientation, as a normal goal. MoveIt's IK may reach that pose with other
angles: check the joints in RViz. When the mission takes joint goals, this becomes one.

### The work box

A point is sent only if it is strictly inside the box: past the inner faces of the four walls,
above the top of the bench and below the underside of the roof. The script computes these faces
from the sizes and poses in `config/planning_scene.yaml` each time it starts, so moving a wall
there moves the limit too. Today, in centimetres from the jog zero (the script prints this on
start):

| Axis | Accepted (faces excluded) |
| :--- | :--- |
| x | -58.4 < x < 5.6 cm |
| y | -29.8 < y < 34.2 cm |
| z | -22.5 < z < 38 cm |

A point on a face, NaN, an infinite value, or text that is not three numbers is refused and no
goal is sent. The box is larger than the arm's ~0.28 m reach: a point inside it can still be out
of reach, and then MoveIt cannot plan it (`REJECTED`, the arm does not move). So widening the box
only helps near its faces; a `REJECTED` well inside it is reach or orientation, not the box.

### Testing with a different box

The box is a software fence, not the real bench, and the committed yaml is sized to the Gazebo
workcell. To try a wider box **for yourself**, without changing the repo's yaml (that is a team
decision, not part of this script), copy `config/planning_scene.yaml`, widen the walls in the
copy, and point both the pre-check and MoveIt at it:

```bash
# the script's pre-check:
ros2 run positronic_moveit_config go_to_point.py --ros-args -p scene_file:=/ws/my_scene.yaml
# MoveIt's own collision check (overwrites the live scene; run while move_group is up):
ros2 run positronic_moveit_config planning_scene.py --ros-args -p scene_file:=/ws/my_scene.yaml
```

Point **both** at the same file: the script only refuses before sending, MoveIt refuses the plan.
With the default (no `scene_file`), both read the installed `config/planning_scene.yaml`.

### What it prints

| Output | Meaning |
| :--- | :--- |
| `Refused, no goal sent: ...` | The point is not inside the box, or is not three numbers. Nothing was sent; it asks again. |
| `No action server on /mission/go_to_pose ...` | The mission node is not running (or not reachable on this `ROS_DOMAIN_ID`). Nothing was sent. |
| `Goal not accepted by the mission ...` | The mission refused the goal at acceptance: node not active, invalid goal, or arm busy. The mission node's log says which. The arm did not move. This is not the result code `REJECTED`. |
| `Result: OK (0)` | Planned and executed. |
| `Result: REJECTED (1)` | Accepted, but MoveIt could not plan it. The arm did not move. |
| `Result: ERROR (2)` | Execution failed; the mission node goes to ERROR. |
| `Result: CANCELED (3)` | Canceled, by Ctrl-C here or by another client. Needs a reset (below). |
| `Result: STOPPED (4)` | Interrupted by `/mission/stop`, the e-stop or a deactivation. |
| `Not going to joint zero, ...` | `/compute_fk` did not answer: the arm stays where it is. |

After `CANCELED`, `STOPPED` or `ERROR` the mission refuses new goals until `/mission/reset`: the
script says so, and the jog goes on once it is reset. The result is the code alone:
`GoToPose.Result` has no reason field yet. When the mission adds one (named `reason`), the script
prints it after the code.

**Ctrl-C during a move** sends a cancel to the mission, waits for the result (`CANCELED`), and the
prompt comes back, so the arm does not finish a move nobody is watching. The cancel leaves the
mission in STOPPED, so run `/mission/reset` before the next point. If the cancel gets no answer in
5 s, the script says so: stop the arm with `/mission/stop` or the e-stop.

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
