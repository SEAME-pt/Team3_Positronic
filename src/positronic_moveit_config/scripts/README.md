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

Two helpers: one teaches MoveIt the workcell that the robot is bolted into, the other sends the mission node a point typed in the terminal.

## Files in this folder

| File | What it is | What it is for |
| :--- | :--- | :--- |
| `go_to_point.py` | Terminal jog tool for the mission node (#207) | Goes to a jog zero, then asks for x y z in centimetres from it, refuses a point not strictly inside the work box, and sends each one to `/mission/go_to_pose` with one fixed orientation, by a straight line (mode 1) or free planning (mode 0). Prints each result code. Ctrl-C during a move cancels it; on quit the arm goes to all joints at 0. See [go_to_point.py](#go_to_pointpy) below. |
| `planning_scene.py` | `planning_scene_loader` node, run once per launch | Reads `config/planning_scene.yaml` and sends the bench, four walls and roof to `/apply_planning_scene` as a diff. It retries until the service is available, accepts `scene_file`, `remove` and `timeout_sec` parameters, and exits after reporting success or failure. With `remove:=true` it deletes the same objects. |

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
