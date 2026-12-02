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
| `go_to_point.py` | Terminal jog tool for the mission node (#207) | Goes to a jog zero, then asks for x y z in centimetres from it, refuses a point not strictly inside the work box, and sends each one to `/mission/go_to_pose` as a mode 0 `GoToPose` goal with one fixed orientation. Prints each result code. Ctrl-C during a move cancels it; on quit the arm goes to all joints at 0. See [go_to_point.py](#go_to_pointpy) below. |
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

1. **Start:** the arm goes to the **jog zero**, x 0.16, y -0.03, z 0.22 m in `g_base` (`ZERO` in
   the script, the `NEAR_POSE` of `test/test_mission_chain.py`). If it does not get there, the
   script ends without moving the arm again.
2. **Jog:** type `x y z` in **centimetres from the jog zero**, whole numbers or decimals, spaces or
   commas between them. `0 0 0` goes back to the jog zero. An empty line asks again.
3. **Quit:** `q` (or `quit`, `exit`, Ctrl-D, or Ctrl-C at the prompt). The arm goes to **all joints
   at 0**, so it is not left leaning, then the script ends.

Example session:

```
x y z in cm from zero (q quits): 2 4 5        # 2 cm in x, 4 cm in y, 5 cm up
x y z in cm from zero (q quits): 0 0 0        # back to the jog zero
x y z in cm from zero (q quits): -1.5, 0, 2.25
x y z in cm from zero (q quits): q            # to all joints at 0, then exit
```

### Which point is placed, with which orientation

- **The point typed is where MoveIt puts the origin of `joint6_flange`**, the tip of the `arm`
  group in `config/positronic.srdf` (`TIP_LINK` in the script). <Once the TCP issue (#200) is
  merged the tip is `tcp`, between the fingertips: change `TIP_LINK` and this line then.> The
  fingers reach past the flange, so a point near a face can be accepted here and still be
  refused by MoveIt (`REJECTED`).
- **Every jog goal has the same orientation**: quaternion (x, y, z, w) = (0, 0.70711, 0,
  0.70711) in `g_base`, a rotation of 90 deg about y (`ORIENTATION` in the script).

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
| x | -48 < x < 16 cm |
| y | -29 < y < 35 cm |
| z | -22.5 < z < 38 cm |

A point on a face, NaN, an infinite value, or text that is not three numbers is refused and no
goal is sent. The box is larger than the arm's ~0.28 m reach: a point inside it can still be out
of reach, and then MoveIt cannot plan it (`REJECTED`, the arm does not move).

### What it prints

| Output | Meaning |
| :--- | :--- |
| `Refused, no goal sent: ...` | The point is not inside the box, or is not three numbers. Nothing was sent; it asks again. |
| `No action server on /mission/go_to_pose ...` | The mission node is not running (or not reachable on this `ROS_DOMAIN_ID`). Nothing was sent. |
| `Goal not accepted by the mission ...` | The mission refused the goal at acceptance: node not active, invalid goal, or arm busy. The mission node's log says which. The arm did not move. This is not the result code `REJECTED`. |
| `Result: OK (0)` | Planned and executed. |
| `Result: REJECTED (1)` | Accepted, but MoveIt could not plan it. The arm did not move. |
| `Result: ERROR (2)` | Execution failed; the mission node goes to ERROR. |
| `Result: CANCELED (3)` | Canceled, by Ctrl-C here or by another client. |
| `Result: STOPPED (4)` | Interrupted by `/mission/stop`, the e-stop or a deactivation. |
| `Not going to joint zero, ...` | `/compute_fk` did not answer: the arm stays where it is. |

After `STOPPED` or `ERROR` the mission refuses new goals until `/mission/reset`: the script says
so, and the jog goes on once it is reset. The result is the code alone: `GoToPose.Result` has no
reason field yet. When the mission adds one (named `reason`), the script prints it after the code.

**Ctrl-C during a move** sends a cancel to the mission, waits for the result (`CANCELED`), and the
prompt comes back, so the arm does not finish a move nobody is watching. If the cancel gets no
answer in 5 s, the script says so: stop the arm with `/mission/stop` or the e-stop.

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
