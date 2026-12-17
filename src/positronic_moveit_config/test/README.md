<a id="top"></a>
<p align="right">
  <img src="../../../docs/assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# Source — positronic_moveit_config — test

<!-- nav:auto -->
<p align="left">
  <a href="../../../README.md"><b>Home</b></a> &nbsp;|&nbsp;
  <a href="../scripts/README.md"><b>&#8592; Back</b></a> &nbsp;|&nbsp;
  <a href="../../positronic_multiagent/README.md"><b>Forward &#8594;</b></a>
</p>

The pytest suite for the planning-scene loader and the `go_to_point.py` jog tool, and the send_goals.py goal sender, a check of `positronic_bringup`'s `mission.launch.py`, checks of `laptop.launch.py` and launch tests on the mission chain and on a run of #304. It runs without a robot. Every file but `test_mission_chain.py` and `test_laptop_chain.py` runs without `move_group`; the integration check that a goal inside the bench is refused is a manual procedure.

## Files

| File | What it is | What it is for |
| :--- | :--- | :--- |
| `test_planning_scene.py` | pytest checks for `scripts/planning_scene.py` | Loads the shipped YAML, verifies that every entry becomes a valid `CollisionObject` with one box primitive and one pose in `g_base`, checks the bench top at z = 0, the work-box inner faces just beyond the 0.28 m reach, the roof, and that `remove=true` switches every operation to `REMOVE`. |
| `test_planning_scene_node.py` | pytest checks of the loader node against a fake `move_group` service | Runs the loader as in `main()` against a fake `/apply_planning_scene` in its own rclpy context, with a service name unique to the process. |
| `test_go_to_point.py` | pytest checks of the `scripts/go_to_point.py` jog tool, against a fake `/mission/go_to_pose` and a fake `/compute_fk` | The work box computed from the YAML (and moving with it), the input in cm from the jog zero (faces, NaN, ±inf, text), both goal kinds (free-planning mode 0 and straight-line mode 1) and the `line on`/`line off` toggle. Against the fakes, with the prompt fed from a list: a session goes to the zero, sends one goal per point, none for a refused one, and ends at the joint-zero pose; no server, a goal not accepted, STOPPED and a missing `/compute_fk` each print their own message; SIGINT during a goal sends the cancel and the prompt comes back (#207). |
| `test_mission_launch.py` | pytest check of positronic_bringup's `mission.launch.py` | Builds the mission node (nothing launched) and checks it gets `robot_description_planning` from `joint_limits.yaml`: every value, velocity and acceleration scaling 1.0, and the limits of the six arm joints measured with a load (#232, per joint since #261). Here, not in bringup, because this package already depends on bringup. |
| `test_mission_chain.py` | launch test of the mission chain on a fake driver | Launches the driver with backend:=fake, move_group without RViz, and the mission node, then configures and activates the node. One GoToPose goal ends OK, and a stop mid-motion ends STOPPED with the arm still (#104). |
| `test_laptop_launch.py` | pytest checks of `launch/laptop.launch.py`, nothing launched | Its arguments and defaults, the two includes and the four nodes they start, mission_node a lifecycle node, the configure at start and the activate only after mission_node's own configure (not another node's, not a later deactivate). |
| `test_laptop_chain.py` | launch test of a run on the real arm, on a fake driver (#304) | Launches `supervised.launch.py` with backend:=fake and `laptop.launch.py` without RViz: mission_node comes up active and the supervisor inactive; activate (`make activate`), stop (`make stop`: reason and hardware stop in the status, supervisor inactive again), activate again. |
| `test_send_goals.py` | pytest checks of the `scripts/send_goals.py` Pilz PTP goal sender (#53), against a fake `move_group` | `goals.yaml` (frame, link, shapes, NaN, ±inf, a non-unit quaternion), the URDF limits, the plan check (10° margin and 15°/s exactly at and just past the limit, NaN, ±inf, an empty plan, wrong joints, times, end point), the Pilz PTP and IK requests, the travel report and the digest. Against the fake: a run plans current → home, home → goal, goal → home and runs the three plans; a plan too fast, a failed execution and a missing scene object stop it; `--plan-only` and `--solve-ik` never execute; no `move_group` has its own message; SIGINT during a move sends the cancel, and the move is called canceled only when move_group accepted the cancel and the result says so (a refused cancel, a move that ends another way and no result in time each point to the e-stop); a Ctrl-C outside a move does not claim that nothing runs. A goal's `start` (#261): bad values, at the 10° margin and just past it, the travel from it, a run and `--plan-only` from it, and the line that says the arm may be in a loaded pose, also after a failed move. `--platform`: required to move; on the arm a servo at 54 °C runs, exactly 55 °C, no reading on `/diagnostics` or one servo without a temperature sends nothing; Gazebo runs without a reading, not with a hot one, and is refused on domain 17. |


Run it through colcon:

```bash
colcon test --packages-select positronic_moveit_config
colcon test-result --verbose
colcon test-result --all --verbose
```

### Run notice

`test_mission_chain.py` takes around 45 s. Through colcon it and `test_laptop_chain.py` run domain-isolated (`ament_add_ros_isolated_pytest_test`), so they cannot reach the Jetson or a teammate's nodes. Run by hand, outside colcon, they are not: set a free `ROS_DOMAIN_ID` first.

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
