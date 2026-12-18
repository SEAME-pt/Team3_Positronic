<a id="top"></a>
<p align="right">
  <img src="../../../docs/assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# Source — positronic_moveit_config — launch

<!-- nav:auto -->
<p align="left">
  <a href="../../../README.md"><b>Home</b></a> &nbsp;|&nbsp;
  <a href="../config/README.md"><b>&#8592; Back</b></a> &nbsp;|&nbsp;
  <a href="../scripts/README.md"><b>Forward &#8594;</b></a>
</p>

Two entry points: one starts the arm in Gazebo with MoveIt on top, the other attaches MoveIt to an arm that is already running.

## Files in this folder

| File | What it starts |
| :--- | :--- |
| `gazebo_moveit.launch.py` | Includes `positronic_bringup/gazebo.launch.py` (Gazebo, `robot_state_publisher`, the `/clock` bridge and the controllers), then `move_group.launch.py` on the simulation clock. |
| `move_group.launch.py` | Builds the MoveIt configuration with `MoveItConfigsBuilder` from `positronic_description/urdf/positronic_gazebo.urdf.xacro` and the files in `config/` (SRDF, kinematics, joint limits, controllers, OMPL). Starts `move_group`, the planning-scene loader (`planning_scene.py`) and RViz2. |

`move_group.launch.py` assumes `robot_state_publisher` and a controller manager with `arm_controller` are already up. It does not start Gazebo, the arm driver or the controllers itself.

The planning-scene loader runs once, when `move_group.launch.py` starts. The mission node asks `move_group` for its world objects before every goal and refuses the goal unless all the objects of `config/planning_scene.yaml` are there (#205). So:

- With `planning_scene:=false` the loader doesn't run and the mission refuses every goal.
- If `move_group` restarts, its scene comes back empty and the mission refuses goals until the scene is loaded again: `ros2 run positronic_moveit_config planning_scene.py`.

## Usage

```bash
ros2 launch positronic_moveit_config gazebo_moveit.launch.py
ros2 launch positronic_moveit_config move_group.launch.py
```

## On the Jetson

`move_group` can also run on the Jetson, next to the driver (ADR 0011, #316). The Jetson image has
`move_group` with OMPL and Pilz but no RViz, so start it with `rviz:=false`. Run it on one machine
only: two `move_group` on the same `ROS_DOMAIN_ID` answer the same actions.

From your machine, after `make nano-build`. Terminal 1, the driver (the fake backend here):

```bash
make nano-shell
ros2 launch positronic_bringup supervised.launch.py backend:=fake
```

Terminal 2, inside the same container (`make nano-shell` names it `positronic-arm`):

```bash
ssh -t nano docker exec -it positronic-arm bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
ros2 launch positronic_moveit_config move_group.launch.py rviz:=false
```

The log must show both pipelines loaded (OMPL and `pilz_industrial_motion_planner`) and end with
`You can start planning now!`.

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
