<a id="top"></a>
<p align="right">
  <img src="../../../docs/assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# Source — positronic_moveit_config — config

<!-- nav:auto -->
<p align="left">
  <a href="../../../README.md"><b>Home</b></a> &nbsp;|&nbsp;
  <a href="../README.md"><b>&#8592; Back</b></a> &nbsp;|&nbsp;
  <a href="../launch/README.md"><b>Forward &#8594;</b></a>
</p>

Everything `move_group.launch.py` loads into MoveIt for the myCobot 280 JN. The robot description itself comes from `positronic_description/urdf/positronic_gazebo.urdf.xacro`.

## Files

| File | What it is | What it is for |
| :--- | :--- | :--- |
| `positronic.srdf` | Semantic robot description | Defines the `arm` chain from `g_base` to `tcp` (the point between the fingertips, so pose goals place the grasp point), the `gripper` group with its mimic joints, the `gripper_ee` end effector attached at `tcp`, the `home`/`ready`/`rest`/`open`/`closed` states and the collision-disable pairs. |
| `kinematics.yaml` | Inverse kinematics | Configures the KDL plugin for `arm` with a 0.005 search resolution, 0.05 s timeout and three attempts. |
| `joint_limits.yaml` | Planning limits | Caps each arm joint at its own speed, measured with a load (#261): joints 1 and 6 at 0.436 rad/s (25°/s), 2 and 3 at 0.349 (20°/s), 4 and 5 at 0.26 (15°/s), all at 2.0 rad/s², with velocity and acceleration scaling 1.0 (#232). The gripper joints get limits too (1.0 rad/s, 2.0 rad/s²) so time parameterisation can run. |
| `ompl_planning.yaml` | OMPL pipeline | RRTConnect as the default planner and RRTstar as the alternative for `arm`, with time-optimal parameterisation on the result. |
| `moveit_controllers.yaml` | Controller mapping | Maps `arm_controller` to `FollowJointTrajectory` and `gripper_action_controller` to a `GripperCommand` action. |
| `moveit.rviz` | RViz2 layout | Opens the grid, the robot model, the TF frames and the MotionPlanning panel. |
| `planning_scene.yaml` | Workcell obstacles | Defines the bench, four walls and roof in `g_base`, matching `positronic_bringup/worlds/workcell.sdf`. Loaded by `scripts/planning_scene.py`. |
| `pilz_cartesian_limits.yaml` | Pilz pipeline | Pilz limits to determine how fast the gripper can move. Only LIN and CIRC uses them, PTP ignores them. |
| `pilz_industrial_motion_planner_planning.yaml` | Pilz pipeline | Copy of the default file given by the ros2 directory. Determines how pilz planning works. |



<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
