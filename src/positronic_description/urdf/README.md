<a id="top"></a>
<p align="right">
  <img src="../../../docs/assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# positronic_description — urdf

<!-- nav:auto -->
<p align="left">
  <a href="../README.md"><b>Home</b></a> &nbsp;|&nbsp;
  <a href="../launch/README.md"><b>&#8592; Back</b></a> &nbsp;|&nbsp;
  <a href="mycobot_280_jn_sim/README.md"><b>Forward &#8594;</b></a>
</p>

</div>

The arm URDF, its meshes, and the xacro that prepares it for Gazebo.

## What this is

`mycobot_280_jn_sim/` holds the plain URDFs and meshes of the myCobot 280 Jetson Nano, from
Elephant Robotics. `positronic_gazebo.urdf.xacro` includes `mycobot_280_jn.urdf` (arm only) and adds
the `<ros2_control>` tag (6 joints, position command and state) and the `<gazebo>` plugin. The
Gazebo launch in `positronic_bringup` runs it with `controllers_file:=` set to the controllers yaml.

## Files in this folder

| File | What it is |
| :--- | :--- |
| `positronic_gazebo.urdf.xacro` | The xacro entry point for Gazebo and ros2_control. |
| `mycobot_280_jn_sim/` | URDFs, meshes and the generator script. |

## Tool centre point (`tcp`)

Pose goals (MoveIt and the mission's `GoToPose`, both modes) place the `tcp` frame, the point between the fingertip pads, not `joint6_flange`. Only the four gripper URDFs have it.

| | |
|---|---|
| Parent | `gripper_base` |
| Offset (`xyz`) | `0 0.070 -0.008` m (all four) |
| Rotation (`rpy`) | `-1.5708 0 0` (`_gripper`, `_gripper_no_base`); `1.5708 0 3.1416` (`_gripper_camera`, `_gripper_camera_no_base`, gripper mounted turned 180 deg) |
| Relative to `joint6_flange` | `0 0.008 0.104` m without camera; `0 -0.008 0.1205` m with camera (real, Gazebo, mirror). Same axes in all four. |


### Orientation
Goal orientations refer to `tcp`'s axes:
- **z**: approach direction, out of the gripper between the pads
- **x**: `gripper_base`'s x without camera, its −x with camera (gripper mounted turned 180 deg)
- **y**: completes the right-handed frame (`gripper_base`'s −z without camera, its z with camera)

The axes are parallel to `joint6_flange`'s. Example: the gripper pointing straight down at the bench is `tcp` z along `g_base` −z, for instance the quaternion `x=1 y=0 z=0 w=0`.

### How the offset was found
- Estimated in RViz on the gripper mesh. A temporary frame was published from `gripper_base` with `static_transform_publisher` and moved until it sat centred between the pads, seen from two angles.
- Finger opening: closed, `gripper_controller` = −0.74 rad (the SRDF `closed` state). The pads move along an arc, so `tcp` is exact only at this opening. Fully open (`open`, 0.15 rad), the pad centre is at about y = 0.062, 8 mm closer to `gripper_base`.
- **Status: estimate from the mesh, checked on the arm (#200).** Sent to one point straight down and tilted 30°, the point between the pads moved 0.5 to 3.5 mm on the bench, under the 5 mm of the criterion: see [`tcp_on_the_arm`](../../../docs/03_verification/tcp_on_the_arm/README.md). The calliper measurement is left to a later issue. When it's measured, update the value here, in the four URDFs and in `test_robot_description.py`.

## See also

- [docs/00_specs/software/05_robot_description.md](../../../docs/00_specs/software/05_robot_description.md)

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
