## How to run
- You will need 5 terminals inside the dev container
- Enter the docker container `docker exec -it <container_name> bash`
- `make build` and `source install/setup.bash`
- Source every terminal
- Set `export ROS_DOMAIN_ID=<number>` in every terminal, never 17 (the default of `make shell` and
  the real arm's domain): on 17 a goal for Gazebo also reaches the arm. Gazebo refuses to start
  on 17.
- If RViz fails to open (it crashes with exit code -6), fix the display:
```
- Host machine:
    xhost +local:docker

- on container:
    echo $DISPLAY

- if empty. Check $DISPLAY on host (usually :0 or :1)
- export that in the container `export DISPLAY=:1`
```

## Heartbeat Table
```
0 IDLE
1 INACTIVE
2 MOVING
3 STOPPED
4 ERROR
```

## Goal modes
The `GoToPose` action has a `mode` field:
```
0 MODE_POSE       Move to a single pose (target_pose). Default if mode is not set.
1 MODE_CARTESIAN  Follow a straight-line path through the waypoints (cartesian_path).
```
- Goals (both modes) place the `tcp` frame, the point between the fingertips: position and orientation. Its z axis is the approach direction. Details in the positronic_description README.
- `target_pose` needs `header.frame_id: g_base`.
- `cartesian_path` waypoints have no header: they are always in `g_base`.
- A Cartesian path starts from where the arm is **now**. The examples below assume the arm is at pose A (run Case 1 first).
- If less than 99.9% of the path can be planned, nothing is executed and planning fails (code 1).
- The example poses below were first written for `joint6_flange`. They were moved to `tcp` with the same orientation, using the offset of `mycobot_280_jn_gripper.urdf` (`0 0.008 0.104` m from the flange). With `mycobot_280_jn_gripper_camera.urdf` (real, Gazebo and mirror launches) `tcp` is at `0 -0.008 0.1205` m, so the arm does not end in the same configurations as before: the flange stops about 16 mm further back along the approach axis and 16 mm along its y.

## Planning scene
Before every goal the node asks `move_group` for the ids of its world objects (`/get_planning_scene`, at most 100 ms). The goal is rejected, with the missing ids in the log, unless every id of the `required_scene_objects` parameter is there. `mission.launch.py` sets it to the objects of `positronic_moveit_config/config/planning_scene.yaml` (`bench`, the four walls, `roof`); an empty list makes `configure` fail. Without the scene MoveIt would plan through the bench and the walls (#205).

## Jetson link warning
While active, the node subscribes to `/joint_states` and checks once a second when the last one arrived (#311); the subscription costs one more copy from the Jetson, 30 packets/s and 16.6 KB/s measured on the Wi-Fi. A check that finds none for longer than `joint_states_warn_s` (default 1.0 s) logs `No /joint_states for X s: the Jetson, the Wi-Fi or the driver stopped (see the Jetson's log)`, so the first one comes up to `joint_states_warn_s` + 1 s after the last message, and again on every check until they come back; then it logs `/joint_states arriving again` once. The time counts from `activate`, so a Jetson that never published is reported too. Besides the Jetson and the Wi-Fi, it fires when the driver returns ERROR (overheat cut, supervisor lost, refused command): the controller_manager then deactivates `joint_state_broadcaster` too, and the Jetson's log has the cause. A dead serial link does not stop `/joint_states`, which keeps the last pose; only the driver shows it: `driver/pose_age_s` grows and, while active, `driver/fault_code` is 1 on `/dynamic_joint_states` with the reason on `/diagnostics`. It only writes to the log: the mission state, the heartbeat and the arm stay as they are, and the Jetson's own watchdogs halt the arm (ADR 0006). `configure` fails unless `joint_states_warn_s` is finite, above 0 and at most 10 (a value in milliseconds is refused).

## RViz Visualization
- The grey color is the current state of the arm, read from /joint_states. Always matches gazebo.
- The orange robot is the goal state of RViz own planning panel. We don't use that for the mission node, we talk to move_group directly.
- To hide it: Displays-> MotionPlanning -> Planning Request -> uncheck Query Goal State.
- To hide the TF Arrows: Displays -> uncheck TF.

### Terminal 1
- Starts gazebo + rviz + moveit
  `ros2 launch positronic_moveit_config gazebo_moveit.launch.py`

### Terminal 2
- Starts the mission_node from the launch script
`ros2 launch positronic_bringup mission.launch.py use_sim_time:=true`

### Terminal 3
- Activate the mission node
`ros2 lifecycle set /mission_node configure`
`ros2 lifecycle set /mission_node activate`

- Set it to listen to the heartbeat topic
`ros2 topic echo /mission/heartbeat --qos-reliability best_effort --field state`

### Terminal 4
- This is used to send pose and Cartesian path goals to the mission_node
- Below are some examples of goals and their expected results
- The expected codes are shown in this terminal after the action ended

---

## Pose goals (mode 0)

#### Case 1. Send a goal to pose A and shows the feedback.
##### Expected code 0 and success true.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.2477, y: 0.0120, z: 0.3367},
orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}}}"
```
#### Case 2. Goal to pose B. Midway, run the cancel command from terminal 5.
##### Expected result CANCELED, code 3.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.1639, y: 0.1860, z: 0.3367},
orientation: {x: -0.67115, y: 0.46950, z: 0.21012, w: 0.53383}}}}"
```

#### Reset the Arm, because it stays in STOPPED State.
```
ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"
```

#### Case 3. Goal to pose C. From terminal 5 send a stop signal midway.
##### Expected result ABORTED, code 4.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.1811, y: -0.1692, z: 0.3367},
orientation: {x: -0.13080, y: 0.80856, z: -0.23656, w: 0.52265}}}}"
```

#### Stop command. Terminal 5
```
ros2 service call /mission/stop positronic_interfaces/srv/StateTrigger "{}"
```

#### Reset the Arm, because it stays in STOPPED State.
```
ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"
```

#### Case 4. Goal to pose B on terminal 4, right after, goal to pose A on terminal 5.
```
Case 2 command. Terminal 4

then

Case 1 command. Terminal 5
```
##### Second goal REJECTED

#### Case 5. Goal to pose A with a modified z value (1.0 meter). Out of reach. Planning fails.
##### Expected code 1. Arm stays still and in IDLE State. No reset needed.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.2477, y: 0.0120, z: 1.0},
orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}}}"
```

#### Case 6. Disable the node and send a goal to pose A. Needs to be Rejected. Activate the node after.
##### Heartbeat Stops while Inactive.
```
ros2 lifecycle set /mission_node deactivate

ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.2477, y: 0.0120, z: 0.3367},
orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}}}"

ros2 lifecycle set /mission_node activate
```

---

## Cartesian goals (mode 1)
Run Case 1 first, so the arm starts at pose A. If a valid path returns code 1, the steps are
too big for the current position: make them smaller.

#### Case 7. Short straight line from pose A, 2 cm back along x. Same orientation.
##### Expected code 0 and success true. Arm ends in IDLE State.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 1, cartesian_path: [
{position: {x: 0.2377, y: 0.0120, z: 0.3367},
 orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}},
{position: {x: 0.2277, y: 0.0120, z: 0.3367},
 orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}]}"
```

#### Case 8. Path that ends out of reach (z = 1.0 meter).
##### Expected code 1. Nothing is executed, arm stays in IDLE State. No reset needed.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 1, cartesian_path: [
{position: {x: 0.2277, y: 0.0120, z: 0.3367},
 orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}},
{position: {x: 0.2277, y: 0.0120, z: 1.0},
 orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}]}"
```

#### Case 9. Empty path.
##### Goal REJECTED. Arm doesn't move and stays in IDLE State.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 1, cartesian_path: []}"
```

#### Case 10. Invalid mode.
##### Goal REJECTED. Arm doesn't move and stays in IDLE State.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 99}"
```

#### Case 11. Longer path (10 cm down along z). From terminal 5 send a stop signal midway.
##### Expected result ABORTED, code 4. Same as Case 3. Reset needed after.
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 1, cartesian_path: [
{position: {x: 0.2277, y: 0.0120, z: 0.2867},
 orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}},
{position: {x: 0.2277, y: 0.0120, z: 0.2367},
 orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}]}"
```
- Cancel works the same way: run the cancel command instead of stop. Expected result CANCELED, code 3.

#### Reset the Arm, because it stays in STOPPED State.
```
ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"
```

### Terminal 5
- It's the control terminal
- Cancel, Emergency stop, Reset the node

- This sends a signal to the cancel service
`ros2 service call /mission/go_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"`

- This sends a signal to the emergency stop service
`ros2 service call /mission/stop positronic_interfaces/srv/StateTrigger "{}"`

- This resets the node to IDLE state after an ERROR or STOPPED. Refused until the stopped
  goal's thread has ended, just after its result: try again
`ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}"`

- If move_group has not ended a stopped goal 5 s after the stop, every later goal fails. On the
  arm, halt with `/safety_supervisor/stop` first (a goal move_group still holds can run once it
  frees up). Then restart move_group, then the mission node process (cleanup and configure
  do not clear this).

---

## Extra Cartesian Goals
- Two small examples to make it clear the difference between a goal and a path.
- In both examples, Step 1 moves the arm to the start of the path.
- Then you execute a path, which is composed of multiple poses.
- The arm draws a square or circle, while keeping the Cartesian constraints.
- Both cases are tested in sim, expected code 0 and leave the arm in IDLE state.
- The gripper keeps its orientation and moves in straight lines between points.

### Square
- The square is drawn with the gripper pointing forwards.
- Step 1. Setup
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.264, y: -0.022, z: 0.22},
orientation: {x: 0.0, y: 0.70711, z: 0.0, w: 0.70711}}}}"
```

- Step 2. Cartesian Square
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 1, cartesian_path: [
{position: {x: 0.264, y: 0.038, z: 0.22}, orientation: {x: 0.0, y: 0.70711, z: 0.0, w: 0.70711}},
{position: {x: 0.264, y: 0.038, z: 0.28}, orientation: {x: 0.0, y: 0.70711, z: 0.0, w: 0.70711}},
{position: {x: 0.264, y: -0.022, z: 0.28}, orientation: {x: 0.0, y: 0.70711, z: 0.0, w: 0.70711}},
{position: {x: 0.264, y: -0.022, z: 0.22}, orientation: {x: 0.0, y: 0.70711, z: 0.0, w: 0.70711}}]}"
```

### Circle
- The circle is drawn with the gripper pointing downwards.
- Step 1. Setup
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {
position: {x: 0.23, y: -0.008, z: 0.046},
orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}"
```

- Step 2. Cartesian Circle
```
ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose \
"{mode: 1, cartesian_path: [
{position: {x: 0.2246, y: 0.012, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.21, y: 0.0266, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.19, y: 0.032, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.17, y: 0.0266, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.1554, y: 0.012, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.15, y: -0.008, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.1554, y: -0.028, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.17, y: -0.0426, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.19, y: -0.048, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.21, y: -0.0426, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.2246, y: -0.028, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}},
{position: {x: 0.23, y: -0.008, z: 0.046}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}]}"
```
