# positronic_bringup

Launch files and the controllers config:

- `launch/gazebo.launch.py`: the arm in Gazebo Harmonic with ros2_control (#26).
- `launch/mirror.launch.py`: the real arm mirrored in RViz on a laptop (#24).
- `launch/driver.launch.py`: the real arm driver on the Jetson (#23).
- `launch/supervised.launch.py`: the driver under the safety supervisor (#45); the Jetson's boot
  service runs it (#304).
- `launch/mission.launch.py`: the mission node on the laptop, unconfigured; `laptop.launch.py` of
  `positronic_moveit_config` includes it and activates it (#304).
- `launch/camera.launch.py`: the real wrist camera on the Jetson, on the Gazebo topics (#138).

Files:

- `positronic_description/urdf/positronic_gazebo.urdf.xacro` (in the description package): includes
  the arm URDF and adds the `ros2_control` tag (6 joints, position command and state) and the
  Gazebo plugin. The Gazebo launch reads it from there.
- `config/ros2_controllers.yaml`: the Gazebo controllers. controller_manager at 30 Hz,
  `joint_state_broadcaster`, `arm_controller` (a `JointTrajectoryController`) with the real
  arm's tolerances, `gripper_action_controller`, and the position gain of `gz_ros_control`
  (#261). The real arm uses `jetson_controllers.yaml`.
- `config/safety_supervisor.yaml`: parameters of the safety supervisor in
  `supervised.launch.py` (#45); what each one does is in the `positronic_safety` README.
- `rviz/mirror.rviz`: RViz config of the mirror launch: grid, robot model, TF, the wrist camera
  image (compressed), fixed frame `world`.
- `scripts/joint_states_delay.py`: prints every second the number of `/joint_states` messages, the
  average and the maximum delay, as laptop time minus the message stamp.
- `scripts/wrist_camera.py`: the camera node of `camera.launch.py`: reads the USB camera with
  OpenCV, turns the frame upright and publishes image, `camera_info` and the jpeg.
- `scripts/thermal_park.py`: parks the arm at its rest pose before the over-temperature cut;
  started by `driver.launch.py` (see Park before the over-temperature cut).
- `config/wrist_camera.yaml`: the camera calibration (`camera_calibration`'s `ost.yaml`), read by
  `camera.launch.py`. Without it `camera_info` carries only the image size.
- `scripts/record_session.py`: records the same topics in every arm session into a bag, with a
  `session.txt` next to it (#128). See [Recording a session](#recording-a-session).

## Arm in Gazebo

In the dev container (`make build`, then `make ROS_DOMAIN_ID=18 shell`, or
`export ROS_DOMAIN_ID=18` in the shell, the editor's terminal too), never on 17: 17 is the real
arm's domain, and Gazebo has the arm's controller manager, `/arm_controller/follow_joint_trajectory`
and `/joint_states`, so a goal for the simulation would also reach the arm. The launch refuses 17.

```bash
source install/setup.bash
ros2 launch positronic_bringup gazebo.launch.py
```

On your machine, with ROS 2 Jazzy, `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control` and
`ros-jazzy-ros2-controllers` installed, build outside the repo: `build/` and `install/` in the repo
belong to the container, and the two do not mix (CMake caches the paths).

```bash
cd <repo root>
colcon build --symlink-install --packages-select positronic_description positronic_bringup \
  --build-base ../Positronic_host/build --install-base ../Positronic_host/install
source ../Positronic_host/install/setup.bash
ros2 launch positronic_bringup gazebo.launch.py
```

Gazebo opens with the arm standing on the bench of `worlds/workcell.sdf`. The launch ends when
you close Gazebo. `world:=<file>` loads another world from `worlds/`. The wrist camera of the URDF is bridged to
`/wrist_camera/image_raw` and `/wrist_camera/camera_info` (`ros2 run rqt_image_view
rqt_image_view` shows it). The five finger joints of the gripper follow `gripper_controller`:
they are listed in `positronic_gazebo.urdf.xacro` with no command interface, which is what makes
`gz_ros2_control` drive them from the URDF mimic tags. In a second terminal, after
`source install/setup.bash`:

```bash
ros2 control list_controllers      # the three must say "active"
```

A 3-point trajectory, 9 s, through the action the MoveIt side will use:

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{trajectory: {
  joint_names: [joint2_to_joint1, joint3_to_joint2, joint4_to_joint3,
  joint5_to_joint4, joint6_to_joint5, joint6output_to_joint6],
  points: [
  {positions: [0.8, -0.6, 0.9, 0.3, 0.5, 0.0], time_from_start: {sec: 3}},
  {positions: [-0.8, 0.4, -0.5, -0.3, -0.5, 1.0], time_from_start: {sec: 6}},
  {positions: [0, 0, 0, 0, 0, 0], time_from_start: {sec: 9}}]}}"
```

It must end with `Goal finished with status: SUCCEEDED`. The real-time factor is in the
bottom right of the Gazebo window, or in the terminal with `gz topic -e -t /stats`. The
launch log is in `~/.ros/log/<date>/launch.log`, one line per process, with time stamps.

## Real arm in RViz

The Jetson driver publishes `/joint_states` (#23); `mirror.launch.py` only draws it on a laptop.
Evidence of the run on the real arm: `docs/03_verification/rviz_mirror/`.

**On the Jetson** (from the laptop, with the `nano` alias of `docs/build.md`):

```bash
make nano-build        # sync this repo to the Jetson and build it there
make nano-shell        # a shell in the container, with /dev/ttyTHS1
```

Inside that shell, with a hand on the arm, because it gives when the servos release:

```bash
python3 -c "from pymycobot import MyCobot280; m = MyCobot280('/dev/ttyTHS1', 1000000); print(m.get_angles()); m.release_all_servos()"
ros2 launch positronic_bringup driver.launch.py
```

The six angles printed, in degrees, are the reference for the radians check. The launch must end
with `Successful 'activate' of hardware` and `Configured and activated joint_state_broadcaster`.
Do it in this order: the driver locks the port, so `pymycobot` cannot read once it runs.

**On the laptop**, same network, native ROS 2 Jazzy, built outside the repo as above:

```bash
export ROS_DOMAIN_ID=17            # the Jetson container uses 17 (Makefile)
ros2 topic hz /joint_states        # 50 Hz expected
ros2 topic echo --once /joint_states   # six URDF names, positions = reference in radians
ros2 launch positronic_bringup mirror.launch.py
```

RViz opens with the model in the pose of the real arm. Move the joints by hand, one at a time
from the base to the flange: the model must follow and turn the same way. A mirrored joint is a
sign error in the driver or in the URDF. In a second terminal, same `ROS_DOMAIN_ID`:

```bash
ros2 run positronic_bringup joint_states_delay.py --duration 300 --out log/delay
```

Each line is one second: messages received, average and maximum delay in ms, from the header
stamp of each message to its arrival here. After `--duration` seconds (or Ctrl+C) it prints the
summary of the run: messages, average, worst delay and when, how many were above `--limit-ms`
(100 by default, the #24 criterion), and PASS or FAIL. `--out` keeps `delays.csv`, one line per
message, and `summary.txt`. The number is only valid if both machines have NTP active and
synchronised: `timedatectl` on the laptop and `ssh nano timedatectl`. Start the measurement once
everything is running. Over wifi the model follows, but the delay depends on the day: the
laboratory wifi goes from a few ms to hundreds of ms of ping, and a 2 s burst above 100 ms is
enough to fail the criterion. Measure over a cable.

Expected: two `robot_state_publisher` nodes publish `/tf` for the same links (the driver's and
the mirror's). RViz warns and tolerates it. Without the driver, the same launch can be fed by
a simulation or by `joint_state_publisher_gui`, but not by two of them at once.

## Real arm under the safety supervisor

`supervised.launch.py` (#45) is `driver.launch.py` with `start_inactive:=true`, plus the safety
supervisor of `positronic_safety`, configured and left inactive. The driver reads the arm and
publishes `/joint_states`, but the hardware component and `arm_controller` are inactive:
nothing can move the arm until a person activates the supervisor. After any halt the
supervisor is inactive again, and the same command resumes. What it watches, its parameters
(`config/safety_supervisor.yaml`) and its limits are in the `positronic_safety` README.

Without the arm, in the dev container (`backend:=fake` opens no serial port):

```bash
ros2 launch positronic_bringup supervised.launch.py backend:=fake
```

In a second terminal:

```bash
ros2 control list_hardware_components     # positronic_arm: inactive
ros2 control list_controllers             # arm_controller inactive, joint_state_broadcaster active
ros2 run positronic_mission mission_node &
ros2 lifecycle set /mission_node configure && ros2 lifecycle set /mission_node activate
ros2 lifecycle set /safety_supervisor activate
ros2 topic echo /safety_supervisor/status --once          # mode: 2, the arm may move
ros2 service call /safety_supervisor/stop std_srvs/srv/Trigger
ros2 topic echo /safety_supervisor/status --once          # mode: 0, reason: 1
```

The numbers of `mode` and `reason` are in `positronic_interfaces/msg/SafetyStatus.msg`. The
supervisor refuses to activate without the heartbeat of an active mission node.

On the arm, activating the supervisor powers the servos on (they hold their pose) and lets
`arm_controller` take goals: do it with the bench clear, one person at the arm with a hand on
the power switch. The procedure of the fault-injection tests is in
`docs/03_verification/safety_supervisor/`.

On the arm you don't start it by hand: the Jetson's boot service runs it, and a run is
`make launch`, then `make activate` (`docs/build.md`, "A run on the real arm").

`driver.launch.py` alone still starts everything active, with no supervisor: for bench tests
only.

## Park before the over-temperature cut

`driver.launch.py` starts `thermal_park.py` next to the driver, so every way of bringing the
arm up (`supervised.launch.py` included) has it, with no terminal of its own, and it reads the
temperatures on the same machine as the driver.

- It reads the servo temperatures the driver publishes on `/diagnostics`
  (`temperature_c/<joint>`, once a second). The status repeats the last reading until a new
  one comes, and a repeat does not count (`temperature_reading`, #243): one false reading
  published two or three times no longer parks the arm. The driver reads once a second at
  rest and with every send while moving, but with the gripper on the J4 frames often come
  broken and a moving arm is read every 3 s: the park then needs two readings 3 s apart. If
  new readings stop, it does not act on the last one: the driver halts a moving arm after 10 s
  without a plausible reading.
- The false readings come from the servos. On 8 Dec 2026 a serial tap between the driver and
  the Atom saw jumps of one reading in the servos' status frames, with a valid checksum: J3 up
  to 150 degC while the arm moved, J1 up to 70 while moving and up to 48 at rest. The driver
  drops a reading above 99 degC and takes the others, so a false 65 to 99 degC reaches
  `/diagnostics`: the same day a false 90 degC on J3 (real 34), published in three messages,
  did not park the arm.
- When one servo stays at `park_warn_c` (65 degC) in new readings for 1 s, it publishes one
  trajectory on `/arm_controller/joint_trajectory` that takes all six joints to the rest pose.
  The joint that travels furthest goes at 0.17 rad/s on average (`speed_rad_s`); with one
  trajectory point its peak is 1.5 times that (measured on the arm, from rest: 0.254 rad/s),
  under the 0.26 rad/s of J4 and J5 (#307), so the node refuses a `speed_rad_s` above
  0.173 rad/s. A park sent while a joint still moves the other way can peak higher. At
  0.078 rad/s J3 stick-slipped and the park from J3 at +125 deg was 61 s long (the stop came
  at 56.6 s, 3.6 deg short); at 0.17 rad/s it was 28 s. The longest park, J3 from +150 deg,
  takes about 30 s. **No collision check**: each joint goes in a straight line, so keep the
  path to the rest pose clear.
- The gripper is left as it is: an object in it is carried into the folded pose (MoveIt's
  check of the pose had no object). Handling it is future work.
- Once the move time is over and every joint is within 4 deg of the rest pose (or after the
  move time plus 5 s), it calls `/safety_supervisor/stop`: an earlier stop froze the arm short
  of the rest pose. The arm holds the pose and takes no goal until it is activated again,
  which the driver allows only under the cut minus 10 degC (60 degC with the default cut).
  With `driver.launch.py` alone there is no supervisor: the arm stays parked, active, and it
  warns.
- While the supervisor is not monitoring (stopped, resuming, halting), `arm_controller` is not
  active and would drop the trajectory: no park is sent and none is counted; it tries again on
  the next hot second. With `driver.launch.py` alone there is no supervisor and nothing changes.
- One park per hot spell: again only after every servo went under `park_rearm_below_c`
  (60 degC), or after a new activate (the supervisor back to monitoring), which the driver
  allows only under the cut minus 10 degC. The node refuses a `park_rearm_below_c` under that:
  an arm activated above it would not park again.
- `park_warn_c` must stay under `servo_temp_limit_c`; `driver.launch.py` passes the cut to the
  node, which refuses to start otherwise (the cut would come first and the park never run).
- A blocked path is not detected: the arm pushes against the obstacle (no tracking error, no
  halt) until the move time plus 5 s, then the stop.
- The driver's cut (70 degC, `servo_temp_limit_c`) stays the last line of defence. The 5 degC
  between the park and the cut last 25 to 45 s at 0.11 to 0.2 degC/s (0.2: `positronic_hardware`
  README; 0.11: J4 from 39 to 51 degC in 110 s), so at the highest rate the longest park does
  not fit: a long or blocked park can reach the cut mid-way and drop the arm. At the rest pose
  with torque J4 still heats about 0.1 degC/s, so the cut may come a minute after the park;
  there it does not drop the arm, which settles onto the sponge (#309 will release the servos
  after the park).
- Bench: the gripper rests against a small sponge left on the base at the rest pose. Leave the
  sponge there. J4 at -22 deg is the closest to the sponge that MoveIt accepts.

To try it on a cool arm, lower both, the park under the cut. With the cut at 55 degC every
servo must be under 45 degC (the cut minus 10) for the arm to activate:

```bash
ros2 launch positronic_bringup driver.launch.py servo_temp_limit_c:=55 park_warn_c:=48 park_rearm_below_c:=46
```

`thermal_park:=false` leaves it out; only the driver's cut remains. The rest pose is also the
`rest` group_state of `positronic_moveit_config`, to try the path in RViz.

### Park after idle_park_s without motion (#208)

`idle_park_s:=60` runs the same park, same stop, when nothing has moved the arm for 60 s: an
idle arm also turns J1 and J6 to the rest pose. 0, the default, is off; keep it off in
measurement sessions (#44, #52).

- Motion: an `arm_controller` `follow_joint_trajectory` goal accepted or executing (MoveIt,
  RViz), a trajectory on `/arm_controller/joint_trajectory` until its last point, or
  `/mission/heartbeat` in MOVING (a MOVING not repeated for 1 s is a mission that went away and
  no longer counts). Jogging with `forward_position_controller` is not seen.
- The idle time does not run while the supervisor is not monitoring, and starts from 0 when it
  is again.
- One park per idle spell. A park that cannot go out (no valid `/joint_states`) is logged once
  and not tried again until the next motion.
- From just before any park goes out (hot or idle) until the supervisor's stop has answered (at
  once without a stop), `/thermal_park/parking` (`std_msgs/Bool`, latched) is true and the
  mission node refuses `GoToPose` goals: `Rejected, arm is parking`. A goal sent straight to
  `arm_controller` (RViz, the tools) skips the mission node and is not refused: it replaces the
  park trajectory, and the stop still comes at the rest pose or at the park's deadline. At the
  deadline the log says a goal or a trajectory of someone else replaced the park.
- Jogging for longer than `idle_park_s` is not motion either: the park can start under it.
- At the rest pose: `parked after N s without goals`. A negative or non-finite value: the node
  refuses to start.

## Real wrist camera

`camera.launch.py` publishes the USB camera on the wrist on the topics of the Gazebo camera,
`/wrist_camera/image_raw`, `/wrist_camera/camera_info` and `/wrist_camera/image_raw/compressed`,
with `frame_id` `camera_link`: the driver's `robot_state_publisher` puts that frame under joint 6
(`positronic_real.urdf.xacro` includes the camera URDF). The raw image of this camera lies on its
side; the node turns it 90 deg counterclockwise (#97), so 640 x 480 asked of the camera is
published as 480 x 640, gripper at the bottom. Evidence and numbers:
`docs/03_verification/camera_real/`.

**Off by default.** Nothing starts the camera unless asked. With the driver, on the Jetson
(`make nano-shell` maps `/dev/video0` when the camera is plugged in):

```bash
ros2 launch positronic_bringup driver.launch.py camera:=true       # or supervised.launch.py
ros2 launch positronic_bringup driver.launch.py camera:=true width:=320 height:=240
```

The camera's arguments (`device:=`, `width:=`, `height:=`, `fps:=`, ...) pass through. Or alone,
in its own container next to the driver's:

```bash
make nano-build
make nano-camera                                  # /dev/video0; NANO_CAMERA=/dev/videoN otherwise
ros2 launch positronic_bringup camera.launch.py   # width:=, height:=, fps:=, device:=
```

Every 10 s the node logs the rate it achieves (`30.0 fps over 10 s, ... ms per frame`). The jpeg
is only encoded while someone subscribes to `image_raw/compressed`.

**On the laptop**, `ROS_DOMAIN_ID=17`: over Wi-Fi use the compressed topic only (the raw one is
~27 MB/s). `mirror.launch.py` shows it in RViz next to the model;
`ros2 run rqt_image_view rqt_image_view /wrist_camera/image_raw/compressed` shows it alone.

**Calibration** (once, and again if the camera or the size changes). Checkerboard flat on a card,
the arm still. `camera_calibration` reads the raw image: over a cable, give it
`/wrist_camera/image_raw` directly; over Wi-Fi, decode the jpeg on the laptop first and give it
that topic:

```bash
ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw \
  -r in/compressed:=/wrist_camera/image_raw/compressed -r out:=/wrist_camera_local/image_raw
ros2 run camera_calibration cameracalibrator --size <COLSxROWS> --square <m> \
  --ros-args -r image:=/wrist_camera_local/image_raw -p camera:=/wrist_camera
```

`--size` counts the inner corners. Move the board until the four bars are green, CALIBRATE,
SAVE, then copy `ost.yaml` out of `/tmp/calibrationdata.tar.gz` to `config/wrist_camera.yaml`
and run `make nano-build` again. The node refuses a file made for another image size, with a
warning, rather than publish a wrong `camera_info`.

## Recording a session

Every arm session is recorded with the same script, so each PR has its evidence and module 2
has data (#128). Start it in its own terminal, before the supervisor is activated, so that the
bag has the activation. On CycloneDDS, ros2 commands started next to an active supervisor
halted the still arm 0 times in 39 starts on the Jetson and a laptop, the recorder included, see
[ros2_command_halt](../../docs/03_verification/ros2_command_halt/README.md) (#259):

```bash
ros2 run positronic_bringup record_session.py --issue 134 --who rui \
    --what "T3 of #33 at update_rate 50, speed of #133"
```

It records until Ctrl+C, then waits for `ros2 bag` to close the bag. Each session gets its own
folder, `bags/<date>_<time>_issue-<n>/`:

- `session.txt`: who ran it, the issue, what was run, the host, the topics, start and stop.
- `bag/`: the bag (MCAP).

The topics, the same every time: `/joint_states`, `/arm_controller/joint_trajectory`,
`/arm_controller/controller_state`, `/dynamic_joint_states` (where `driver/fault_code` is),
`/diagnostics`, `/mission/heartbeat`, and the safety supervisor's `/safety_supervisor/status`
(mode and halt reason) and `/safety_supervisor/heartbeat` (followed by the driver's dead-man
check, #176). A topic nobody publishes yet is picked up when it
appears. The goals MoveIt sends are actions, which `ros2 bag` does not record in Jazzy: what
`arm_controller` does with them is on `controller_state`. `--dry-run` prints the folder and
the command without recording.

**Where the bags are kept.** Never in git: `bags/` is in `.gitignore`. In the containers it is
`/ws/bags`, the only folder that outlives them; `make nano-sync` leaves it alone on the Jetson.
Record on the Jetson, where no message is lost on the Wi-Fi, and copy the session to a laptop
afterwards:

```bash
rsync -a nano:positronic/<you>/bags/ bags/
```

Size: 31 MiB for 10 minutes on the arm (31.4 MiB in 609 s, `supervised.launch.py`, 30 Hz, the
supervisor active for half of it), so about 190 MiB an hour. Check the Jetson's free disk
(`ssh nano df -h ~`) before a long session, and delete a session there once it is copied.

**Play it back in RViz**, on a laptop: the mirror launch draws `/joint_states` as if the arm
were there. Both terminals on a ROS domain of their own: the bag holds command topics
(`/arm_controller/joint_trajectory`), and played back on the arm's domain (17) they would reach
the driver.

```bash
export ROS_DOMAIN_ID=42                   # in both terminals, never 17
ros2 launch positronic_bringup mirror.launch.py
ros2 bag play bags/<session>/bag --rate 5 # in a second terminal; 5 times faster
ros2 bag info bags/<session>/bag          # topics, message counts, duration
```

## Troubleshooting

| Problem | Cause and fix |
| --- | --- |
| Real-time factor below 0.9 | Power profile too low. `powerprofilesctl set performance` (balanced is enough with the charger plugged in) |
| Controllers `unconfigured` or spawner times out | Gazebo took more than 10 s to load the arm. Launch again, or close other heavy programs |
| Arm has no meshes in Gazebo | Gazebo cannot find `package://positronic_description`. The launch sets `GZ_SIM_RESOURCE_PATH`; check `positronic_description` is built and sourced |
| `package 'positronic_bringup' not found` | Build the package and source the matching `install/setup.bash` (container or `../Positronic_host`) |
| CMake error `CMakeCache.txt directory ... is different` | A build made in the container is being reused on the host, or the reverse. Use the two build folders above |
| Model in RViz shows only the base, white | No `/joint_states` arriving: driver not running, or a different `ROS_DOMAIN_ID`. `ros2 topic hz /joint_states` |
| Model in RViz has no meshes | RViz cannot find `package://positronic_description`: `source install/setup.bash` before `rviz2` |
| Delay in the billions of ms | The stamp is zero or in simulation time: driver not stamping, or a simulation publishing `/joint_states` (close Gazebo) |
| Model jumps around | Two publishers on `/joint_states`: close `joint_state_publisher_gui` or the simulation |
| `thermal_park` never parks | No `temperature_c/...` keys on `/diagnostics` (`ros2 topic echo /diagnostics --field status`), or `park_warn_c` at or above `servo_temp_limit_c`: the cut comes first. `park_warn_c` or `park_rearm_below_c` under `servo_temp_limit_c` minus 10 (60 with the default cut): thermal_park refuses to start |
| Camera node: `cannot open /dev/video0` | Camera unplugged, another process has it, or another number: `v4l2-ctl --list-devices` on the Jetson, then `make nano-camera NANO_CAMERA=/dev/videoN` and `device:=/dev/videoN` |
| Camera node: `calibration ... not used` | No `config/wrist_camera.yaml` yet, or made for another size than the published one (480 x 640 by default). Calibrate again at that size |
| Wrist camera image black or missing in RViz on the laptop | No `compressed_image_transport` on the laptop (`ros-jazzy-image-transport-plugins`, in the dev image), or a different `ROS_DOMAIN_ID` |
