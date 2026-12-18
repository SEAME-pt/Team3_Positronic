<!--
AI-generated (Claude, Anthropic).
Prompt:
  #316: move_group runs on the Jetson from the runtime image. A new ADR says that MoveIt also
  runs on the Jetson and what stays on the laptops, with the 9 Dec measurement, and ADR 0003
  points to it.
-->

# 0011. MoveIt also runs on the Jetson; RViz and Gazebo stay on laptops

2026-12-18, proposed, Felipe Suassuna (issue #316). Supersedes part of ADR 0003.

## Context

ADR 0003 put MoveIt on the laptops: the Jetson Nano has 4 GB of RAM, and planning did not need to
sit next to the control loop. The Jetson image only had MoveIt's planning interface, so that
`positronic_mission` would compile there.

The thermal park through MoveIt (#314) runs on the Jetson and must ask for a plan when no laptop
is around or the Wi-Fi is down, which is one of the "revisit when" cases of ADR 0003.

On 9 Dec 2026 a prototype image ran `move_group` on the Jetson next to the driver, the camera and
the detector: at most 2478 MB of RAM, a control cycle p99 of 33.5 ms and no halt. The run of #316
repeats it from the image in the repo, on the fake backend, with 10 goals through
`/mission/go_to_pose` (numbers in the PR of #316).

## Decision

- **The `runtime` image** (`positronic-runtime:nano`) has what `move_group.launch.py` needs:
  `move_group`, the OMPL and Pilz pipelines, the KDL kinematics plugin, the simple controller
  manager, `moveit_configs_utils` and the planning interface. Not the `ros-jazzy-moveit`
  meta-package, and no RViz or MoveIt visualization package.
- **`NANO_PACKAGES`** adds `positronic_moveit_config` and `positronic_mission`, so the Jetson
  builds them and CI builds them in the `runtime` image.
- **`move_group` and the mission node may run on either machine**, from the same launch files.
  On the Jetson, `move_group.launch.py` starts with `rviz:=false`.
- **The laptops keep** RViz, Gazebo, rqt and the MoveIt Setup Assistant.
- The driver, the controllers and the safety supervisor stay on the Jetson (ADR 0006); nothing
  about them changes.

## Alternatives

- **Keep ADR 0003 as it is:** the thermal park would depend on a laptop and on the Wi-Fi to park
  the arm, which is the case it exists for.
- **The whole `ros-jazzy-moveit` package in the Jetson image:** simpler list, but brings Qt and
  RViz plugins onto a 4 GB machine for nothing the Jetson shows.
- **A planner of our own on the Jetson for the park only:** a second motion planner to keep
  correct, without the planning scene and collision checks MoveIt already has.

## Consequences

- The Jetson image is bigger and slower to build (sizes before and after in the PR of #316).
- `move_group` shares the Jetson's 4 GB with the driver, the camera and the detector. A growing
  swap or a control cycle past its p99 of 33.5 ms is a reason to move it back to a laptop.
- Two `move_group` on the same `ROS_DOMAIN_ID` (one on a laptop, one on the Jetson) answer the
  same actions: start only one.
- `positronic_moveit_config` still lists `rviz2` and `moveit_ros_visualization` as exec
  dependencies, for the laptops. The Jetson image does not install them and does not need to:
  colcon does not check exec dependencies, and `rviz:=false` never starts RViz.
- A laptop still needs `move_group` reachable (on either machine) to plan; the e-stop still never
  depends on a laptop.

## Revisit when

- The Jetson's RAM or swap grows in a run with the camera, the detector and `move_group`
  together, or the control cycle p99 goes past 33.5 ms.
- M2's perception needs the memory `move_group` uses.
- The Jetson gets a different board (more RAM changes the trade-off the other way).
