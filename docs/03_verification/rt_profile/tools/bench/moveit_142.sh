#!/usr/bin/env bash
# Copyright 2026 Positronic
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Write a script for #142 that checks MoveIt in Gazebo plans and executes on the RMW of the
#   environment: start gazebo_moveit.launch.py and mission.launch.py, configure and activate the
#   mission node, then send the cases of src/positronic_mission/README.md whose result does not
#   depend on timing by hand (1, 7, 5, 8, 9, 10, and 3 with a stop sent midway), reset, send pose
#   A again, and print the expected and the actual result of each. Log the node list and the
#   /clock rate, and kill everything the launches started at the end.

# #142: MoveIt in Gazebo, on the RMW set in the environment. Run inside the dev container after
# make build, once per RMW:
#   bash moveit_142.sh <out_dir>                                        # Fast DDS (default)
#   RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
#   CYCLONEDDS_URI=file:///ws/docker/cyclonedds.xml \
#   POSITRONIC_DDS_INTERFACE=<laptop interface> bash moveit_142.sh <out_dir>
# Simulation only, no arm. Gazebo and RViz open on $DISPLAY. Set ROS_DOMAIN_ID to a domain nobody
# else uses, or ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST: another ROS 2 system on the same domain
# can join the simulation (see the #142 section of ../../pauses.md).
# Output in <out_dir>: summary.txt (one line per case), case_<n>.txt, the launch logs,
# nodes.txt and clock_hz.log.

set -uo pipefail
OUT=${1:?out dir}; mkdir -p "$OUT"
set +u; source /ws/install/setup.bash; set -u
echo "RMW=${RMW_IMPLEMENTATION:-default (rmw_fastrtps_cpp)}" | tee "$OUT/summary.txt"

ros2 launch positronic_moveit_config gazebo_moveit.launch.py > "$OUT/gazebo_moveit.log" 2>&1 &
SIM=$!
ros2 launch positronic_bringup mission.launch.py use_sim_time:=true > "$OUT/mission.log" 2>&1 &
MIS=$!
cleanup() {
  kill -INT "$MIS" "$SIM" 2>/dev/null; sleep 8
  pkill -KILL -f "gz sim|rviz2|move_group|mission_node|planning_scene|robot_state_pub|parameter_bridge|ros2 launch" 2>/dev/null
}
trap cleanup EXIT

wait_for() {  # wait_for <what> <command> <timeout s>
  for _ in $(seq 1 "$3"); do eval "$2" > /dev/null 2>&1 && return 0; sleep 1; done
  echo "TIMEOUT waiting for $1" | tee -a "$OUT/summary.txt"; exit 1
}
wait_for "move_group" "ros2 action list | grep -qx /move_action" 120
wait_for "arm_controller active" "ros2 control list_controllers | grep -E 'arm_controller .*active'" 120
wait_for "mission_node" "ros2 lifecycle get /mission_node" 60
ros2 lifecycle set /mission_node configure > /dev/null
ros2 lifecycle set /mission_node activate > /dev/null
wait_for "go_to_pose" "ros2 action list | grep -qx /mission/go_to_pose" 30
ros2 node list > "$OUT/nodes.txt" 2>&1
( timeout 120 ros2 topic hz /clock --window 500 > "$OUT/clock_hz.log" 2>&1 ) &
sleep 3

A='position: {x: 0.1683, y: -0.0428, z: 0.3764}'
O='orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}'
goal() {  # goal <case> <expected> <yaml>
  local f="$OUT/case_$1.txt"
  timeout 90 ros2 action send_goal /mission/go_to_pose positronic_interfaces/action/GoToPose "$3" > "$f" 2>&1
  local status code
  status=$(grep -oE 'Goal finished with status: [A-Z]+|Goal was rejected' "$f" | tail -1)
  code=$(grep -m1 -E '^\s*code:' "$f" | tr -d ' ')
  printf '%-8s expected %-24s got %s %s\n' "case $1" "$2" "${status:-NO RESULT}" "$code" | tee -a "$OUT/summary.txt"
}

goal 1 "SUCCEEDED code 0" "{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {$A, $O}}}"
goal 7 "SUCCEEDED code 0" "{mode: 1, cartesian_path: [{position: {x: 0.1583, y: -0.0428, z: 0.3764}, $O}, {position: {x: 0.1483, y: -0.0428, z: 0.3764}, $O}]}"
goal 5 "code 1 (out of reach)" "{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {position: {x: 0.1683, y: -0.0428, z: 1.0}, $O}}}"
goal 8 "code 1 (out of reach)" "{mode: 1, cartesian_path: [{position: {x: 0.1483, y: -0.0428, z: 0.3764}, $O}, {position: {x: 0.1483, y: -0.0428, z: 1.0}, $O}]}"
goal 9 "REJECTED" "{mode: 1, cartesian_path: []}"
goal 10 "REJECTED" "{mode: 99}"
# Case 3: pose C, stop midway. 2.5 s after the send the arm is still on its way to C (the motion
# takes several seconds at the default velocity scaling), so the stop lands during execution.
( sleep 2.5; ros2 service call /mission/stop positronic_interfaces/srv/StateTrigger "{}" > "$OUT/stop.txt" 2>&1 ) & STOP=$!
goal 3 "ABORTED code 4 (stop)" "{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {position: {x: 0.0865, y: -0.1505, z: 0.3764}, orientation: {x: -0.13080, y: 0.80856, z: -0.23656, w: 0.52265}}}}"
wait "$STOP"
ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}" > "$OUT/reset.txt" 2>&1
echo "reset: $(grep -m1 -oE 'accepted=(True|False)' "$OUT/reset.txt")" | tee -a "$OUT/summary.txt"
# Back to pose A after the reset: the node plans and executes again.
goal 1b "SUCCEEDED code 0" "{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {$A, $O}}}"
