#!/bin/bash
# One kill run of #218 (test 3): A, then C with the mission node killed mid-way, then recovery.
source /ws/install/setup.bash; export ROS_DOMAIN_ID=88
cd /ws/run_218; N=$1
A="{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {position: {x: 0.1683, y: -0.0428, z: 0.3764}, orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}}}"
C="{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {position: {x: 0.0865, y: -0.1505, z: 0.3764}, orientation: {x: -0.13080, y: 0.80856, z: -0.23656, w: 0.52265}}}}"
echo "== kill run $N"
timeout 150 ros2 action send_goal /mission/go_to_pose positronic_interfaces/action/GoToPose "$A" 2>&1 | grep -v RTPS > kill_run${N}_toA.txt
echo "to A: $(grep -o 'status: [A-Z]*' kill_run${N}_toA.txt)"
grep -q SUCCEEDED kill_run${N}_toA.txt || { echo "not at A: run stopped, nothing killed"; exit 1; }
echo "C sent $(date +%T.%N | cut -c1-12)"
(timeout 40 ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose "$C" 2>&1 | grep -v RTPS > kill_run${N}.txt) &
sleep 4
echo "kill -9 at $(date +%T.%N | cut -c1-12): pids $(pgrep -x mission_node | tr '\n' ' ')"
pkill -9 -x mission_node
sleep 3
ros2 control list_controllers 2>/dev/null | grep -E "arm_controller"
ros2 control list_hardware_components 2>/dev/null | grep -E "positronic_arm|state"
echo "supervisor mode: $(timeout 5 ros2 topic echo --once /safety_supervisor/status --field mode 2>/dev/null | head -1) reason: $(timeout 5 ros2 topic echo --once /safety_supervisor/status --field reason 2>/dev/null | head -1)"
wait
# Recovery: a new mission node, configure, activate, then the supervisor.
setsid nohup ros2 launch positronic_bringup mission.launch.py use_sim_time:=false > /tmp/mission_kill$N.log 2>&1 < /dev/null &
for i in $(seq 40); do ros2 lifecycle get /mission_node 2>/dev/null | grep -q unconfigured && break; sleep 1; done
ros2 lifecycle set /mission_node configure | grep -v RTPS; ros2 lifecycle set /mission_node activate | grep -v RTPS
sleep 1
ros2 lifecycle set /safety_supervisor activate | grep -v RTPS
sleep 1.5
echo "after recovery, supervisor mode: $(timeout 5 ros2 topic echo --once /safety_supervisor/status --field mode 2>/dev/null | head -1)"
