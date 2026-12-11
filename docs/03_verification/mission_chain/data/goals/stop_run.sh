#!/bin/bash
# One stop run of #218 (test 2): A, then B stopped mid-way, then A rejected, then reset.
source /ws/install/setup.bash; export ROS_DOMAIN_ID=88
cd /ws/run_218; N=$1
A="{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {position: {x: 0.1683, y: -0.0428, z: 0.3764}, orientation: {x: -0.43534, y: 0.69380, z: -0.01436, w: 0.57352}}}}"
B="{mode: 0, target_pose: {header: {frame_id: g_base}, pose: {position: {x: 0.1479, y: 0.0909, z: 0.3764}, orientation: {x: -0.67115, y: 0.46950, z: 0.21012, w: 0.53383}}}}"
js() { timeout 5 ros2 topic echo --once /joint_states --field position 2>/dev/null | grep array; }
echo "== stop run $N"
timeout 150 ros2 action send_goal /mission/go_to_pose positronic_interfaces/action/GoToPose "$A" 2>&1 | grep -v RTPS > stop_run${N}_toA.txt
echo "to A: $(grep -o 'status: [A-Z]*' stop_run${N}_toA.txt)"
echo "B sent $(date +%T.%N | cut -c1-12)"
(timeout 150 ros2 action send_goal --feedback /mission/go_to_pose positronic_interfaces/action/GoToPose "$B" 2>&1 | grep -v RTPS > stop_run${N}.txt) &
sleep 4
echo "stop at $(date +%T.%N | cut -c1-12)"
ros2 service call /mission/stop positronic_interfaces/srv/StateTrigger "{}" 2>&1 | grep -v RTPS | grep -E "accepted|message" | tr '\n' ' '; echo
wait
echo "goal B: $(grep -o 'status: [A-Z]*' stop_run${N}.txt) $(grep -E '^code' stop_run${N}.txt)"
echo "heartbeat: $(timeout 5 ros2 topic echo --once /mission/heartbeat --field state 2>/dev/null | head -1)"
J1=$(js); sleep 1; J2=$(js)
python3 -c "
import sys,math
a=eval(sys.argv[1].replace('array(\'d\', ','').rstrip(')')); b=eval(sys.argv[2].replace('array(\'d\', ','').rstrip(')'))
print('max change over 1 s after the stop: %.3f deg' % max(abs(math.degrees(x-y)) for x,y in zip(a[1:],b[1:])))" "$J1" "$J2"
timeout 30 ros2 action send_goal /mission/go_to_pose positronic_interfaces/action/GoToPose "$A" 2>&1 | grep -v RTPS > stop_run${N}_rejected.txt
echo "A while stopped: $(grep -oE 'Goal was rejected|status: [A-Z]*' stop_run${N}_rejected.txt | head -1)"
sleep 1; J3=$(js)
python3 -c "
import sys,math
a=eval(sys.argv[1].replace('array(\'d\', ','').rstrip(')')); b=eval(sys.argv[2].replace('array(\'d\', ','').rstrip(')'))
print('max change after the rejected goal: %.3f deg' % max(abs(math.degrees(x-y)) for x,y in zip(a[1:],b[1:])))" "$J2" "$J3"
ros2 service call /mission/reset positronic_interfaces/srv/StateTrigger "{}" 2>&1 | grep -v RTPS | grep -E "accepted" | tr '\n' ' '
echo "heartbeat after reset: $(timeout 5 ros2 topic echo --once /mission/heartbeat --field state 2>/dev/null | head -1)"
