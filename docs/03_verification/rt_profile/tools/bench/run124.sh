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
#   Write the runner for the #124 runs, for the Jetson container with the driver already up:
#   start vmstat, the thread sampler on ros2_control_node and rt_record.py, then for 10 minutes
#   send a T2 goal every ~23 s through the ros2 CLI (variant A), or start and stop a throwaway
#   participant every 23 s with no goal (G), or send the goals from goals_node.py (H). Kill the
#   recorders with SIGTERM at the end and write start and end stamps.

# #124: 10 minutes of the driver with something arriving every ~23 s. Run inside the Jetson
# container with driver.launch.py already up (serial or fake backend):
#   bash run124.sh A    T0, then a T2 goal per `ros2 action send_goal` process: reproduces the pause
#   bash run124.sh G    no goal, a `ros2 node list` every 23 s (through the daemon that the
#                       `ros2 topic list` check below starts)
#   bash run124.sh H    T2 goals from one persistent node (goals_node.py)
# A and H MOVE THE ARM on the serial backend (joints 1 and 2, 20 deg at 5 deg/s): bench clear,
# two people, hand on the plug, arm powered and holding near the start pose of T0_to_start.
# A and H stop at the first goal that does not end SUCCEEDED, H cancels it first on a timeout.
# Output in $OUT (default /ws/log/rt/124_<variant>_<time>), read with:
# python3 tools/pauses_124.py $OUT

set -uo pipefail
V=${1:?variant A, G or H}; DUR=${2:-600}
OUT=${OUT:-/ws/log/rt/124_${V}_$(date +%H%M)}; mkdir -p "$OUT"
HERE=$(cd "$(dirname "$0")" && pwd)
TR=/ws/docs/03_verification/jtc_on_the_arm/trajectories
pids=()
cleanup() { for p in "${pids[@]:-}"; do [ -n "$p" ] && kill -TERM "$p" 2>/dev/null; done; }
trap cleanup EXIT INT TERM
ros2 topic list | grep -qx /joint_states || { echo "driver not up"; exit 1; }
CM=$(pidof ros2_control_node | cut -d" " -f1)
[ -n "$CM" ] || { echo "no ros2_control_node process"; exit 1; }
date +%s.%N > "$OUT/start.txt"
vmstat 1 > "$OUT/vmstat.txt" 2>&1 & pids+=($!)
python3 "$HERE/../thread_sampler.py" --pid "$CM" --out "$OUT/threads.csv" \
  --duration $((DUR + 40)) > "$OUT/sampler.out" 2>&1 & pids+=($!)
python3 "$HERE/../rt_record.py" --out "$OUT" --duration $((DUR + 15)) \
  > "$OUT/rt_record.txt" 2>&1 & pids+=($!)
sleep 5
END=$(( $(date +%s) + DUR )); n=0
# True only when the goal ended SUCCEEDED: `ros2 action send_goal` exits 0 on an aborted goal too.
send() {
  ros2 action send_goal /arm_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory "$(cat "$TR/$1.yaml")" 2>&1 \
    | tee -a "$OUT/goals_out.txt" | grep -q 'SUCCEEDED'
}
case "$V" in
  A) if ! send T0_to_start; then echo "T0_to_start did not succeed, no T2 sent"; cleanup; exit 1; fi
     while [ "$(date +%s)" -lt "$END" ]; do
       n=$((n+1)); echo "goal $n T2 $(date +%s.%N)" >> "$OUT/goals.txt"
       if ! send T2; then echo "T2 goal $n did not succeed, stopping"; break; fi
       sleep 10
     done ;;
  G) while [ "$(date +%s)" -lt "$END" ]; do
       n=$((n+1)); echo "participant $n start $(date +%s.%N)" >> "$OUT/churn.txt"
       ros2 node list > /dev/null 2>&1; sleep 23
     done ;;
  # In the background and in pids, so a kill of this script reaches it through cleanup and it
  # cancels the running goal (in the foreground the trap would wait for the 10 minutes).
  H) python3 "$HERE/goals_node.py" --trajectory "$TR/T2.yaml" --period 23 --duration "$DUR" \
       --log "$OUT/goals.txt" > "$OUT/goals_out.txt" 2>&1 & gpid=$!; pids+=("$gpid")
     wait "$gpid"; rc=$?
     # A signal to this script ends wait with 128+n while goals_node still cancels: wait again.
     while kill -0 "$gpid" 2>/dev/null; do wait "$gpid"; rc=$?; done
     [ "$rc" -eq 0 ] \
       || echo "goals_node.py stopped early (exit $rc): $(tail -n 2 "$OUT/goals_out.txt" | tr '\n' ' ')" ;;
  *) echo "unknown variant $V"; exit 1 ;;
esac
sleep 20
cleanup; wait
date +%s.%N > "$OUT/end.txt"
echo "done: $OUT"
