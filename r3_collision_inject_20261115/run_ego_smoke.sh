#!/usr/bin/env bash
set -eo pipefail
source /root/ego_pipeline_20261203/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11539
export ROS_HOSTNAME=127.0.0.1
taskroot='/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划'
out="$taskroot/results/ego_swarm_smoke_20261203"
test ! -e "$out"
mkdir -p "$out"
roscore -p 11539 > "$out/roscore.log" 2>&1 &
master=$!
launch=''
cleanup() { if [ -n "$launch" ]; then kill -INT "$launch" 2>/dev/null || true; fi; kill -INT "$master" 2>/dev/null || true; }
trap cleanup EXIT
sleep 4
roslaunch ego_planner single_run_in_sim.launch > "$out/launch.log" 2>&1 &
launch=$!
python3 "$taskroot/r3_collision_inject_20261115/record_ego_smoke.py" "$out/summary.json" > "$out/recorder.log" 2>&1
test -s "$out/summary.json"
