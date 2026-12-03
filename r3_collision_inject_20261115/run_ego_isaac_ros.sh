#!/usr/bin/env bash
set -eo pipefail
source /root/ego_pipeline_20261203/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11540
export ROS_HOSTNAME=127.0.0.1
taskroot='/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划'
out="$taskroot/results/$1"
mkdir -p "$out"
roscore -p 11540 > "$out/roscore.log" 2>&1 &
master=$!;launch='';adapter=''
cleanup(){ for p in "$adapter" "$launch" "$master"; do if [ -n "$p" ]; then kill -INT "$p" 2>/dev/null || true; fi; done; }
trap cleanup EXIT
sleep 3
rosparam set use_sim_time true
roslaunch "$taskroot/r3_collision_inject_20261115/ego_isaac.launch" > "$out/planner.log" 2>&1 &
launch=$!
sleep 2
python3 "$taskroot/r3_collision_inject_20261115/ego_ros_udp_bridge.py" > "$out/bridge.log" 2>&1 &
adapter=$!
wait "$adapter"
