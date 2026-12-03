#!/usr/bin/env bash
# R1 fair-baseline scene runner. One scene = method A/B/C at tilt 20/30/40.
# The launch file is the only method-specific input; all other parameters,
# the path search, optimizer, yaml weights, and iteration budget are shared.
SCENE="${1:?scene name required}"
TIMEOUT="${2:-300}"
OUTDIR="/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R0/R1/results/${SCENE}"
BRANCH="/root/am-planner-r1"
mkdir -p "$OUTDIR"
source "$BRANCH/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_HOSTNAME=127.0.0.1

pkill -f 'roscore' 2>/dev/null || true
pkill -f 'rosmaster' 2>/dev/null || true
pkill -f 'se3_node' 2>/dev/null || true
pkill -f 'desk.py' 2>/dev/null || true
pkill -f 'capture_planner_geometry.py' 2>/dev/null || true
sleep 2

roscore > "$OUTDIR/roscore.log" 2>&1 &
RC_PID=$!
sleep 5

python3 "$BRANCH/map/desk.py" > "$OUTDIR/map.log" 2>&1 &
MAP_PID=$!
sleep 2

python3 /root/r0_capture_planner_geometry.py "$OUTDIR" > "$OUTDIR/capture.log" 2>&1 &
CAP_PID=$!
python3 /root/r0_capture_planner_geometry.py "$OUTDIR" map > "$OUTDIR/map_capture.log" 2>&1 &
CAPMAP_PID=$!
sleep 1

( timeout "$TIMEOUT" rostopic echo -n 1 /trajectory > "$OUTDIR/trajectory.yaml" 2> "$OUTDIR/trajectory.err" ) &
TRAJ_PID=$!
( timeout "$TIMEOUT" rostopic echo -n 1 /trajectory_arm > "$OUTDIR/trajectory_arm.yaml" 2> "$OUTDIR/trajectory_arm.err" ) &
ARM_PID=$!
( timeout "$TIMEOUT" rostopic echo -n 1 /logger > "$OUTDIR/logger.yaml" 2> "$OUTDIR/logger.err" ) &
LOG_PID=$!
( timeout "$TIMEOUT" rostopic echo -n 1 /finish_simulation > "$OUTDIR/finish_simulation.yaml" 2> "$OUTDIR/finish_simulation.err" ) &
FIN_PID=$!

date +%s.%N > "$OUTDIR/start_epoch.txt"
timeout "$TIMEOUT" roslaunch /root/r0_scenes/"$SCENE".launch > "$OUTDIR/launch.log" 2>&1
LAUNCH_RC=$?

wait $TRAJ_PID 2>/dev/null || true
date +%s.%N > "$OUTDIR/trajectory_arrival_epoch.txt"
wait $ARM_PID 2>/dev/null || true
wait $LOG_PID 2>/dev/null || true
wait $FIN_PID 2>/dev/null || true
rostopic list > "$OUTDIR/topics.txt" 2>&1 || true
rosnode list > "$OUTDIR/nodes.txt" 2>&1 || true
kill $CAP_PID 2>/dev/null || true
kill $CAPMAP_PID 2>/dev/null || true
kill $MAP_PID 2>/dev/null || true
kill $RC_PID 2>/dev/null || true
pkill -f 'se3_node' 2>/dev/null || true
pkill -f 'desk.py' 2>/dev/null || true

echo "SCENE=$SCENE LAUNCH_RC=$LAUNCH_RC"
for f in trajectory.yaml trajectory_arm.yaml logger.yaml finish_simulation.yaml polyhedra.json path.json trajectory.json trajectory_arm.json map.npy; do
  if [ -e "$OUTDIR/$f" ]; then echo "$f=$(wc -c < "$OUTDIR/$f")"; else echo "$f=MISSING"; fi
done
exit 0
