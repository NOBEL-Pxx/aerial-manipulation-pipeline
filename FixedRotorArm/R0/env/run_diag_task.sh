#!/usr/bin/env bash
# R0-DIAG-02: same headless planner launch as run_author_task.sh, but writes to a
# separate diagnostic directory so the original R0.3 logs are never overwritten.
TASK="$1"
TIMEOUT="${2:-900}"
TAG="${3:-diag}"
OUTROOT="/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R0/results/diag"
OUTDIR="$OUTROOT/$TAG/$TASK"
mkdir -p "$OUTDIR"
source /root/am-planner/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_HOSTNAME=127.0.0.1

{
  echo "TASK=$TASK"
  echo "TIMEOUT=$TIMEOUT"
  echo "TAG=$TAG"
  echo "AM_MAX_ITER=${AM_MAX_ITER:-<unset>}"
  echo "START=$(date +%s.%N)"
  uname -a
} > "$OUTDIR/env.txt"

pkill -f 'roscore' 2>/dev/null || true
pkill -f 'rosmaster' 2>/dev/null || true
pkill -f 'se3_node' 2>/dev/null || true
pkill -f 'desk.py' 2>/dev/null || true
sleep 2

roscore > "$OUTDIR/roscore.log" 2>&1 &
RC_PID=$!
sleep 5

python3 /root/am-planner/map/desk.py > "$OUTDIR/map.log" 2>&1 &
MAP_PID=$!
sleep 2

( timeout "$TIMEOUT" rostopic echo -n 1 /trajectory > "$OUTDIR/trajectory.yaml" 2> "$OUTDIR/trajectory.err" ) &
TRAJ_PID=$!
( timeout "$TIMEOUT" rostopic echo -n 1 /trajectory_arm > "$OUTDIR/trajectory_arm.yaml" 2> "$OUTDIR/trajectory_arm.err" ) &
ARM_PID=$!
( timeout "$TIMEOUT" rostopic echo -n 1 /logger > "$OUTDIR/logger.yaml" 2> "$OUTDIR/logger.err" ) &
LOG_PID=$!
( timeout "$TIMEOUT" rostopic echo -n 1 /finish_simulation > "$OUTDIR/finish_simulation.yaml" 2> "$OUTDIR/finish_simulation.err" ) &
FIN_PID=$!

date +%s.%N > "$OUTDIR/start_epoch.txt"
timeout "$TIMEOUT" roslaunch plan_manage run_in_sim_other.launch task:="$TASK" > "$OUTDIR/launch.log" 2>&1
LAUNCH_RC=$?

wait $TRAJ_PID 2>/dev/null || true
date +%s.%N > "$OUTDIR/trajectory_arrival_epoch.txt"
wait $ARM_PID 2>/dev/null || true
wait $LOG_PID 2>/dev/null || true
wait $FIN_PID 2>/dev/null || true
rostopic list > "$OUTDIR/topics.txt" 2>&1 || true
rosnode list > "$OUTDIR/nodes.txt" 2>&1 || true
kill $MAP_PID 2>/dev/null || true
kill $RC_PID 2>/dev/null || true
pkill -f 'se3_node' 2>/dev/null || true
pkill -f 'desk.py' 2>/dev/null || true

echo "TASK=$TASK TAG=$TAG LAUNCH_RC=$LAUNCH_RC"
echo "trajectory_bytes=$(wc -c < "$OUTDIR/trajectory.yaml" 2>/dev/null || echo 0)"
echo "trajectory_arm_bytes=$(wc -c < "$OUTDIR/trajectory_arm.yaml" 2>/dev/null || echo 0)"
echo "logger_bytes=$(wc -c < "$OUTDIR/logger.yaml" 2>/dev/null || echo 0)"
echo "finish_bytes=$(wc -c < "$OUTDIR/finish_simulation.yaml" 2>/dev/null || echo 0)"
exit 0
