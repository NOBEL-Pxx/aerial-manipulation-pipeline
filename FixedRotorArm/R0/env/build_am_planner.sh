#!/usr/bin/env bash
source /opt/ros/noetic/setup.bash
cd /root/am-planner
LOG=/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R0/logs/r02_catkin_build.log
catkin build plan_manage \
  --no-notify \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3.8 \
  > "$LOG" 2>&1
rc=$?
tail -n 80 "$LOG"
echo "CATKIN_BUILD_EXIT=$rc"
exit $rc
