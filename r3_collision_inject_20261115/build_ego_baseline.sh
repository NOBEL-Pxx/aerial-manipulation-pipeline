#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
workspace=/root/ego_pipeline_20261203
test ! -e "$workspace"
mkdir -p "$workspace/src"
cp -a "/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/external/ego_planner_swarm_20261203" "$workspace/src/ego-planner-swarm"
cd "$workspace"
catkin_make -DCMAKE_BUILD_TYPE=Release -j2
