#!/usr/bin/env bash
set -x
source /opt/ros/noetic/setup.bash
echo "ROS_DISTRO=$ROS_DISTRO"
which python3
python3 -c "import rospy, catkin_pkg; print('rospy', rospy.__file__); print('catkin_pkg', catkin_pkg.__version__)"
python3 -c "import transforms3d; print('transforms3d ok')" || pip3 install transforms3d
python3 -c "import torch; print('torch', torch.__version__, 'cuda', torch.cuda.is_available())"
