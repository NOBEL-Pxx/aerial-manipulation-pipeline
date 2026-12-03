set -e
export DEBIAN_FRONTEND=noninteractive
cp /mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R0/env/ros.asc /tmp/ros.asc
gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.asc
echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros1-latest.list
apt-get update
apt-get install -y --no-install-recommends ros-noetic-ros-base ros-noetic-tf ros-noetic-tf2-ros ros-noetic-octomap-ros ros-noetic-octomap-msgs ros-noetic-octomap-server ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-message-generation ros-noetic-robot-state-publisher ros-noetic-xacro ros-noetic-visualization-msgs ros-noetic-nav-msgs ros-noetic-sensor-msgs pybind11-dev python3-pybind11
echo ROS_EXIT=$?