#!/bin/bash
set -eo pipefail
cd /home/jetmax/jetmax_joint_acceptance/20261101-SvhtPO
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/deps/extracted/usr/lib/python3/dist-packages:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR=/home/jetmax/astrex/worldstate_acceptance/20261104/ros-logs
exec /usr/bin/python3 -m jetmax_joint_nodes.nodes --backend real --config src/jetmax_joint_nodes/config/real.yaml
