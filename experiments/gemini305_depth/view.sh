#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 -B "$here/relay.py" mirror "$@" &
bridge=$!
trap 'kill "$bridge" 2>/dev/null || true; wait "$bridge" 2>/dev/null || true' EXIT
QT_FONT_DPI=96 QT_SCALE_FACTOR=1 QT_AUTO_SCREEN_SCALE_FACTOR=0 /opt/ros/jazzy/lib/rviz2/rviz2 -d "$here/gemini.rviz"
