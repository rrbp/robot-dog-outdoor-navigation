#!/usr/bin/env bash
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
VIEW=global  # global uses map; local uses odom. Each reads the saved artifacts only.
export ROS_DOMAIN_ID=86
export SAVED_MAP_VIEW="$VIEW"
cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$WORKSPACE/application:$PYTHONPATH"
/usr/bin/python3 application/scripts/publish_saved_map.py &
PUBLISHER_PID=$!
trap 'kill "$PUBLISHER_PID"' EXIT
rviz2 -d "application/rviz/saved_${VIEW}.rviz"
