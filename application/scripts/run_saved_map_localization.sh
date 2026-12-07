#!/usr/bin/env bash
# Starts only map publishing, FAST/RTAB localization and downstream pose/status outputs.
# Sensor inputs must be supplied separately. No planner, base bridge or motion.
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
MAP_META="$WORKSPACE/maps/lite3_480s_b/map_meta.yaml"
USE_SIM_TIME=false
LIO=true

cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
source navigation_agent/install/setup.bash
source install/setup.bash
exec ros2 launch outdoor_navigation saved_map_localization.launch.py \
  workspace:="$WORKSPACE" map_meta:="$MAP_META" use_sim_time:="$USE_SIM_TIME" lio:="$LIO"
