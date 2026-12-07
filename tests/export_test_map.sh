#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source application/scripts/gpu_env.sh
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-75} ROS_LOCALHOST_ONLY=1
if [ "${MAP_TEST_ANNOTATIONS:-true}" = true ]; then
  python3 tests/exercise_annotations.py > "$MAP_RUN_OUTPUT/annotations.log" 2>&1
else
  # New user maps retain an empty annotation document, without synthetic labels.
  ros2 service call /annotations/save std_srvs/srv/Trigger '{}' > "$MAP_RUN_OUTPUT/annotations.log" 2>&1
fi
ros2 run outdoor_navigation export_map --ros-args -p output_directory:="$FROZEN_MAP" -p wait_for_semantics:=true > "$MAP_RUN_OUTPUT/export.log" 2>&1
ros2 service call /rtabmap/rtabmap/backup std_srvs/srv/Empty '{}' > "$MAP_RUN_OUTPUT/backup_final.log" 2>&1
python3 application/scripts/freeze_map.py "$MAP_DIRECTORY" "$FROZEN_MAP" true true > "$MAP_RUN_OUTPUT/freeze.log" 2>&1
setsid ros2 launch outdoor_navigation global_elevation.launch.py folder_path:="$FROZEN_MAP" > "$MAP_RUN_OUTPUT/global_native.log" 2>&1 &
global_pid=$!
printf 'global_launch=%s\n' "$global_pid" > "$MAP_RUN_OUTPUT/global_pid.txt"
MAP_DIRECTORY="$FROZEN_MAP" python3 tests/native_grid_probe.py > "$MAP_RUN_OUTPUT/global_probe.log" 2>&1
kill -INT -- -"$global_pid"
wait "$global_pid"
