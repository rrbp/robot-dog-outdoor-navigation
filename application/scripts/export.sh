#!/usr/bin/env bash
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
SOURCE_MAP="$WORKSPACE/maps/site_working"
FROZEN_MAP="$WORKSPACE/maps/site_v1"
SEMANTICS=true
ANNOTATIONS=true
cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# Stop rosbag playback first. Keep the mapping processes alive for final optimized export.
ros2 service call /rtabmap/rtabmap/pause std_srvs/srv/Empty '{}'
if [ "$ANNOTATIONS" = true ]; then
  ros2 service call /annotations/save std_srvs/srv/Trigger '{}'
fi
ros2 run outdoor_navigation export_map --ros-args \
  -p output_directory:="$FROZEN_MAP" -p wait_for_semantics:="$SEMANTICS"
# pause alone does not flush RTAB working-memory nodes. backup closes/saves/reopens the DB.
ros2 service call /rtabmap/rtabmap/backup std_srvs/srv/Empty '{}'
python3 application/scripts/freeze_map.py "$SOURCE_MAP" "$FROZEN_MAP" "$SEMANTICS" "$ANNOTATIONS"
# Native loader creates its elevation bag, then keeps publishing for RViz. Ctrl-C stops only export display.
exec ros2 launch outdoor_navigation global_elevation.launch.py folder_path:="$FROZEN_MAP"
