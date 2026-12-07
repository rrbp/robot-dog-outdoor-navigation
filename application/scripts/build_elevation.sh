#!/usr/bin/env bash
# Build the upstream ROS packages with system Python; CUDA is loaded at runtime.
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
# Windows ZIP extraction loses Unix execute bits; symlink-install uses this source file.
chmod +x third_party/elevation_mapping_cupy/elevation_mapping_cupy/scripts/elevation_mapping_node.py
colcon build --symlink-install \
  --base-paths third_party/elevation_mapping_cupy/elevation_map_msgs third_party/ros2_numpy third_party/elevation_mapping_cupy/elevation_mapping_cupy \
  --packages-select elevation_map_msgs ros2_numpy elevation_mapping_cupy \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
