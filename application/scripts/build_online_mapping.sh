#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash

# Build only the pinned ROS wrapper; use the installed RTAB core unchanged.
# The source under third_party/rtabmap_ros_online has the tracked wrapper patch.
export CMAKE_BUILD_PARALLEL_LEVEL=4
colcon build --base-paths third_party/rtabmap_ros_online/rtabmap_slam \
  --packages-select rtabmap_slam \
  --build-base build/online_mapping --install-base install/online_mapping \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
  -Doctomap_DIR:PATH=/usr/share/octomap \
  -DOUTDOOR_NAVIGATION_SOURCE_DIR="$PWD/application/native_nav" \
  > "${1:-logs/online_mapping_build.log}" 2>&1
