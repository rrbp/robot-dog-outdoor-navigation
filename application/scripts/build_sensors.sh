#!/usr/bin/env bash
# Compile the existing receive-only sensor bridge; do not start it.
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
cmake -S application/native_sensors -B build/native_sensors -DCMAKE_BUILD_TYPE=Release
cmake --build build/native_sensors --target nonmotion_lidar_bridge -j4
