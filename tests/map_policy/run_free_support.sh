#!/usr/bin/env bash
# Rebuild only the selected C grid, reusing its observations and fixed graph.
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
export OMP_NUM_THREADS=4
out="$PWD/maps/lite3_480s_stride4"
{ time taskset -c 0-3 build/native_navigation/export_nav_grid \
    "$out/config/nav_grid.yaml" "$out/localization/rtabmap.db" \
    "$out/localization/optimized_poses.txt" "$out" > "$out/export.log" 2>&1; } 2> "$out/export_time.txt"
