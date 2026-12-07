#!/usr/bin/env bash
# Run after the shared RTAB writer has closed. No copied databases or live nodes.
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=80 ROS_LOCALHOST_ONLY=1
# Reuse the completed fixed graph after an interrupted terrain export.
rebuild_graph=false
output="$PWD/tests/output/terrain_sampling"
shared="${TERRAIN_SOURCE:-$PWD/maps/lite3_480s_b/localization}"
database="$shared/rtabmap.db"
graph="$shared"
terrain="$output/export_dense_terrain"
pcl="$output/native_pcl_build/run_native_pcl"
mkdir -p "$output/depth_full" "$output/grid_coarse" "$output/matched_control"

if $rebuild_graph; then
  graph="$output/graph_regeneration"
  mkdir -p "$graph"
  python3 tests/measure_terrain_stage.py "$output/stages/graph" \
    "$terrain" graph "$database" "$graph" "$graph"
fi

python3 tests/measure_terrain_stage.py "$output/stages/depth_full_terrain" \
  "$terrain" depth_full "$database" "$graph" "$output/depth_full"
python3 tests/measure_terrain_stage.py "$output/stages/depth_full_pcl" \
  "$pcl" tests/config/native_pcl_0p1.yaml "$output/depth_full/global_ground.pcd" \
  "$output/depth_full/global_elevation_bag" "$output/depth_full/native_pcl_metrics.json"
python3 tests/measure_terrain_stage.py "$output/stages/grid_coarse_terrain" \
  "$terrain" grid_coarse "$database" "$graph" "$output/grid_coarse"
python3 tests/measure_terrain_stage.py "$output/stages/grid_coarse_pcl" \
  "$pcl" tests/config/native_pcl_0p3.yaml "$output/grid_coarse/global_ground.pcd" \
  "$output/grid_coarse/global_elevation_bag" "$output/grid_coarse/native_pcl_metrics.json"
python3 tests/measure_terrain_stage.py "$output/stages/matched_control_pcl" \
  "$pcl" tests/config/native_pcl_0p1.yaml "$output/grid_coarse/global_ground.pcd" \
  "$output/matched_control/global_elevation_bag" "$output/matched_control/native_pcl_metrics.json"

python3 tests/analyze_terrain_sampling.py > "$output/analysis.log"
python3 tests/plot_terrain_sampling.py > "$output/plot.log"
printf 'Finished native terrain variants and figures.\n'
