#!/usr/bin/env bash
# Generate B's static navigation grid and bind its fixed graph for localization.
# No sensor replay, ROS node, controller or robot command is started.
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
OUTPUT="${MAP_DIRECTORY:-$WORKSPACE/maps/lite3_480s_b}"
SHARED="$OUTPUT/localization"
BUILD="$WORKSPACE/build/native_navigation"

cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
mkdir -p "$OUTPUT" "$SHARED" "$OUTPUT/config"
# Keep the parameters used for this map inside its portable data package.
cp application/config/rtabmap_b.yaml "$OUTPUT/config/rtabmap_b.yaml"
cp application/config/nav_grid.yaml "$OUTPUT/config/nav_grid.yaml"
cmake -S application/native_nav -B "$BUILD" -DCMAKE_BUILD_TYPE=Release > "$OUTPUT/build.log" 2>&1
cmake --build "$BUILD" -j2 >> "$OUTPUT/build.log" 2>&1
# Preserve the adopted fixed graph unless graph regeneration is explicitly requested.
if [ "${EXPORT_GRAPH:-false}" = true ]; then
  "$BUILD/export_optimized_graph" "$SHARED/rtabmap.db" "$SHARED" > "$OUTPUT/graph_export.log" 2>&1
fi
"$BUILD/export_nav_grid" "$OUTPUT/config/nav_grid.yaml" "$SHARED/rtabmap.db" \
  "$SHARED/optimized_poses.txt" "$OUTPUT" > "$OUTPUT/export.log" 2>&1
python3 application/scripts/finalize_navigation_map.py "$SHARED" "$OUTPUT" "$BUILD/bind_nav_graph"
