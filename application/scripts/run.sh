#!/usr/bin/env bash
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
MODE=mapping
MAP_VERSION=site_v1
MAPPING_DIRECTORY="$WORKSPACE/maps/site_working"
REFERENCE_DIRECTORY="$WORKSPACE/maps/$MAP_VERSION"
LOCALIZATION_DIRECTORY="$WORKSPACE/maps/localization_run_01"
EXTRINSICS="$WORKSPACE/application/config/extrinsics.yaml"
# New map: empty. Continuing a working map: set its existing annotations.yaml here.
ANNOTATIONS_FILE=""
USE_SIM_TIME=true
LIO=true
ELEVATION=true
SEMANTICS=true
ANNOTATIONS=true
RVIZ=false

cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source application/scripts/gpu_env.sh
DATABASE_DIRECTORY="$MAPPING_DIRECTORY"
if [ "$MODE" = localization ]; then
  # Native RTAB may update database bookkeeping on shutdown. Always use a session copy.
  mkdir -p "$LOCALIZATION_DIRECTORY"
  cp "$REFERENCE_DIRECTORY/rtabmap.db" "$LOCALIZATION_DIRECTORY/rtabmap.db"
  DATABASE_DIRECTORY="$LOCALIZATION_DIRECTORY"
  ANNOTATIONS_FILE="$REFERENCE_DIRECTORY/annotations.yaml"
fi
mkdir -p "$DATABASE_DIRECTORY"
exec ros2 launch outdoor_navigation system.launch.py \
  mode:="$MODE" database_path:="$DATABASE_DIRECTORY/rtabmap.db" map_version:="$MAP_VERSION" \
  extrinsics:="$EXTRINSICS" use_sim_time:="$USE_SIM_TIME" \
  lio:="$LIO" elevation:="$ELEVATION" semantics:="$SEMANTICS" annotations:="$ANNOTATIONS" \
  annotations_file:="$ANNOTATIONS_FILE" rviz:="$RVIZ"
