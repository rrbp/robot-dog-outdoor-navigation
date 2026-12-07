#!/usr/bin/env bash
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
SOURCE="$WORKSPACE/maps/rtab_full192_frozen_v3/rtabmap.db"
VIEW_DIRECTORY="$WORKSPACE/maps/database_view_session"
# DatabaseViewer exposes editing actions: inspect a disposable copy, never the frozen DB.
mkdir -p "$VIEW_DIRECTORY"
cp "$SOURCE" "$VIEW_DIRECTORY/rtabmap.db"
source /opt/ros/jazzy/setup.bash
exec rtabmap-databaseViewer "$VIEW_DIRECTORY/rtabmap.db"
