#!/usr/bin/env bash
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$WORKSPACE/application:$PYTHONPATH"
exec /usr/bin/python3 application/scripts/export_saved_viewer.py
