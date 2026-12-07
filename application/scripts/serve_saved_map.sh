#!/usr/bin/env bash
set -e
WORKSPACE=/home/zhaolab/outdoor_navigation
DIRECTORY="$WORKSPACE/maps/browser_index"
PORT=8768
# Only generated browser artifacts are served. No project root, ROS input or write API.
exec /usr/bin/python3 -m http.server "$PORT" --bind 0.0.0.0 --directory "$DIRECTORY"
