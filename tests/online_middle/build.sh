#!/usr/bin/env bash
set -eo pipefail
src="$(dirname "$0")"
g++ -O2 -std=c++17 -fPIC -shared "$1" "$src/middle.cpp" "$src/ingress.cpp" \
  -I/opt/ros/jazzy/include/rtabmap-0.23 -I/usr/include/opencv4 \
  $(pkg-config --cflags pcl_io) -ldl -o "$2"
