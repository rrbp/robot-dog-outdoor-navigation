#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source application/scripts/field_env.sh
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
export ROS_LOG_DIR="$PWD/runs/path_tracking/ros_logs"
python3 tests/path_tracking/simulate.py
