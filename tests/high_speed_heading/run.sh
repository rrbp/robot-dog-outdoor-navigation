#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source application/scripts/field_env.sh
export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
export PYTHONPATH="$PWD/application/web_console:$PYTHONPATH"
export ROS_LOG_DIR="$PWD/runs/high_speed_heading/ros_logs"
python3 tests/high_speed_heading/simulate.py
