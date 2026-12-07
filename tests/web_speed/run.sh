#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source application/scripts/field_env.sh
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
export ROS_LOG_DIR="$PWD/runs/web_speed/ros_logs"
export PYTHONPATH="$PWD/application/web_console:$PYTHONPATH"
python3 tests/web_speed/http_guards.py
python3 tests/web_speed/native_speed.py
