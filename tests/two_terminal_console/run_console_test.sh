#!/usr/bin/env bash
set -eo pipefail
ROOT=/home/zhaolab/outdoor_navigation
source "$ROOT/application/scripts/field_env.sh"
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
exec "$ROOT/.venv_cli/bin/python" "$ROOT/tests/two_terminal_console/test_console.py"
