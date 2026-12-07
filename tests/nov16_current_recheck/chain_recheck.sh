#!/bin/bash
set -eo pipefail
ROOT=/home/zhaolab/outdoor_navigation
AUDIT=$ROOT/runs/nov16_current_recheck_20261117
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
source "$ROOT/navigation_agent/install/setup.bash"
export ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1
python3 "$ROOT/tests/nov16_current_recheck/collision_monitor_delay.py" > "$AUDIT/collision_monitor_test.log" 2>&1
tail -n 50 "$AUDIT/collision_monitor_test.log"
python3 "$ROOT/tests/nov16_current_recheck/agent_state_history.py" > "$AUDIT/agent_state_history.log" 2>&1
python3 "$ROOT/tests/nov16_current_recheck/agent_state_integration.py" > "$AUDIT/agent_state_integration.log" 2>&1
tail -n 28 "$AUDIT/agent_state_integration.log"
sync
