#!/bin/bash
set -euo pipefail
ROOT=/home/zhaolab/outdoor_navigation
AUDIT=$ROOT/runs/nav17_validated_fix_20261117
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
source "$ROOT/navigation_agent/install/setup.bash"
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1
export AMENT_PREFIX_PATH="$AUDIT/candidate_planner/smac_startonly_install:$AUDIT/integration_plugin_install:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$AUDIT/candidate_planner/smac_startonly_install/lib:$LD_LIBRARY_PATH"
set -u
python3 "$ROOT/tests/nav17_validated_fix/integration.py" --name final_first --scenario first --terrain --override "$AUDIT/candidate_planner/candidate_profile_overlay.yaml" --duration 220
python3 "$ROOT/tests/nav17_validated_fix/check_integration.py" final_first
sync
python3 "$ROOT/tests/nav17_validated_fix/integration.py" --name final_second --scenario second --turn-disturbance --override "$AUDIT/candidate_planner/candidate_profile_overlay.yaml" --duration 240
python3 "$ROOT/tests/nav17_validated_fix/check_integration.py" final_second
sync
