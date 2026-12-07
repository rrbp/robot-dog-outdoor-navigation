#!/bin/bash
set -eo pipefail
ROOT=/home/zhaolab/outdoor_navigation
AUDIT=$ROOT/runs/nav17_validated_fix_20261117
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
source "$ROOT/navigation_agent/install/setup.bash"
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1
python3 "$ROOT/tests/nav17_validated_fix/integration.py" --name installed_first_gain056 --scenario first --terrain --gain .56 --stop-y -15 --override "$AUDIT/candidate_planner/candidate_profile_overlay.yaml" --duration 90
python3 "$ROOT/tests/nav17_validated_fix/check_integration.py" installed_first_gain056
sync
