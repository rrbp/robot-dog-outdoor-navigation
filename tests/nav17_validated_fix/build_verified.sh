#!/bin/bash
set -euo pipefail
ROOT=/home/zhaolab/outdoor_navigation
AUDIT=$ROOT/runs/nav17_validated_fix_20261117
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
source "$ROOT/navigation_agent/install/setup.bash"
set -u
cd "$ROOT"
colcon build --paths "$ROOT/application" "$ROOT/application/nav2_field_plugins" "$ROOT/third_party/navigation2_1_3_13/nav2_smac_planner" --packages-select nav2_smac_planner outdoor_nav2_field_plugins outdoor_navigation --executor sequential --event-handlers console_direct+ > "$AUDIT/production_build.log" 2>&1
tail -n 12 "$AUDIT/production_build.log"
set +u
source "$ROOT/install/setup.bash"
source "$ROOT/navigation_agent/install/setup.bash"
set -u
python3 "$ROOT/tests/field_logging/verify_shared_field_profile.py" > "$AUDIT/installed_profile_check.log" 2>&1
cat "$AUDIT/installed_profile_check.log"
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1
python3 "$ROOT/tests/nav17_validated_fix/integration.py" --name installed_first_gain056 --scenario first --terrain --gain .56 --stop-y -15 --override "$AUDIT/candidate_planner/candidate_profile_overlay.yaml" --duration 90
python3 "$ROOT/tests/nav17_validated_fix/check_integration.py" installed_first_gain056
sync
