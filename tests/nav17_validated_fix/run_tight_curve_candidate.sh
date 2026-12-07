#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/zhaolab/outdoor_navigation/install/setup.bash
candidate_prefix=/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/integration_plugin_install
export AMENT_PREFIX_PATH="$candidate_prefix:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$candidate_prefix/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID=189 ROS_LOCALHOST_ONLY=1
exec /usr/bin/python3 /home/zhaolab/outdoor_navigation/tests/nav17_validated_fix/tight_curve_native_cm.py --label candidate
