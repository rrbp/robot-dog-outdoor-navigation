#!/bin/bash
set -eo pipefail
ROOT=/home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
source "$ROOT/navigation_agent/install/setup.bash"
export ROS_DOMAIN_ID=195 ROS_LOCALHOST_ONLY=1
export TRACK_LOCAL=1 TRACK_NOISE=1 TRACK_SMOOTHER=1 TRACK_DURATION=150 TRACK_END_Y=-12.2 TRACK_T0=1794835595
export TRACK_VARIANTS='["baseline","cm_fix","rpp"]'
export TRACK_VMAX=.5 TRACK_OUT=loop_05
python3 "$ROOT/tests/nov16_current_recheck/tracking/tracking_final_loop.py"
export TRACK_VMAX=1 TRACK_OUT=loop_10
python3 "$ROOT/tests/nov16_current_recheck/tracking/tracking_final_loop.py"
python3 "$ROOT/tests/nov16_current_recheck/tracking/tracking_recorded_commands.py"
sync
