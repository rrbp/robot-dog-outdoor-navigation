#!/usr/bin/env bash
# Starts perception/LIO/Nav2 only. It never starts or authorizes a base bridge.
set -euo pipefail
root=/home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source "$root/navigation_agent/install/setup.bash"
source "$root/install/setup.bash"
export ROS_DOMAIN_ID=97
export ROS_LOCALHOST_ONLY=1
export PYTHONDONTWRITEBYTECODE=1
systemctl is-active --quiet dognav-time-sync.service
python3 - <<'PY'
import json
from pathlib import Path
status=json.loads(Path('/run/dognav-time-sync/status.json').read_text())
if not status['ready']:
    raise SystemExit('Time synchronization is not ready; wait for lidar locked before starting this test.')
PY
output="$root/tests/output/point_goal_test/live"
mkdir -p "$output"
input_pid=
nav_pid=
cleanup() {
    trap - INT TERM EXIT
    if [[ -n $nav_pid ]]; then kill -INT -- "-$nav_pid" 2>/dev/null || true; fi
    if [[ -n $input_pid ]]; then kill -INT -- "-$input_pid" 2>/dev/null || true; fi
    if [[ -n $nav_pid ]]; then wait "$nav_pid" || true; fi
    if [[ -n $input_pid ]]; then wait "$input_pid" || true; fi
}
trap cleanup INT TERM EXIT
setsid ros2 launch outdoor_navigation point_goal_inputs.launch.py >"$output/inputs.log" 2>&1 &
input_pid=$!
setsid ros2 launch outdoor_navigation point_goal_test.launch.py >"$output/nav2.log" 2>&1 &
nav_pid=$!
echo 'Point-goal perception and Nav2 started in ROS domain 97 (localhost).'
echo 'Velocity output is /point_goal_test/cmd_vel; NO base bridge or authorization service is started.'
echo "Logs: $output/inputs.log and $output/nav2.log"
echo 'Ctrl-C stops this test and its sensor processes; the time-sync system service stays running.'
wait -n "$input_pid" "$nav_pid"
