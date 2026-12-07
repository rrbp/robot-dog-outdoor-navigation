#!/bin/bash
# Nav2 + place_registry + nav_executive under systemd (dognav-nav.service, Type=notify).
# Starts $DOGNAV_LAUNCH, waits until Nav2's lifecycle manager reports active and nav_executive's
# services exist, then tells systemd READY (dognav-agent starts after that).
# Not active within NAV_ACTIVE_TIMEOUT_S: stop and exit 1, systemd restarts the service. This is the
# safety net for the Fast DDS start-up hang (lost lifecycle change_state response, see DECISIONS.md).
source /opt/ros/jazzy/setup.bash          # (not under set -u: the ROS setup scripts use unset variables)
source "$DOGNAV_WS/install/setup.bash"
set -u

ros2 launch dog_nav_bringup "${DOGNAV_LAUNCH:-robot.launch.py}" &
LAUNCH=$!
stop() { kill -INT "$LAUNCH" 2>/dev/null; for _ in $(seq 1 20); do kill -0 "$LAUNCH" 2>/dev/null || return; sleep 1; done
         kill -KILL "$LAUNCH" 2>/dev/null; }
trap 'stop; exit 0' TERM INT

timeout_s=${NAV_ACTIVE_TIMEOUT_S:-90}
deadline=$(( $(date +%s) + timeout_s ))
ready() {
  timeout 5 ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger 2>/dev/null \
    | grep -q "success=True" &&
  timeout 10 ros2 service list --no-daemon 2>/dev/null | grep -q "^/nav_executive/start_navigation$"
}
until ready; do
  if ! kill -0 "$LAUNCH" 2>/dev/null; then echo "run_nav: launch exited before Nav2 became active"; exit 1; fi
  if [ "$(date +%s)" -ge "$deadline" ]; then
    echo "run_nav: Nav2 not active after ${timeout_s} s, stopping so systemd restarts it"; stop; exit 1
  fi
  sleep 3
done
echo "run_nav: Nav2 active, nav_executive up"
systemd-notify --ready --status="Nav2 active" 2>/dev/null || true
wait "$LAUNCH"
