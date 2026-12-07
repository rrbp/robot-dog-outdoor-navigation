#!/usr/bin/env bash
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${ROBOTDOG_WEB_INPUT:-}" ]]; then
    case "${ROBOTDOG_WEB_ROS:-}" in
        0) ROBOTDOG_WEB_INPUT=off ;;
        1) ROBOTDOG_WEB_INPUT=external ;;
        *) ROBOTDOG_WEB_INPUT=live ;;
    esac
fi
export ROBOTDOG_WEB_INPUT
case "$ROBOTDOG_WEB_INPUT" in
    live|external|off) ;;
    *) echo 'ROBOTDOG_WEB_INPUT must be live, external or off.' >&2; exit 2 ;;
esac
if [[ "$ROBOTDOG_WEB_INPUT" == live && "${ROBOTDOG_WEB_SIM_TIME:-0}" == 1 ]]; then
    echo 'Replay requires ROBOTDOG_WEB_INPUT=external; live sensors will not start.' >&2
    exit 2
fi
if [[ "$ROBOTDOG_WEB_INPUT" != off ]]; then
    source "$here/../scripts/field_env.sh"
    export ROS_DOMAIN_ID="${ROBOTDOG_WEB_ROS_DOMAIN:-121}"
    unset ROS_LOCALHOST_ONLY
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    if [[ ! "$ROS_DOMAIN_ID" =~ ^[1-9][0-9]*$ ]]; then
        echo "The map console needs an isolated nonzero ROS_DOMAIN_ID." >&2
        exit 2
    fi
fi
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 "$here/server.py"
