#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
export PYTHONPATH="/home/zhaolab/outdoor_navigation/navigation_agent/src/dog_nav_agent:$PYTHONPATH"
/usr/bin/python3 -m pytest -q navigation_agent/src/dog_nav_agent/test
