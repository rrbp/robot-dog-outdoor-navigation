#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
cd navigation_agent
colcon build --base-paths src --packages-select dog_nav_agent dog_nav_bringup
