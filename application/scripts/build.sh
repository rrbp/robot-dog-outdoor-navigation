#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
# Upstream LIO and GPU terrain builds are owned by their separate source repositories.
colcon build --base-paths application application/nav2_field_plugins \
  --packages-select outdoor_nav2_field_plugins outdoor_navigation \
  > logs/application_build.log 2>&1
