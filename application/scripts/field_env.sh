#!/usr/bin/env bash
# Source in each field-test terminal so publishers and the session share a ROS domain.
source /opt/ros/jazzy/setup.bash
source /home/zhaolab/outdoor_navigation/navigation_agent/install/setup.bash
source /home/zhaolab/outdoor_navigation/install/setup.bash
if [[ -f /home/zhaolab/outdoor_navigation/install/btc_slam/local_setup.bash ]]; then
    source /home/zhaolab/outdoor_navigation/install/btc_slam/local_setup.bash
elif [[ -d /home/zhaolab/outdoor_navigation/install/btc_slam ]]; then
    export AMENT_PREFIX_PATH="/home/zhaolab/outdoor_navigation/install/btc_slam:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="/home/zhaolab/outdoor_navigation/install/btc_slam/lib:${LD_LIBRARY_PATH:-}"
fi
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1

# Shared-memory transport sized for multi-MiB RGB-D/LiDAR samples. The same
# participant profile applies to launch children, recorder and field terminals.
# Keep endpoint QoS/history/publication behavior under existing ROS/RMW defaults.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/zhaolab/outdoor_navigation/application/config/field_fastdds.xml
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
