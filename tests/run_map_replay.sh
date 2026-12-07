#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source application/scripts/gpu_env.sh
source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-75} ROS_LOCALHOST_ONLY=1
MAP_BAG=${MAP_BAG:-tests/output/outdoor_walk01_full_v2/bag}
mkdir -p "$MAP_RUN_OUTPUT" "$MAP_DIRECTORY"
cp application/config/rtabmap.yaml "$MAP_RUN_OUTPUT/rtabmap.yaml"
setsid ros2 launch outdoor_navigation system.launch.py mode:="$MAP_MODE" database_path:="$MAP_DIRECTORY/rtabmap.db" \
  extrinsics:=/home/zhaolab/outdoor_navigation/tests/output/calibration_candidates/candidate_initial.yaml \
  map_version:="$MAP_VERSION" imu_init_samples:="${MAP_IMU_INIT_SAMPLES:-500}" \
  elevation:="$MAP_ELEVATION" semantics:="$MAP_SEMANTICS" annotations:=true > "$MAP_RUN_OUTPUT/system.log" 2>&1 &
system_pid=$!
python3 tests/map_replay_probe.py --ros-args -p use_sim_time:=true > "$MAP_RUN_OUTPUT/probe.log" 2>&1 &
probe_pid=$!
printf 'system=%s\nprobe=%s\n' "$system_pid" "$probe_pid" > "$MAP_RUN_OUTPUT/pids.txt"
sleep 6
# The bag also stores a derived depth cloud. Only launch's point_cloud_xyz may
# publish that topic in the integrated run, so playback lists five source topics.
ros2 bag play "$MAP_BAG" --clock --rate "$MAP_RATE" --start-offset "$MAP_OFFSET" --playback-duration "$MAP_DURATION" \
  --wait-for-all-acked 5000 \
  --topics /sensors/lidar/points /sensors/imu/data /camera/color/image_raw /camera/aligned_depth_to_color/image_raw /camera/color/camera_info \
  > "$MAP_RUN_OUTPUT/bag_play.log" 2>&1
sleep "${MAP_DRAIN_SECONDS:-5}"
ros2 service call /rtabmap/rtabmap/pause std_srvs/srv/Empty '{}' > "$MAP_RUN_OUTPUT/pause.log" 2>&1
ros2 service call /rtabmap/rtabmap/backup std_srvs/srv/Empty '{}' > "$MAP_RUN_OUTPUT/backup.log" 2>&1
kill -USR1 "$probe_pid"
wait "$probe_pid"
# Keep this launch alive for requested annotation/export service calls; the caller
# stops only this stored process group after completing its map operations.
printf 'Replay complete; launch process group %s remains for export.\n' "$system_pid"
