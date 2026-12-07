#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source application/scripts/gpu_env.sh
source install/setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
export MAP_RUN_OUTPUT="$PWD/tests/output/cross_session_480map_300query"
reference="$PWD/maps/lite3_480s_frozen"
query="$PWD/tests/output/lite3_300s_input/bag"
working="$MAP_RUN_OUTPUT/working"
mkdir -p "$working"

# The frozen reference and the corrected query bag are read-only inputs.
sha256sum "$reference/rtabmap.db" "$reference/extrinsics.yaml" > "$MAP_RUN_OUTPUT/reference_sha256_before.txt"
cp "$reference/rtabmap.db" "$working/rtabmap.db"
cp "$reference/semantic_keyframes/optimized_poses.json" "$MAP_RUN_OUTPUT/reference_poses.json"
cp application/config/rtabmap.yaml "$MAP_RUN_OUTPUT/rtabmap.yaml"
cp "$query/metadata.yaml" "$MAP_RUN_OUTPUT/query_metadata.yaml"
python3 - <<'PY'
from pathlib import Path
import json
import os
import sqlite3
root = Path('/home/zhaolab/outdoor_navigation')
output = Path(os.environ['MAP_RUN_OUTPUT'])
with sqlite3.connect('file:' + str(root / 'maps/lite3_480s_frozen/rtabmap.db') + '?immutable=1', uri=True) as db:
    nodes = [{'id': row[0], 'stamp': row[1]} for row in db.execute('SELECT id, stamp FROM Node ORDER BY id')]
(output / 'reference_nodes.json').write_text(json.dumps(nodes))
(output / 'run_provenance.json').write_text(json.dumps({
    'reference': str(root / 'maps/lite3_480s_frozen'),
    'query_bag': str(root / 'tests/output/lite3_300s_input/bag'),
    'working_database': str(output / 'working/rtabmap.db'),
    'mode': 'localization', 'domain': 79, 'localhost_only': True,
    'offset': 0, 'playback_duration': 302, 'rate': 0.5, 'drain_seconds': 30,
    'imu_init_samples': 500, 'initialpose_supplied': False,
    'elevation': False, 'semantics': False, 'annotations': False, 'rviz': False}, indent=2))
PY
sha256sum tests/run_cross_session_localization.sh tests/cross_session_probe.py application/launch/system.launch.py \
  application/launch/mapping.launch.py application/outdoor_navigation/localization_state.py \
  application/config/rtabmap.yaml third_party/fast_livo/config/jt128_lio.yaml > "$MAP_RUN_OUTPUT/code_sha256.txt"

# Launch and probe precede the bag. Every stopped group is created by this run.
setsid ros2 launch outdoor_navigation system.launch.py mode:=localization database_path:="$working/rtabmap.db" \
  extrinsics:="$reference/extrinsics.yaml" map_version:=lite3_480s_frozen imu_init_samples:=500 \
  elevation:=false semantics:=false annotations:=false rviz:=false use_sim_time:=true \
  > "$MAP_RUN_OUTPUT/system.log" 2>&1 &
system_pid=$!
python3 tests/cross_session_probe.py --ros-args -p use_sim_time:=true > "$MAP_RUN_OUTPUT/probe.log" 2>&1 &
probe_pid=$!
printf 'runner=%s\nsystem=%s\nprobe=%s\n' "$$" "$system_pid" "$probe_pid" > "$MAP_RUN_OUTPUT/pids.txt"
finish() {
  result=$?
  trap - EXIT
  set +e
  kill -USR1 "$probe_pid"
  wait "$probe_pid"
  probe_exit=$?
  kill -INT -- "-$system_pid"
  wait "$system_pid"
  system_exit=$?
  sha256sum "$reference/rtabmap.db" "$reference/extrinsics.yaml" > "$MAP_RUN_OUTPUT/reference_sha256_after.txt"
  printf 'probe_exit=%s\nsystem_exit=%s\n' "$probe_exit" "$system_exit" > "$MAP_RUN_OUTPUT/process_exit.txt"
  printf '%s\n' "$result" > "$MAP_RUN_OUTPUT/exit_code.txt"
  exit "$result"
}
trap finish EXIT
sleep 8
for parameter in Mem/IncrementalMemory Mem/InitWMWithAllNodes Mem/LocalizationDataSaved RGBD/ProximityBySpace \
  RGBD/LinearUpdate RGBD/AngularUpdate RGBD/LoopClosureIdentityGuess RGBD/MaxLoopClosureDistance \
  RGBD/StartAtOrigin RGBD/OptimizeFromGraphEnd Rtabmap/DetectionRate Reg/Strategy \
  odom_tf_linear_variance odom_tf_angular_variance; do
  printf '\n%s\n' "$parameter"
  timeout 15 ros2 param get /rtabmap/rtabmap "$parameter"
done > "$MAP_RUN_OUTPUT/parameters_before.txt" 2>&1
timeout 15 ros2 param get /laserMapping imu.imu_int_frame > "$MAP_RUN_OUTPUT/imu_initialization.txt" 2>&1
timeout 15 ros2 param dump /rtabmap/rtabmap > "$MAP_RUN_OUTPUT/parameters.yaml" 2>&1

ros2 bag play "$query" --clock --rate 0.5 --start-offset 0 --playback-duration 302 \
  --wait-for-all-acked 5000 \
  --topics /sensors/lidar/points /sensors/imu/data /camera/color/image_raw \
    /camera/aligned_depth_to_color/image_raw /camera/color/camera_info \
  > "$MAP_RUN_OUTPUT/bag_play.log" 2>&1
sleep 30
timeout 15 ros2 service call /rtabmap/rtabmap/pause std_srvs/srv/Empty '{}' > "$MAP_RUN_OUTPUT/pause.log" 2>&1
timeout 15 ros2 param get /rtabmap/rtabmap RGBD/ProximityBySpace > "$MAP_RUN_OUTPUT/proximity_after.txt" 2>&1
printf 'Replay and drain complete. Stopping only this run.\n'
