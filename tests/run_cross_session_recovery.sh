#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source application/scripts/gpu_env.sh
source install/setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
export MAP_RUN_OUTPUT="$PWD/tests/output/cross_session_480map_300query/recovery/run"
reference="$PWD/maps/lite3_480s_frozen"
query="$PWD/tests/output/lite3_300s_input/bag"
mkdir -p "$MAP_RUN_OUTPUT/working"
sha256sum "$reference/rtabmap.db" "$reference/extrinsics.yaml" > "$MAP_RUN_OUTPUT/reference_sha256_before.txt"
cp "$reference/rtabmap.db" "$MAP_RUN_OUTPUT/working/rtabmap.db"
cp application/config/rtabmap.yaml "$MAP_RUN_OUTPUT/rtabmap.yaml"

# Test-only launch snapshots change the RTAB synchronizer capacity, not source-time tolerance.
python3 - <<'PY'
from pathlib import Path
import difflib
import json
import os
root = Path('/home/zhaolab/outdoor_navigation')
output = Path(os.environ['MAP_RUN_OUTPUT'])
mapping = (root / 'application/launch/mapping.launch.py').read_text()
mapping_changed = mapping.replace('directory = Path(__file__).parent.parent',
                                  "directory = Path('/home/zhaolab/outdoor_navigation/application')")
mapping_changed = mapping_changed.replace('"Mem/IncrementalMemory": mapping,',
                                          '"sync_queue_size": 200,\n                "Mem/IncrementalMemory": mapping,')
system = (root / 'application/launch/system.launch.py').read_text()
system_changed = system.replace('str(share / "launch/mapping.launch.py")',
                                repr(str(output / 'mapping.launch.py')))
(output / 'mapping.launch.py').write_text(mapping_changed)
(output / 'system.launch.py').write_text(system_changed)
diff = ''.join(difflib.unified_diff(mapping.splitlines(True), mapping_changed.splitlines(True),
                                  fromfile='application/launch/mapping.launch.py', tofile='recovery/run/mapping.launch.py'))
diff += ''.join(difflib.unified_diff(system.splitlines(True), system_changed.splitlines(True),
                                   fromfile='application/launch/system.launch.py', tofile='recovery/run/system.launch.py'))
(output / 'launch_overlay.diff').write_text(diff)
(output / 'run_provenance.json').write_text(json.dumps({
    'reference': str(root / 'maps/lite3_480s_frozen'), 'query_bag': str(root / 'tests/output/lite3_300s_input/bag'),
    'working_database': str(output / 'working/rtabmap.db'), 'mode': 'localization', 'domain': 79,
    'offset': 0, 'playback_duration': 235, 'rate': 0.5, 'drain_seconds': 30, 'imu_init_samples': 500,
    'only_algorithm_parameter_change': {'rtabmap.sync_queue_size': {'baseline': 50, 'recovery': 200}},
    'topic_queue_size': 50, 'rgbd_sync_approx_sync_max_interval': 0.04,
    'rtab_yaml_approx_sync_max_interval': {'configured': 0.06, 'declared': False,
        'effective': 'not applied; installed CommonDataSubscriber leaves the policy default unbounded interval'},
    'initialpose_supplied': False,
    'trace': 'message headers plus receive ROS clock and wall time; no synchronizer emulation'}, indent=2))
PY
sha256sum tests/run_cross_session_recovery.sh tests/recovery_input_probe.py tests/cross_session_probe.py \
  application/launch/system.launch.py application/launch/mapping.launch.py application/config/rtabmap.yaml \
  "$MAP_RUN_OUTPUT/system.launch.py" "$MAP_RUN_OUTPUT/mapping.launch.py" > "$MAP_RUN_OUTPUT/code_sha256.txt"

setsid ros2 launch "$MAP_RUN_OUTPUT/system.launch.py" mode:=localization \
  database_path:="$MAP_RUN_OUTPUT/working/rtabmap.db" extrinsics:="$reference/extrinsics.yaml" \
  map_version:=lite3_480s_frozen imu_init_samples:=500 elevation:=false semantics:=false annotations:=false \
  rviz:=false use_sim_time:=true > "$MAP_RUN_OUTPUT/system.log" 2>&1 &
system_pid=$!
python3 tests/cross_session_probe.py --ros-args -p use_sim_time:=true > "$MAP_RUN_OUTPUT/probe.log" 2>&1 &
probe_pid=$!
python3 tests/recovery_input_probe.py --ros-args -p use_sim_time:=true > "$MAP_RUN_OUTPUT/input_probe.log" 2>&1 &
input_pid=$!
printf 'runner=%s\nsystem=%s\nprobe=%s\ninput_probe=%s\n' "$$" "$system_pid" "$probe_pid" "$input_pid" > "$MAP_RUN_OUTPUT/pids.txt"
finish() {
  result=$?
  trap - EXIT
  set +e
  kill -USR1 "$probe_pid" "$input_pid"
  wait "$probe_pid"; probe_exit=$?
  wait "$input_pid"; input_exit=$?
  kill -INT -- "-$system_pid"
  wait "$system_pid"; system_exit=$?
  sha256sum "$reference/rtabmap.db" "$reference/extrinsics.yaml" > "$MAP_RUN_OUTPUT/reference_sha256_after.txt"
  printf 'probe_exit=%s\ninput_probe_exit=%s\nsystem_exit=%s\n' "$probe_exit" "$input_exit" "$system_exit" > "$MAP_RUN_OUTPUT/process_exit.txt"
  printf '%s\n' "$result" > "$MAP_RUN_OUTPUT/exit_code.txt"
  exit "$result"
}
trap finish EXIT
sleep 8
for parameter in sync_queue_size topic_queue_size Mem/IncrementalMemory \
  Mem/InitWMWithAllNodes Mem/LocalizationDataSaved RGBD/ProximityBySpace RGBD/LinearUpdate RGBD/AngularUpdate; do
  printf '\n%s\n' "$parameter"
  timeout 15 ros2 param get /rtabmap/rtabmap "$parameter"
done > "$MAP_RUN_OUTPUT/parameters_before.txt" 2>&1
timeout 15 ros2 param get /laserMapping imu.imu_int_frame > "$MAP_RUN_OUTPUT/imu_initialization.txt" 2>&1
timeout 15 ros2 param dump /rtabmap/rtabmap > "$MAP_RUN_OUTPUT/parameters.yaml" 2>&1
timeout 15 ros2 param dump /rtabmap/rgbd_sync > "$MAP_RUN_OUTPUT/rgbd_parameters.yaml" 2>&1

ros2 bag play "$query" --clock --rate 0.5 --start-offset 0 --playback-duration 235 \
  --wait-for-all-acked 5000 --topics /sensors/lidar/points /sensors/imu/data /camera/color/image_raw \
    /camera/aligned_depth_to_color/image_raw /camera/color/camera_info > "$MAP_RUN_OUTPUT/bag_play.log" 2>&1
sleep 30
timeout 15 ros2 service call /rtabmap/rtabmap/pause std_srvs/srv/Empty '{}' > "$MAP_RUN_OUTPUT/pause.log" 2>&1
printf 'Bounded recovery replay and drain complete. Stopping only this run.\n'
