#!/usr/bin/env bash
# One shared observation database; all terrain variants reuse the same final graph.
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=80 ROS_LOCALHOST_ONLY=1
# The historical shared path now aliases the formal map. New trials write here.
export MAP_RUN_OUTPUT="$PWD/tests/output/terrain_sampling/acquisition_run"
mkdir -p "$MAP_RUN_OUTPUT"
python3 - <<'PY'
from pathlib import Path
import json
import yaml
root = Path('/home/zhaolab/outdoor_navigation')
output = root / 'tests/output/terrain_sampling/acquisition_run'
config = yaml.safe_load((root / 'application/config/rtabmap.yaml').read_text())
changes = {'Rtabmap/CreateIntermediateNodes': 'true', 'Mem/IntermediateNodeDataKept': 'true',
           'Mem/BinDataKept': 'true', 'RGBD/CreateOccupancyGrid': 'false', 'Grid/DepthDecimation': '4'}
config['/rtabmap/rtabmap']['ros__parameters'].update(changes)
(output / 'rtabmap.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
(output / 'acquisition.json').write_text(json.dumps({
    'input_bag': str(root / 'tests/output/lite3_480s_input/bag'), 'duration_s': 482,
    'playback_rate': 0.25, 'drain_s': 30, 'imu_initialization_samples': 400,
    'rtabmap_overrides': changes, 'normal_visual_settings': 'unchanged from application/config/rtabmap.yaml',
    'scope': 'LIO + RTAB only; no GPU local map, semantic model, annotations or motion; terrain is regenerated offline',
    'variants': {'depth_full': {'depth_decimation': 1, 'pcl_resolution_m': 0.1},
                 'grid_coarse': {'depth_decimation': 4, 'pcl_resolution_m': 0.3},
                 'matched_control': {'depth_decimation': 4, 'pcl_resolution_m': 0.1}}
}, indent=2))
PY
setsid ros2 launch outdoor_navigation system.launch.py mode:=mapping \
  database_path:="$MAP_RUN_OUTPUT/rtabmap.db" rtabmap_config:="$MAP_RUN_OUTPUT/rtabmap.yaml" \
  extrinsics:="$PWD/tests/output/calibration_candidates/candidate_initial.yaml" \
  imu_init_samples:=400 elevation:=false semantics:=false annotations:=false rviz:=false use_sim_time:=true \
  > "$MAP_RUN_OUTPUT/system.log" 2>&1 &
system_pid=$!
python3 tests/map_replay_probe.py --ros-args -p use_sim_time:=true > "$MAP_RUN_OUTPUT/probe.log" 2>&1 &
probe_pid=$!
printf 'runner=%s\nsystem=%s\nprobe=%s\n' "$$" "$system_pid" "$probe_pid" > "$MAP_RUN_OUTPUT/pids.txt"
finish() {
  result=$?
  trap - EXIT
  set +e
  kill -USR1 "$probe_pid"
  wait "$probe_pid"
  kill -INT -- "-$system_pid"
  wait "$system_pid"
  printf '%s\n' "$result" > "$MAP_RUN_OUTPUT/exit_code.txt"
  exit "$result"
}
trap finish EXIT
sleep 8
timeout 20 ros2 param dump /rtabmap/rtabmap > "$MAP_RUN_OUTPUT/parameters.yaml" 2>&1
timeout 20 ros2 param get /laserMapping imu.imu_int_frame > "$MAP_RUN_OUTPUT/imu_initialization.txt" 2>&1
ros2 bag play tests/output/lite3_480s_input/bag --clock --rate 0.25 --start-offset 0 --playback-duration 482 \
  --wait-for-all-acked 5000 --topics /sensors/lidar/points /sensors/imu/data /camera/color/image_raw \
    /camera/aligned_depth_to_color/image_raw /camera/color/camera_info > "$MAP_RUN_OUTPUT/bag_play.log" 2>&1
sleep 30
timeout 20 ros2 service call /rtabmap/rtabmap/pause std_srvs/srv/Empty '{}' > "$MAP_RUN_OUTPUT/pause.log" 2>&1
printf 'Shared observation acquisition complete; close the owned processes without freezing or backing up.\n'
