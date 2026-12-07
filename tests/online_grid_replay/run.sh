#!/usr/bin/env bash
# Replay recorded sensors through the workbench's real LIO/RTAB entry points.
set -eo pipefail
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
export ROS_DOMAIN_ID=119 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OMP_NUM_THREADS=4
unset ROS_LOCALHOST_ONLY
export ONLINE_STRIDE_OUT="$PWD/tests/output/online_grid_replay_480"
export ONLINE_MAP_TOPIC=/rtabmap/navigation_grid
out="$ONLINE_STRIDE_OUT"
reference="$PWD/maps/lite3_480s_stride4"
bag="$PWD/tests/output/lite3_480s_input/bag"
launch="$PWD/application/web_console/console_session.launch.py"
test ! -e "$out"
mkdir -p "$out/config" "$out/localization"
export ROS_LOG_DIR="$out/ros"

# Same settings composition as Workflow._start_mapping, without registering a map.
python3 - "$reference" "$out" "$bag" <<'PY'
from pathlib import Path
import json, shutil, sys, yaml
reference, out, bag = map(Path, sys.argv[1:])
meta = yaml.safe_load((reference / 'map_meta.yaml').read_text())
shutil.copyfile(reference / meta['extrinsics'], out / 'localization/extrinsics.yaml')
rtab = yaml.safe_load((reference / meta['rtabmap_config']).read_text())
nav = yaml.safe_load((reference / meta['nav_grid_config']).read_text())
nav['local_grid']['Grid/DepthDecimation'] = '2'
params = rtab['/rtabmap/rtabmap']['ros__parameters']
params.update({'Grid/DepthDecimation': '2', 'Rtabmap/CreateIntermediateNodes': 'true',
               'Mem/IntermediateNodeDataKept': 'true'})
(out / 'config/rtabmap_b.yaml').write_text(yaml.safe_dump(rtab))
(out / 'config/nav_grid.yaml').write_text(yaml.safe_dump(nav))
params.update(nav['local_grid'])
params.update({k: v for k, v in nav['global_grid'].items() if k.startswith('GridGlobal/')})
params.update({'RGBD/CreateOccupancyGrid': 'false',
               'navigation_grid_config': str(out / 'config/nav_grid.yaml'),
               'navigation_grid_output': str(out)})
(out / 'config/rtabmap_online.yaml').write_text(yaml.safe_dump(rtab))
input_meta = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
(out / 'source_start_ns').write_text(str(input_meta['starting_time']['nanoseconds_since_epoch']))
(out / 'run_config.json').write_text(json.dumps(dict(
    bag=str(bag), reference=str(reference), playback_rate=1.0, imu_init_samples=500,
    ros_domain=119, cpu_affinity='all online CPUs; no taskset partition',
    omp_threads=4, input_duration_s=input_meta['duration']['nanoseconds']/1e9,
    scope='LIO, RGB-D sync, RTAB, online formal grid, finalization; no sensors, motion or web server'), indent=2))
PY
export ONLINE_SOURCE_START_NS="$(cat "$out/source_start_ns")"
{
  date -uIs; uptime; free -m
  sha256sum install/fast_livo/lib/fast_livo/fastlivo_mapping \
    install/online_mapping/rtabmap_slam/lib/librtabmap_slam_plugins.so \
    third_party/fast_livo/config/jt128_lio.yaml application/native_nav/online_navigation_map.cpp
  stat -c '%n %s %Y %i' "$bag/bag_0.db3" "$reference/localization/rtabmap.db"
  sha256sum "$reference"/{map_meta.yaml,nav_grid.pgm,annotations/annotations.yaml}
} > "$out/preflight.txt"

owned=()
finish() {
  result=$?
  trap - EXIT
  for pid in "${owned[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  for pid in "${owned[@]}"; do wait "$pid" || true; done
  printf '%s\n' "$result" > "$out/exit_code.txt"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid ros2 launch --noninteractive "$launch" workspace:="$PWD" group:=odometry \
  use_sim_time:=true imu_init_samples:=500 extrinsics:="$out/localization/extrinsics.yaml" \
  > "$out/lio.log" 2>&1 &
lio=$!; owned+=("$lio")
setsid bash -c 'source install/online_mapping/local_setup.bash; exec ros2 launch --noninteractive "$@"' _ \
  "$launch" workspace:="$PWD" group:=rtab mode:=mapping use_sim_time:=true \
  database_path:="$out/localization/rtabmap.db" rtabmap_config:="$out/config/rtabmap_online.yaml" \
  map_version:=online_grid_replay_480 output_dir:="$out" > "$out/system.log" 2>&1 &
slam=$!; owned+=("$slam")
setsid python3 tests/online_stride2/probe.py > "$out/probe.log" 2>&1 &
probe=$!; owned+=("$probe")
printf 'runner=%s\nslam=%s\nlio=%s\nprobe=%s\n' "$$" "$slam" "$lio" "$probe" > "$out/pids.txt"
timeout 45s bash -c 'until test -f "$1/probe_ready"; do sleep .25; done' _ "$out"
sleep 2
date +%s%N > "$out/play_start_ns"
setsid timeout --foreground -s INT 650s ros2 bag play "$bag" --clock --rate 1.0 \
  --disable-keyboard-controls --wait-for-all-acked 5000 --topics \
  /sensors/lidar/points /sensors/imu/data /camera/color/image_raw \
  /camera/aligned_depth_to_color/image_raw /camera/color/camera_info > "$out/player.log" 2>&1 &
player=$!; owned+=("$player")
printf 'player=%s\n' "$player" >> "$out/pids.txt"
setsid bash -c 'while kill -0 "$1" 2>/dev/null; do date +%s%N; ps -eo pgid,pid,comm,rss,%cpu --no-headers | awk -v a="$1" -v b="$2" -v c="$3" -v d="$4" '\''$1==a || $1==b || $1==c || $1==d'\''; grep "^cpu " /proc/stat; sleep 1; done' \
  _ "$slam" "$lio" "$probe" "$player" > "$out/process.log" &
monitor=$!; owned+=("$monitor")
wait "$player"
date +%s%N > "$out/play_end_ns"
owned=("$slam" "$lio" "$probe" "$monitor")
sleep 15
date +%s%N > "$out/drain_end_ns"
timeout 240s ros2 service call /rtabmap/finalize_navigation_grid std_srvs/srv/Trigger '{}' \
  > "$out/finalize_service.log" 2>&1
grep -q 'success=True' "$out/finalize_service.log"
date +%s%N > "$out/finalize_end_ns"
sleep 2
kill -USR1 "$probe"; wait "$probe"
owned=("$slam" "$lio" "$monitor")
# A nohup/background shell can leave its launch supervisor ignoring SIGINT.
# Signal the owned ROS node group; verify successful flushing below.
date +%s%N > "$out/shutdown_signal_ns"
kill -INT -- "-$slam"
wait "$slam" || true
owned=("$lio" "$monitor")
date +%s%N > "$out/close_end_ns"
grep -q 'Saving database/long-term memory...done!' "$out/system.log"
! grep -Eq 'double free|corruption|exit code -6' "$out/system.log"
python3 - "$out/localization/rtabmap.db" <<'PY'
import sqlite3, sys
with sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True) as db:
    result = db.execute('PRAGMA quick_check').fetchall()
    print('SQLite quick_check:', result, flush=True)
    assert result == [('ok',)]
PY
python3 application/scripts/finalize_navigation_map.py "$out/localization" "$out" build/native_navigation/bind_nav_graph \
  > "$out/package.log" 2>&1
{
  stat -c '%n %s %Y %i' "$bag/bag_0.db3" "$reference/localization/rtabmap.db"
  sha256sum "$reference"/{map_meta.yaml,nav_grid.pgm,annotations/annotations.yaml}
} > "$out/reference_after.txt"
