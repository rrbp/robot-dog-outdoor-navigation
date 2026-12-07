#!/usr/bin/env bash
# Raw 1x inputs -> production workbench LIO/RTAB -> online formal grid.
set -eo pipefail
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
export ROS_DOMAIN_ID=119 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OMP_NUM_THREADS=4
unset ROS_LOCALHOST_ONLY
export LIO_PLAY_RATE=1 LIO_REPLAY_UDP_PORT=23680 LIO_DRAIN_SECONDS=20
out="$LIO_RUN_OUTPUT"
launch="$PWD/application/web_console/console_session.launch.py"
export ONLINE_STRIDE_OUT="$out/online" ONLINE_MAP_TOPIC=/rtabmap/navigation_grid
export ROS_LOG_DIR="$out/ros"
mkdir -p "$out/config" "$out/localization" "$ONLINE_STRIDE_OUT"
# Do not bypass the application's model/mapping exclusion.
test -z "$(docker ps --filter name=^/dognav-vllm$ --format '{{.Names}}')"
test -z "$(ss -H -ltn 'sport = :8000')"
test -z "$(ss -H -lun "sport = :$LIO_REPLAY_UDP_PORT")"
cp third_party/fast_livo/config/jt128_lio.yaml "$out/parameters.yaml"

python3 - "$out" <<'PY'
from pathlib import Path
import csv, json, os, shutil, sys, yaml
sys.path.insert(0, 'tests')
from replay_lio_inputs import lidar_packets
out = Path(sys.argv[1])
reference = Path('maps/lite3_480s_stride4').resolve()
meta = yaml.safe_load((reference / 'map_meta.yaml').read_text())
shutil.copyfile(reference / meta['extrinsics'], out / 'localization/extrinsics.yaml')
rtab = yaml.safe_load((reference / meta['rtabmap_config']).read_text())
nav = yaml.safe_load((reference / meta['nav_grid_config']).read_text())
# Identical configuration composition to Workflow._start_mapping.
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
dataset = Path(os.environ['LIO_DATASET'])
manifest = json.loads((dataset / 'manifest.json').read_text())
with (dataset / 'imu.csv').open() as stream:
    first = next(csv.DictReader(stream))
packets = lidar_packets(dataset, manifest['config']['lidar_ip'])
start = min(next(packets)[0], int(first['host_rx_utc_ns']))
packets.close()
(out / 'source_start_ns').write_text(str(start))
(out / 'mapping_config.json').write_text(json.dumps(dict(
    reference=str(reference), dataset=str(dataset), rate=1, imu_init_samples=500,
    ros_domain=119, omp_threads=4, cpu_affinity='all online CPUs; no taskset partition',
    model_loaded=False, geometry='live Orbbec SDK AlignFilter + live rectification',
    scope='Raw LIO + RGB-D sync + RTAB + online formal grid + finalization; no sensors/motion/web/model',
    registration='test output only; no existing map replacement'), indent=2) + '\n')
PY
export ONLINE_SOURCE_START_NS="$(cat "$out/source_start_ns")"
{ date -uIs; uptime; free -m; nproc; docker ps --format '{{.Names}} {{.Status}}'; } > "$out/preflight.txt"

owned=()
wait_for_groups() {
  local deadline=$1 pid alive
  shift
  while :; do
    alive=0
    for pid in "$@"; do
      if kill -0 -- "-$pid" 2>/dev/null; then alive=1; fi
    done
    if [[ $alive == 0 ]]; then return 0; fi
    if (( SECONDS >= deadline )); then return 124; fi
    sleep 0.2
  done
}

wait_owned() {
  local grace=$1 pid code result=0
  shift
  # All supplied PIDs were started by this runner with setsid. Wait for their
  # whole groups, including children whose supervisor has already exited.
  if ! wait_for_groups "$((SECONDS + grace))" "$@"; then
    result=124
    echo "Owned shutdown timed out; escalating groups: $*" >&2
    for pid in "$@"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    if ! wait_for_groups "$((SECONDS + 10))" "$@"; then
      for pid in "$@"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
      wait_for_groups "$((SECONDS + 5))" "$@" || echo "Owned groups still present after SIGKILL: $*" >&2
    fi
  fi
  for pid in "$@"; do
    if kill -0 "$pid" 2>/dev/null; then
      result=124
    else
      code=0
      wait "$pid" || code=$?
      echo "Owned process $pid exit=$code" >&2
      if [[ $result == 0 && $code != 0 ]]; then result=$code; fi
    fi
  done
  return "$result"
}

cleanup() {
  result=$?
  trap - EXIT
  for pid in "${owned[@]}"; do
    if [[ $pid == ${camera:-} || $pid == ${replay:-} ]]; then
      kill -TERM -- "-$pid" 2>/dev/null || true
    elif [[ $pid == ${probe:-} || $pid == ${map_probe:-} ]]; then
      kill -USR1 "$pid" 2>/dev/null || true
    elif [[ $pid == ${lio_launch:-} || $pid == ${slam:-} ]]; then
      # Launch forwards shutdown to its nodes; do not also signal the whole group.
      kill -INT "$pid" 2>/dev/null || true
    else
      kill -INT -- "-$pid" 2>/dev/null || true
    fi
  done
  cleanup_result=0
  wait_owned 130 "${owned[@]}" || cleanup_result=$?
  if [[ $result == 0 ]]; then result=$cleanup_result; fi
  printf '%s\n' "$result" > "$out/exit_code.txt"
  exit "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid ros2 launch --noninteractive "$launch" workspace:="$PWD" group:=odometry \
  use_sim_time:=true imu_init_samples:=500 extrinsics:="$out/localization/extrinsics.yaml" \
  > "$out/lio.log" 2>&1 &
lio_launch=$!; owned+=("$lio_launch")
setsid bash -c 'source install/online_mapping/local_setup.bash && exec ros2 launch --noninteractive "$@"' _ \
  "$launch" workspace:="$PWD" group:=rtab mode:=mapping use_sim_time:=true \
  database_path:="$out/localization/rtabmap.db" rtabmap_config:="$out/config/rtabmap_online.yaml" \
  map_version:=raw720_crop8_online output_dir:="$out" \
  process_status_file:="$out/rtab.processes.jsonl" > "$out/system.log" 2>&1 &
slam=$!; owned+=("$slam")
setsid build/native_sensors/nonmotion_lidar_bridge --ros-args \
  -p use_sim_time:=true -p host_ip:=127.0.0.1 -p device_ip:=127.0.0.1 \
  -p udp_port:="$LIO_REPLAY_UDP_PORT" \
  -p correction_file:="$LIO_DATASET/calibration/lidar_angles.csv" \
  -p sdk_log:="$out/lidar_sdk.log" > "$out/lidar.log" 2>&1 &
lidar=$!; owned+=("$lidar")
setsid .venv_camera/bin/python tests/raw_720/replay_rgbd.py > "$out/rgbd.log" 2>&1 &
camera=$!; owned+=("$camera")
setsid python3 tests/online_stride2/probe.py > "$out/online/probe.log" 2>&1 &
map_probe=$!; owned+=("$map_probe")
setsid python3 tests/lio_probe.py > "$out/probe.log" 2>&1 &
probe=$!; owned+=("$probe")
timeout 60 bash -c 'until test -f "$1/online/probe_ready" && test -f "$1/rgbd_ready"; do sleep .2; done' _ "$out"
kill -0 "$lio_launch" "$slam" "$lidar" "$camera" "$probe" "$map_probe"
test -n "$(ss -H -lun "sport = :$LIO_REPLAY_UDP_PORT")"
lio=$(pgrep -P "$lio_launch" -f '/fastlivo_mapping ')
rtab=$(pgrep -P "$slam" -f '/rtabmap_slam/rtabmap ')
printf 'lio=%s\nlio_launch=%s\nslam=%s\nrtab=%s\nlidar=%s\ncamera=%s\nprobe=%s\nmap_probe=%s\n' \
  "$lio" "$lio_launch" "$slam" "$rtab" "$lidar" "$camera" "$probe" "$map_probe" > "$out/pids.txt"
date +%s%N > "$out/play_start_ns"
setsid python3 -u tests/replay_lio_inputs.py > "$out/input_replay.log" 2>&1 &
replay=$!; owned+=("$replay")
printf 'replay=%s\n' "$replay" >> "$out/pids.txt"
# Lifecycle checks only: no source sample/quality admission rule.
camera_done=0
while kill -0 "$replay" 2>/dev/null; do
  kill -0 "$lio_launch" "$slam" "$lidar" "$probe" "$map_probe"
  if [[ $camera_done == 0 ]] && ! kill -0 "$camera" 2>/dev/null; then
    wait "$camera"
    camera_done=1
  fi
  sleep 1
done
wait "$replay"
wait "$camera"
owned=("$lio_launch" "$slam" "$lidar" "$probe" "$map_probe")
date +%s%N > "$out/drain_end_ns"
timeout 240 ros2 service call /rtabmap/finalize_navigation_grid std_srvs/srv/Trigger '{}' \
  > "$out/finalize_service.log" 2>&1
grep -q 'success=True' "$out/finalize_service.log"
date +%s%N > "$out/finalize_end_ns"
sleep 2
kill -USR1 "$probe" "$map_probe"
wait "$probe"; wait "$map_probe"
mv "$out/summary.json" "$out/probe_summary.json"
owned=("$lio_launch" "$slam" "$lidar")
date +%s%N > "$out/shutdown_signal_ns"
kill -INT "$slam"
slam_result=0
wait_owned 130 "$slam" || slam_result=$?
printf '%s\n' "$slam_result" > "$out/slam_exit_code.txt"
# Consume native per-child return codes even when the launch supervisor returns 0.
python3 -m outdoor_navigation.launch_outcome "$out/rtab.processes.jsonl" "$slam_result" \
  > "$out/shutdown_result.json"
owned=("$lio_launch" "$lidar")
date +%s%N > "$out/close_end_ns"
grep -q 'Saving database/long-term memory...done!' "$out/system.log"
python3 - "$out/localization/rtabmap.db" <<'PY'
import sqlite3, sys
with sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True) as db:
    result = db.execute('PRAGMA quick_check').fetchall()
    print('SQLite quick_check:', result, flush=True)
    assert result == [('ok',)]
PY
python3 application/scripts/finalize_navigation_map.py "$out/localization" "$out" build/native_navigation/bind_nav_graph \
  > "$out/package.log" 2>&1
echo 'Raw 720 s online mapping completed; output is a test candidate, not an active map.'
