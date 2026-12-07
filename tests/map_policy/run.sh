#!/usr/bin/env bash
set -e
# Editable experiment selection. Earlier 300s comparison: lite3_300s_input and MODES=(baseline voxel1 lru).
INPUT=tests/output/lite3_480s_input/bag
OUTPUT_BASE=tests/output/map_policy
MODES=(480s_stride4)
IMU_INIT_FRAMES=400
PLAY_RATE=1.0
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=4
bag="$INPUT"
base="$OUTPUT_BASE"
config=third_party/fast_livo/config/jt128_lio.yaml
mkdir -p "$base"
owned=()
cleanup() {
  for pid in "${owned[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${owned[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
for mode in "${MODES[@]}"; do
  export LIO_RUN_OUTPUT="$PWD/$base/$mode"
  mkdir -p "$LIO_RUN_OUTPUT"
  date +%s%N > "$LIO_RUN_OUTPUT/run_start_wall_ns.txt"
  cp "$config" "$LIO_RUN_OUTPUT/parameters.yaml"
  voxel=0.5; half=100; lru=false; capacity=0
  if [ "$mode" = voxel1 ]; then voxel=1.0; half=50; fi
  if [ "$mode" = lru ]; then
    lru=true
    capacity=$(cat "$base/lru_capacity.txt")
  fi
  if [[ "$mode" = *lru60000 || "$mode" = 480s_stride4 ]]; then lru=true; capacity=60000; fi
  args=(install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args --params-file "$config"
        -p use_sim_time:=true -p imu.imu_int_frame:="$IMU_INIT_FRAMES" -p preprocess.adaptive_enabled:=true
        -p preprocess.adaptive_target_points_per_second:=60000.0 -p preprocess.adaptive_max_leaf:=0.5
        -p lio.voxel_size:="$voxel" -p local_map.half_map_size:="$half" -p local_map.sliding_thresh:=8.0
        -p local_map.lru_enabled:="$lru" -p local_map.lru_capacity:="$capacity")
  if [ "$mode" = 480s_stride4 ]; then args+=(-p preprocess.point_filter_num:=4); fi
  printf '%q ' taskset -c 0-3 "${args[@]}" > "$LIO_RUN_OUTPUT/command.txt"
  printf '\n' >> "$LIO_RUN_OUTPUT/command.txt"
  git -C third_party/fast_livo rev-parse HEAD > "$LIO_RUN_OUTPUT/source_head.txt"
  git -C third_party/fast_livo diff > "$LIO_RUN_OUTPUT/source.patch"
  sha256sum install/fast_livo/lib/fast_livo/fastlivo_mapping "$config" > "$LIO_RUN_OUTPUT/fingerprints.txt"
  ldd install/fast_livo/lib/fast_livo/fastlivo_mapping > "$LIO_RUN_OUTPUT/linked_libraries.txt"
  ldd install/fast_livo/lib/fast_livo/fastlivo_mapping | awk '/=> \/.*(fast|lio)/ {print $3}' | xargs -r sha256sum >> "$LIO_RUN_OUTPUT/fingerprints.txt"
  printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s OMP_NUM_THREADS=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" "$OMP_NUM_THREADS" > "$LIO_RUN_OUTPUT/environment.txt"
  setsid taskset -c 0-3 "${args[@]}" > "$LIO_RUN_OUTPUT/lio.log" 2>&1 &
  lio=$!; owned+=("$lio")
  setsid taskset -c 4-11 python3 tests/map_policy/probe.py > "$LIO_RUN_OUTPUT/probe.log" 2>&1 &
  probe=$!; owned+=("$probe")
  printf 'lio=%s\nprobe=%s\n' "$lio" "$probe" > "$LIO_RUN_OUTPUT/pids.txt"
  sleep 4
  taskset -pc "$lio" > "$LIO_RUN_OUTPUT/affinity.txt"
  printf 'wall_ns,pid,elapsed_s,rss_kib,vsz_kib,cpu_percent,threads,cpu\n' > "$LIO_RUN_OUTPUT/process.csv"
  setsid taskset -c 4-11 bash -c 'while kill -0 "$1" 2>/dev/null; do printf "%s," "$(date +%s%N)"; ps -p "$1" -o pid=,etimes=,rss=,vsz=,pcpu=,nlwp=,psr= | xargs | tr " " ","; sleep 1; done' _ "$lio" >> "$LIO_RUN_OUTPUT/process.csv" &
  monitor=$!; owned+=("$monitor")
  date +%s%N > "$LIO_RUN_OUTPUT/play_start_wall_ns.txt"
  setsid taskset -c 4-11 ros2 bag play "$bag" --clock --rate "$PLAY_RATE" --topics /sensors/lidar/points /sensors/imu/data > "$LIO_RUN_OUTPUT/bag_play.log" 2>&1 &
  player=$!; owned+=("$player")
  printf 'player=%s\nmonitor=%s\n' "$player" "$monitor" >> "$LIO_RUN_OUTPUT/pids.txt"
  set +e
  wait "$player"; result=$?
  set -e
  owned=("$lio" "$probe" "$monitor")
  printf '%s\n' "$result" > "$LIO_RUN_OUTPUT/player_exit_code.txt"
  date +%s%N > "$LIO_RUN_OUTPUT/play_end_wall_ns.txt"
  sleep 20
  date +%s%N > "$LIO_RUN_OUTPUT/drain_end_wall_ns.txt"
  kill -USR1 "$probe"
  wait "$probe"
  owned=("$lio" "$monitor")
  cleanup
  owned=()
  date +%s%N > "$LIO_RUN_OUTPUT/run_end_wall_ns.txt"
  if [ "$mode" = baseline ]; then
    python3 - "$LIO_RUN_OUTPUT/lio.log" "$base/lru_capacity.txt" <<'PY'
import re, sys
from pathlib import Path
roots = [int(x) for x in re.findall(r'\[LIO_MAP\][^\n]*roots_after=(\d+)', Path(sys.argv[1]).read_text())]
Path(sys.argv[2]).write_text(str(max(roots)) + '\n')
PY
  fi
  printf '%s complete %s\n' "$mode" "$(date -Is)" | tee -a "$base/progress.txt"
done

