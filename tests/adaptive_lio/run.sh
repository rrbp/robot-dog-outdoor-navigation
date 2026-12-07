#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=4
bag=tests/output/lite3_300s_input/bag
base=tests/output/adaptive_lio
config=third_party/fast_livo/config/jt128_lio.yaml
mkdir -p "$base"

# Track only this runner's separately-created sessions. Never stop a ROS daemon.
owned=()
cleanup() {
  for pid in "${owned[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${owned[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
for mode in fixed adaptive; do
  export LIO_RUN_OUTPUT="$PWD/$base/$mode"
  mkdir -p "$LIO_RUN_OUTPUT"
  cp "$config" "$LIO_RUN_OUTPUT/parameters.yaml"
  enabled=false
  if [ "$mode" = adaptive ]; then enabled=true; fi
  args=(install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args --params-file "$config"
        -p use_sim_time:=true -p preprocess.adaptive_enabled:="$enabled"
        -p preprocess.adaptive_target_points_per_second:=60000.0 -p preprocess.adaptive_max_leaf:=0.5)
  printf '%q ' "${args[@]}" > "$LIO_RUN_OUTPUT/command.txt"
  printf '\n' >> "$LIO_RUN_OUTPUT/command.txt"
  git -C third_party/fast_livo rev-parse HEAD > "$LIO_RUN_OUTPUT/source_head.txt"
  git -C third_party/fast_livo diff > "$LIO_RUN_OUTPUT/source.patch"
  sha256sum install/fast_livo/lib/fast_livo/fastlivo_mapping "$config" > "$LIO_RUN_OUTPUT/fingerprints.txt"
  ldd install/fast_livo/lib/fast_livo/fastlivo_mapping > "$LIO_RUN_OUTPUT/linked_libraries.txt"
  ldd install/fast_livo/lib/fast_livo/fastlivo_mapping | awk '/=> \/.*(fast|lio)/ {print $3}' | xargs -r sha256sum >> "$LIO_RUN_OUTPUT/fingerprints.txt"
  printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s OMP_NUM_THREADS=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" "$OMP_NUM_THREADS" > "$LIO_RUN_OUTPUT/environment.txt"
  setsid "${args[@]}" > "$LIO_RUN_OUTPUT/lio.log" 2>&1 &
  lio=$!; owned+=("$lio")
  setsid python3 tests/adaptive_lio/probe.py > "$LIO_RUN_OUTPUT/probe.log" 2>&1 &
  probe=$!; owned+=("$probe")
  printf 'lio=%s\nprobe=%s\n' "$lio" "$probe" > "$LIO_RUN_OUTPUT/pids.txt"
  # Startup observation is not an input/output acceptance gate.
  sleep 4
  taskset -pc "$lio" > "$LIO_RUN_OUTPUT/affinity.txt"
  printf 'wall_ns,pid,elapsed_s,rss_kib,vsz_kib,cpu_percent,threads,cpu\n' > "$LIO_RUN_OUTPUT/process.csv"
  setsid bash -c 'while kill -0 "$1" 2>/dev/null; do printf "%s," "$(date +%s%N)"; ps -p "$1" -o pid=,etimes=,rss=,vsz=,pcpu=,nlwp=,psr= | xargs | tr " " ","; sleep 1; done' _ "$lio" >> "$LIO_RUN_OUTPUT/process.csv" &
  monitor=$!; owned+=("$monitor")
  date +%s%N > "$LIO_RUN_OUTPUT/play_start_wall_ns.txt"
  setsid ros2 bag play "$bag" --clock --rate 1 --topics /sensors/lidar/points /sensors/imu/data > "$LIO_RUN_OUTPUT/bag_play.log" 2>&1 &
  player=$!; owned+=("$player")
  printf 'player=%s\nmonitor=%s\n' "$player" "$monitor" >> "$LIO_RUN_OUTPUT/pids.txt"
  set +e
  wait "$player"; result=$?
  set -e
  owned=("$lio" "$probe" "$monitor")
  printf '%s\n' "$result" > "$LIO_RUN_OUTPUT/player_exit_code.txt"
  date +%s%N > "$LIO_RUN_OUTPUT/play_end_wall_ns.txt"
  # A bounded collection tail, not proof that LIO consumed the full recording.
  sleep 20
  date +%s%N > "$LIO_RUN_OUTPUT/drain_end_wall_ns.txt"
  kill -USR1 "$probe"
  wait "$probe"
  owned=("$lio" "$monitor")
  cleanup
  owned=()
done
