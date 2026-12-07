#!/usr/bin/env bash
set -eo pipefail
cd /home/zhaolab/outdoor_navigation
# ROS setup scripts intentionally inspect optional, potentially unset variables.
set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-73} ROS_LOCALHOST_ONLY=1
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}
export LIO_DATASET=${LIO_DATASET:-/home/zhaolab/Data/benchmark_data/20261113_104031_698724_outdoor_walk}
export LIO_RUN_OUTPUT=${LIO_RUN_OUTPUT:-$PWD/tests/output/raw_lio_$(date -u +%Y%m%d_%H%M%S)}
export LIO_PLAY_RATE=${LIO_PLAY_RATE:-1}
export LIO_REPLAY_UDP_PORT=${LIO_REPLAY_UDP_PORT:-23680}
export LIO_DRAIN_SECONDS=${LIO_DRAIN_SECONDS:-20}
if [[ -n ${LIO_BAG_PATH:-} ]]; then
  echo 'This entry now consumes LIO_DATASET raw PCAP/IMU, not LIO_BAG_PATH.' >&2
  exit 2
fi
if [[ $ROS_DOMAIN_ID == 0 || $LIO_REPLAY_UDP_PORT == 2368 ]]; then
  echo 'Use an isolated ROS domain and replay UDP port, not the live endpoints.' >&2
  exit 2
fi
if [[ -n $(ss -H -lun "sport = :$LIO_REPLAY_UDP_PORT") ]]; then
  echo "Replay UDP port $LIO_REPLAY_UDP_PORT is already in use." >&2
  exit 2
fi
mkdir -p "$LIO_RUN_OUTPUT"
lio_params=third_party/fast_livo/config/jt128_lio.yaml
cp "$lio_params" "$LIO_RUN_OUTPUT/parameters.yaml"
if [[ -n ${LIO_MAX_ITERATIONS:-}${LIO_POINT_STRIDE:-}${LIO_TARGET_POINTS_PER_SECOND:-}${LIO_HIGH_CROP_ENABLED:-}${LIO_HIGH_CROP_MIN_Z:-}${LIO_HIGH_CROP_MIN_ELEVATION_DEG:-} ]]; then
  cp "$lio_params" "$LIO_RUN_OUTPUT/effective_parameters.yaml"
  lio_params="$LIO_RUN_OUTPUT/effective_parameters.yaml"
  if [[ -n ${LIO_MAX_ITERATIONS:-} ]]; then
    sed -i -E "/^    lio:$/,/^    [^ ]/s/^(      max_iterations: )[0-9]+$/\1${LIO_MAX_ITERATIONS}/" "$lio_params"
  fi
  if [[ -n ${LIO_POINT_STRIDE:-} ]]; then
    sed -i -E "/^    preprocess:$/,/^    [^ ]/s/^(      point_filter_num: )[0-9]+$/\1${LIO_POINT_STRIDE}/" "$lio_params"
  fi
  if [[ -n ${LIO_TARGET_POINTS_PER_SECOND:-} ]]; then
    sed -i -E "/^    preprocess:$/,/^    [^ ]/s/^(      adaptive_target_points_per_second: )[0-9.]+$/\1${LIO_TARGET_POINTS_PER_SECOND}/" "$lio_params"
  fi
  if [[ -n ${LIO_HIGH_CROP_ENABLED:-} ]]; then
    sed -i -E "/^    preprocess:$/,/^    [^ ]/s/^(      high_crop_enabled: )(true|false)$/\1${LIO_HIGH_CROP_ENABLED}/" "$lio_params"
  fi
  if [[ -n ${LIO_HIGH_CROP_MIN_Z:-} ]]; then
    sed -i -E "/^    preprocess:$/,/^    [^ ]/s/^(      high_crop_min_z: )[0-9.]+$/\1${LIO_HIGH_CROP_MIN_Z}/" "$lio_params"
  fi
  if [[ -n ${LIO_HIGH_CROP_MIN_ELEVATION_DEG:-} ]]; then
    sed -i -E "/^    preprocess:$/,/^    [^ ]/s/^(      high_crop_min_elevation_deg: )[0-9.]+$/\1${LIO_HIGH_CROP_MIN_ELEVATION_DEG}/" "$lio_params"
  fi
fi
lio_pid= lidar_pid= probe_pid= replay_pid=
cleanup() {
  for pid in "$replay_pid" "$lio_pid" "$lidar_pid"; do
    [[ -z $pid ]] || kill -INT "$pid" 2>/dev/null || true
  done
  [[ -z $probe_pid ]] || kill -USR1 "$probe_pid" 2>/dev/null || true
  for pid in "$replay_pid" "$lio_pid" "$lidar_pid" "$probe_pid"; do
    if [[ -n $pid ]]; then
      timeout 20 tail --pid="$pid" -f /dev/null || kill -KILL "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args --params-file "$lio_params" -p use_sim_time:=true > "$LIO_RUN_OUTPUT/lio.log" 2>&1 &
lio_pid=$!
build/native_sensors/nonmotion_lidar_bridge --ros-args \
  -p use_sim_time:=true -p host_ip:=127.0.0.1 -p device_ip:=127.0.0.1 \
  -p udp_port:="$LIO_REPLAY_UDP_PORT" \
  -p correction_file:="$LIO_DATASET/calibration/lidar_angles.csv" \
  -p sdk_log:="$LIO_RUN_OUTPUT/lidar_sdk.log" > "$LIO_RUN_OUTPUT/lidar.log" 2>&1 &
lidar_pid=$!
python3 tests/lio_probe.py > "$LIO_RUN_OUTPUT/probe.log" 2>&1 &
probe_pid=$!
# Startup readiness is not a measurement-quality gate; do not send into an unopened socket.
sleep 3
kill -0 "$lio_pid" "$lidar_pid" "$probe_pid"
if [[ -z $(ss -H -lun "sport = :$LIO_REPLAY_UDP_PORT") ]]; then
  echo 'Native SDK did not open the replay socket; inspect lidar.log.' >&2
  exit 1
fi
python3 -u tests/replay_lio_inputs.py > "$LIO_RUN_OUTPUT/input_replay.log" 2>&1 &
replay_pid=$!
printf 'lio=%s\nlidar=%s\nprobe=%s\nreplay=%s\n' "$lio_pid" "$lidar_pid" "$probe_pid" "$replay_pid" > "$LIO_RUN_OUTPUT/pids.txt"
wait "$replay_pid"
replay_pid=
kill -USR1 "$probe_pid"
wait "$probe_pid"
probe_pid=
ps -p "$lio_pid,$lidar_pid" -o pid,etime,rss,vsz,pcpu,args > "$LIO_RUN_OUTPUT/process_at_end.txt"
echo "Raw-input run ended; inspect $LIO_RUN_OUTPUT (input completion is not trajectory acceptance)."
