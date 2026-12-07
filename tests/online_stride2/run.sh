#!/usr/bin/env bash
set -eo pipefail
cd /home/zhaolab/outdoor_navigation
source application/scripts/field_env.sh
export ROS_DOMAIN_ID="${ONLINE_ROS_DOMAIN_ID:-108}" OMP_NUM_THREADS=4
export ONLINE_STRIDE_OUT="${ONLINE_STRIDE_OUT:-$PWD/tests/output/online_stride2_480}"
out="$ONLINE_STRIDE_OUT"
src="$PWD/tests/online_stride2"
reference="$PWD/maps/lite3_480s_stride4"
bag="$PWD/tests/output/lite3_480s_input/bag"
mkdir -p "$out/localization"

# Pin C's map parameters, preserve the local 5 cm grid, and scope the 30 cm
# constructor argument to this RTAB process (no changes to installed ROS).
python3 - "$reference" "$out" <<'PY'
from pathlib import Path
import sys
import yaml

ref, out = map(Path, sys.argv[1:])
nav = yaml.safe_load((ref / 'config/nav_grid.yaml').read_text())
nav['local_grid']['Grid/DepthDecimation'] = '2'
(out / 'nav_grid_config.yaml').write_text(yaml.safe_dump(nav, sort_keys=False))
rtab = yaml.safe_load((ref / 'config/rtabmap_b.yaml').read_text())
params = rtab['/rtabmap/rtabmap']['ros__parameters']
params.update(nav['local_grid'])
params.update({k: v for k, v in nav['global_grid'].items() if k != 'Grid/CellSize'})
(out / 'rtabmap.yaml').write_text(yaml.safe_dump(rtab, sort_keys=False))
share = Path('install/outdoor_navigation/share/outdoor_navigation/launch')
system = (share / 'system.launch.py').read_text()
system = system.replace('str(share / "launch/mapping.launch.py")', 'str(Path(__file__).with_name("mapping.launch.py"))')
mapping = (share / 'mapping.launch.py').read_text()
key = 'package="rtabmap_slam", executable="rtabmap", name="rtabmap", namespace="rtabmap",'
mapping = mapping.replace(key, key + '\n            additional_env={"LD_PRELOAD": ' + repr(str(out / 'global_cell.so')) + '},')
(out / 'system.launch.py').write_text(system)
(out / 'mapping.launch.py').write_text(mapping)
PY
if [[ -n "${ONLINE_EXTRA_SHIM_BUILD:-}" ]]; then
  bash "$ONLINE_EXTRA_SHIM_BUILD" "$src/global_cell.cpp" "$out/global_cell.so"
else
  g++ -O2 -std=c++17 -fPIC -shared "$src/global_cell.cpp" -o "$out/global_cell.so" -ldl
fi
{
  date -uIs
  free -m
  uptime
  stat -c '%n %s %Y %i' "$reference/localization/rtabmap.db" "$bag/bag_0.db3"
  sha256sum "$reference"/{map_meta.yaml,nav_grid.pgm,annotations/annotations.yaml,config/rtabmap_b.yaml,config/nav_grid.yaml}
  sha256sum install/fast_livo/lib/fast_livo/fastlivo_mapping third_party/fast_livo/config/jt128_lio.yaml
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

setsid taskset -c 4-11 ros2 launch "$out/system.launch.py" mode:=mapping lio:=false \
  database_path:="$out/localization/rtabmap.db" rtabmap_config:="$out/rtabmap.yaml" \
  extrinsics:="$reference/localization/extrinsics.yaml" elevation:=false semantics:=false \
  annotations:=false rviz:=false navigation_outputs:=false use_sim_time:=true > "$out/system.log" 2>&1 &
slam=$!; owned+=("$slam")
setsid taskset -c 0-3 install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args \
  --params-file third_party/fast_livo/config/jt128_lio.yaml \
  -p use_sim_time:=true -p imu.imu_int_frame:=400 > "$out/lio.log" 2>&1 &
lio=$!; owned+=("$lio")
setsid taskset -c 4-11 python3 "$src/probe.py" > "$out/probe.log" 2>&1 &
probe=$!; owned+=("$probe")
printf 'runner=%s\nslam=%s\nlio=%s\nprobe=%s\n' "$$" "$slam" "$lio" "$probe" > "$out/pids.txt"

# Wait for the diagnostic subscriber and native grid constructor before play.
timeout 30s bash -c 'until [ -f "$1/probe_ready" ] && grep -q "ONLINE_STRIDE2" "$1/system.log"; do sleep .25; done' _ "$out"
sleep 2
date +%s%N > "$out/play_start_ns"
setsid taskset -c 4-11 timeout --foreground -s INT 600s ros2 bag play "$bag" --clock --rate 1.0 \
  --playback-duration 480 --wait-for-all-acked 5000 --topics \
  /sensors/lidar/points /sensors/imu/data /camera/color/image_raw \
  /camera/aligned_depth_to_color/image_raw /camera/color/camera_info > "$out/player.log" 2>&1 &
player=$!; owned+=("$player")
printf 'player=%s\n' "$player" >> "$out/pids.txt"
setsid bash -c 'while kill -0 "$1" 2>/dev/null; do printf "%s\n" "$(date +%s%N)"; ps -eo pgid,pid,comm,rss,%cpu --no-headers | awk -v a="$1" -v b="$2" -v c="$3" -v d="$4" "\$1==a || \$1==b || \$1==c || \$1==d"; sleep 1; done' \
  _ "$slam" "$lio" "$probe" "$player" > "$out/process.log" &
monitor=$!; owned+=("$monitor")
wait "$player"
date +%s%N > "$out/play_end_ns"
owned=("$slam" "$lio" "$probe" "$monitor")
sleep "${ONLINE_DRAIN_SECONDS:-15}"
date +%s%N > "$out/drain_end_ns"
kill -USR1 "$probe"
wait "$probe"
owned=("$slam" "$lio" "$monitor")
kill -INT -- "-$slam"
wait "$slam" || true
owned=("$lio" "$monitor")
{
  stat -c '%n %s %Y %i' "$reference/localization/rtabmap.db" "$bag/bag_0.db3"
  sha256sum "$reference"/{map_meta.yaml,nav_grid.pgm,annotations/annotations.yaml,config/rtabmap_b.yaml,config/nav_grid.yaml}
} > "$out/reference_after.txt"
