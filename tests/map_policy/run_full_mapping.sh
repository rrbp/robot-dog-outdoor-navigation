#!/usr/bin/env bash
set -e
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=4
export MAP_RUN_OUTPUT="$PWD/maps/lite3_480s_stride4"
export LIO_RUN_OUTPUT="$MAP_RUN_OUTPUT"
out="$MAP_RUN_OUTPUT"
mkdir -p "$out/localization" "$out/config"
cp application/config/rtabmap_b.yaml "$out/rtabmap.yaml"
cp application/config/rtabmap_b.yaml "$out/config/rtabmap_b.yaml"
cp application/config/nav_grid.yaml "$out/config/nav_grid.yaml"
: > "$out/process_exit_codes.csv"
cp third_party/fast_livo/config/jt128_lio.yaml "$out/lio_parameters.yaml"
sha256sum install/fast_livo/lib/fast_livo/fastlivo_mapping application/config/rtabmap_b.yaml third_party/fast_livo/config/jt128_lio.yaml maps/lite3_480s_b/localization/extrinsics.yaml build/native_navigation/export_optimized_graph > "$out/fingerprints.txt"
git -C third_party/fast_livo rev-parse HEAD > "$out/source_head.txt"
date +%s%N > "$out/run_start_wall_ns.txt"
setsid taskset -c 4-11 tegrastats --interval 1000 > "$out/tegrastats.log" 2>&1 &
boardmonitor=$!
owned=("$boardmonitor")
finish() {
 result=$?; trap - EXIT; set +e
 kill -USR1 "$probe" "$lprobe" 2>/dev/null
 wait "$probe"; wait "$lprobe"
 kill -TERM -- "-$player" "-$monitor" "-$boardmonitor" 2>/dev/null
 for pid in "${owned[@]}"; do kill -INT -- "-$pid" 2>/dev/null; done
 for pid in "${owned[@]}"; do wait "$pid"; printf '%s,%s\n' "$pid" "$?" >> "$out/process_exit_codes.csv"; done
 printf '%s\n' "$result" > "$out/exit_code.txt"
 date +%s%N > "$out/run_end_wall_ns.txt"
 exit "$result"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid taskset -c 4-11 ros2 launch outdoor_navigation system.launch.py mode:=mapping lio:=false database_path:="$out/localization/rtabmap.db" rtabmap_config:="$out/rtabmap.yaml" extrinsics:="$PWD/maps/lite3_480s_b/localization/extrinsics.yaml" elevation:=false semantics:=false annotations:=false rviz:=false navigation_outputs:=false use_sim_time:=true > "$out/system.log" 2>&1 &
system=$!; owned+=("$system")
setsid taskset -c 0-3 install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args --params-file "$out/lio_parameters.yaml" -p use_sim_time:=true -p imu.imu_int_frame:=400 -p local_map.lru_enabled:=true -p local_map.lru_capacity:=60000 > "$out/lio.log" 2>&1 &
lio=$!; owned+=("$lio")
setsid taskset -c 4-11 python3 tests/map_replay_probe.py --ros-args -p use_sim_time:=true > "$out/probe.log" 2>&1 &
probe=$!; owned+=("$probe")
setsid taskset -c 4-11 python3 tests/map_policy/probe.py > "$out/lio_probe.log" 2>&1 &
lprobe=$!; owned+=("$lprobe")
printf 'runner=%s\nsystem=%s\nlio=%s\nprobe=%s\nlio_probe=%s\nboardmonitor=%s\n' "$$" "$system" "$lio" "$probe" "$lprobe" "$boardmonitor" > "$out/pids.txt"
sleep 8
taskset -pc "$lio" > "$out/affinity.txt"
ros2 param dump /rtabmap/rtabmap > "$out/parameters.yaml"
ros2 param dump /laserMapping > "$out/lio_effective_parameters.yaml"
ros2 node info /rtabmap/rtabmap > "$out/rtabmap_node_info.txt"
ros2 topic info /rtabmap/rgbd_image --verbose > "$out/rgbd_input_endpoints.txt"
ps -eo pid,ppid,pgid,args > "$out/process_start.txt"
printf 'wall_ns,pid,ppid,pgid,elapsed_s,rss_kib,vsz_kib,cpu_percent,threads,cpu,command\n' > "$out/process.csv"
setsid taskset -c 4-11 bash -c 'while kill -0 "$1" 2>/dev/null; do ps -eo pid=,ppid=,pgid=,etimes=,rss=,vsz=,pcpu=,nlwp=,psr=,comm= | awk -v now="$(date +%s%N)" -v a="$1" -v b="$2" '\''$3==a || $3==b {gsub(/^ +/, ""); gsub(/ +/, ","); print now "," $0}'\''; sleep 1; done' _ "$lio" "$system" >> "$out/process.csv" &
monitor=$!; owned+=("$monitor")
date +%s%N > "$out/play_start_wall_ns.txt"
setsid taskset -c 4-11 ros2 bag play tests/output/lite3_480s_input/bag --clock --rate 1.0 --wait-for-all-acked 5000 --topics /sensors/lidar/points /sensors/imu/data /camera/color/image_raw /camera/aligned_depth_to_color/image_raw /camera/color/camera_info > "$out/bag_play.log" 2>&1 &
player=$!; owned+=("$player")
printf 'player=%s\nmonitor=%s\n' "$player" "$monitor" >> "$out/pids.txt"
set +e
wait "$player"; result=$?
set -e
printf '%s\n' "$result" > "$out/player_exit_code.txt"
owned=("$system" "$lio" "$probe" "$lprobe" "$monitor" "$boardmonitor")
date +%s%N > "$out/play_end_wall_ns.txt"
sleep 60
ros2 service call /rtabmap/rtabmap/pause std_srvs/srv/Empty '{}' > "$out/pause.log" 2>&1
date +%s%N > "$out/drain_end_wall_ns.txt"
kill -USR1 "$probe" "$lprobe"
wait "$probe"; printf '%s,0\n' "$probe" >> "$out/process_exit_codes.csv"
wait "$lprobe"; printf '%s,0\n' "$lprobe" >> "$out/process_exit_codes.csv"
owned=("$system" "$lio" "$monitor" "$boardmonitor")
kill -INT -- "-$system"
set +e
wait "$system"; printf '%s,%s\n' "$system" "$?" >> "$out/process_exit_codes.csv"
set -e
owned=("$lio" "$monitor" "$boardmonitor")
build/native_navigation/export_optimized_graph "$out/localization/rtabmap.db" "$out/localization" > "$out/graph_export.log" 2>&1
