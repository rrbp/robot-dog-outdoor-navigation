#!/usr/bin/env bash
set -eo pipefail
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
out="$PWD/tests/output/online_stride2_480"
reference="$PWD/maps/lite3_480s_stride4"
control="$out/offline_fixed_c"
# Never compete for resources during the realtime measurement.
timeout 650s bash -c 'until [ -s "$1/exit_code.txt" ]; do sleep 2; done' _ "$out"
test "$(cat "$out/exit_code.txt")" = 0
mkdir -p "$control"
stat -c '%n %s %Y %i' "$reference/localization/rtabmap.db" > "$control/database_before.txt"
# The existing native exporter records steady-clock wall time and getrusage RSS.
OMP_NUM_THREADS=4 taskset -c 0-3 build/native_navigation/export_nav_grid "$out/nav_grid_config.yaml" \
  "$reference/localization/rtabmap.db" "$reference/localization/optimized_poses.txt" "$control" \
  > "$control/export.log" 2>&1
stat -c '%n %s %Y %i' "$reference/localization/rtabmap.db" > "$control/database_after.txt"
python3 tests/online_stride2/analyze.py
printf '0\n' > "$out/control_exit_code.txt"
