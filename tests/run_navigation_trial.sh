#!/usr/bin/env bash
# Offline navigation comparison; no replay, database binding or application edits.
set -e
TRIAL=free_support_16_dense_angle45 # height_1m, free_support_16, free_support_16_dense, free_support_16_dense_angle45
WORKSPACE=/home/zhaolab/outdoor_navigation
OUTPUT="$WORKSPACE/tests/output/navigation_obstacles/$TRIAL"
EXPORTER="$WORKSPACE/tests/output/terrain_sampling/native_nav_build/export_nav_grid"

cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash
mkdir -p "$OUTPUT"

# Restrict only this runner and its native child to four currently allowed CPUs.
# Native OpenCV is single-threaded and nested OpenMP teams are disabled too.
CPU_LIST=$(python3 -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0))[:4])))')
export OMP_NUM_THREADS=4 OMP_THREAD_LIMIT=4 OMP_MAX_ACTIVE_LEVELS=1 OMP_DYNAMIC=FALSE
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
taskset -c "$CPU_LIST" python3 - "$WORKSPACE" "$TRIAL" "$EXPORTER" <<'PY'
from pathlib import Path
from datetime import datetime, timezone
import csv
import hashlib
import json
import os
import subprocess
import sys
import time

import yaml

workspace, trial, exporter = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
shared = workspace / 'tests/output/terrain_sampling/shared'
baseline_name = 'free_support_16_dense' if trial == 'free_support_16_dense_angle45' else 'free_support_16'
baseline = workspace / 'tests/output/navigation_obstacles' / baseline_name
output = workspace / 'tests/output/navigation_obstacles' / trial
formal_config = workspace / 'application/config/nav_grid.yaml'
# Each dense comparison inherits its completed baseline with one local change.
source = baseline / 'trial_config.yaml' if trial in ['free_support_16_dense', 'free_support_16_dense_angle45'] else formal_config
overrides = {
    'height_1m': ('local_grid', {'Grid/MaxObstacleHeight': '1.0'}),
    'free_support_16': ('global_grid', {
        'GridGlobal/ProbHit': '0.500001',
        'GridGlobal/ProbMiss': '0.49',
        'GridGlobal/OccupancyThr': '0.35',
    }),
    'free_support_16_dense': ('local_grid', {'Grid/DepthDecimation': '1'}),
    'free_support_16_dense_angle45': ('local_grid', {'Grid/MaxGroundAngle': '45'}),
}
config = yaml.safe_load(source.read_text())
section, parameters = overrides[trial]
diff = [{'section': section, 'parameter': key, 'before': config[section].get(key), 'after': value}
        for key, value in parameters.items() if config[section].get(key) != value]
config[section].update(parameters)
(output / 'trial_config.yaml').write_text(yaml.safe_dump(config, sort_keys=False))

protected = [formal_config, workspace / 'application/config/rtabmap_b.yaml', shared / 'optimized_poses.txt',
             baseline / 'trial_config.yaml', baseline / 'nav_grid.pgm', baseline / 'nav_grid.yaml', exporter]
protected += [workspace / 'tests/output/terrain_sampling/grid_coarse/navigation' / name
              for name in ['nav_grid.pgm', 'nav_grid.yaml', 'map_meta.yaml']]
before = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in protected}
db_before = (shared / 'rtabmap.db').stat()
thread_keys = ['OMP_NUM_THREADS', 'OMP_THREAD_LIMIT', 'OMP_MAX_ACTIVE_LEVELS', 'OMP_DYNAMIC',
               'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS', 'NUMEXPR_NUM_THREADS']
command = [str(exporter), str(output / 'trial_config.yaml'), str(shared / 'rtabmap.db'),
           str(shared / 'optimized_poses.txt'), str(output)]
audit = {'trial': trial, 'comparison_baseline': str(baseline), 'source_configuration': str(source), 'configuration_diff': diff,
         'started_utc': datetime.now(timezone.utc).isoformat(), 'command': command,
         'runner_cpu_affinity': sorted(os.sched_getaffinity(0)),
         'cpu_topology': subprocess.check_output(['lscpu', '-e=CPU,CORE,SOCKET,ONLINE'], text=True),
         'thread_environment': {key: os.environ[key] for key in thread_keys},
         'protected_sha256_before': before, 'database_read_only': True,
         'database_stat_before': {'bytes': db_before.st_size, 'mtime_ns': db_before.st_mtime_ns},
         'no_ros_replay_sensor_motion_or_binding': True,
         'preflight_available_memory_kib': int(next(line.split()[1] for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))),
         'preflight_available_disk_bytes': os.statvfs(output).f_bavail * os.statvfs(output).f_frsize,
         'timing_note': 'Native phase wall times and RUSAGE_SELF peak RSS are in native_nav_metrics.json; cumulative node times are not elapsed wall time. Comparisons use the named completed baseline, not a simultaneous repeat.'}
(output / 'audit.json').write_text(json.dumps(audit, indent=2))
started = time.perf_counter()
with (output / 'export.log').open('w') as log:
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    audit['exporter_pid'] = process.pid
    audit['exporter_cpu_affinity'] = sorted(os.sched_getaffinity(process.pid))
    (output / 'audit.json').write_text(json.dumps(audit, indent=2))
    print(json.dumps({'started': trial, 'pid': process.pid, 'affinity': audit['exporter_cpu_affinity'], 'diff': diff}), flush=True)
    code = process.wait()
audit.update({'exit_code': code, 'process_wall_seconds': time.perf_counter() - started,
              'completed_utc': datetime.now(timezone.utc).isoformat()})
after = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in protected}
db_after = (shared / 'rtabmap.db').stat()
audit.update({'protected_sha256_after': after, 'protected_files_unchanged': before == after,
              'database_stat_after': {'bytes': db_after.st_size, 'mtime_ns': db_after.st_mtime_ns}})
if trial in ['free_support_16_dense', 'free_support_16_dense_angle45'] and code == 0:
    old = json.loads((baseline / 'native_nav_metrics.json').read_text())
    new = json.loads((output / 'native_nav_metrics.json').read_text())
    audit['native_parameter_diff_from_' + baseline_name] = [
        {'stage': stage, 'key': key, 'before': value, 'after': new['native_parameters'][stage][key]}
        for stage in ['local', 'global'] for key, value in old['native_parameters'][stage].items()
        if value != new['native_parameters'][stage][key]]
    with (baseline / 'node_nav.csv').open() as stream:
        old_nodes = [(r['id'], r['source_stamp'], r['weight']) for r in csv.DictReader(stream)]
    with (output / 'node_nav.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    audit['source_node_id_stamp_weight_order_exactly_matches_baseline'] = old_nodes == [(r['id'], r['source_stamp'], r['weight']) for r in rows]
    audit['native_point_count_totals_match_node_csv'] = all(
        sum(int(r[field]) for r in rows) == new[key] for field, key in [
            ('ground_points', 'local_ground_points'), ('obstacle_points', 'local_obstacle_points'), ('empty_points', 'local_empty_points_used')])
(output / 'audit.json').write_text(json.dumps(audit, indent=2))
print(json.dumps({'complete': trial, 'exit_code': code, 'wall_seconds': audit['process_wall_seconds'],
                  'protected_files_unchanged': before == after}), flush=True)
sys.exit(code)
PY
