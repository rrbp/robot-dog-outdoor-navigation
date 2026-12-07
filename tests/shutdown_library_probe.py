"""Authorized dependency-only shutdown probe: no ROS node, map, sensor or replay."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUT = ROOT / 'tests/output/rtab_shutdown_audit'
OLD = '/lib/aarch64-linux-gnu/liboctomap.so.1.9'
NEW = '/opt/ros/jazzy/lib/aarch64-linux-gnu/liboctomap.so.1.10'
CASES = {
    'octomap19_only': [OLD],
    'octomap110_only': [NEW],
    'octomap110_then19': [NEW, OLD],
    'octomap19_then110': [OLD, NEW],
    'installed_rtab_core': ['/opt/ros/jazzy/lib/aarch64-linux-gnu/librtabmap_core.so.0.23.13'],
    'installed_stock_wrapper': ['/opt/ros/jazzy/lib/librtabmap_slam_plugins.so'],
    'project_online_wrapper': [str(ROOT / 'install/online_mapping/rtabmap_slam/lib/librtabmap_slam_plugins.so')],
}
CHILD = '''
import ctypes, json, os, resource, sys
from pathlib import Path
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
handles = [ctypes.CDLL(path, mode=os.RTLD_NOW | os.RTLD_GLOBAL) for path in sys.argv[1:]]
maps = sorted({line.split()[-1] for line in Path('/proc/self/maps').read_text().splitlines()
               if 'liboctomap.so' in line or 'liboctomath.so' in line})
print(json.dumps(dict(loaded=sys.argv[1:], mapped_octomap=maps, phase='returning_without_creating_any_map_or_node')), flush=True)
'''

OUT.mkdir(parents=True, exist_ok=True)
results = {}
for name, libraries in CASES.items():
    started = time.monotonic()
    # The dynamic linker's binding trace proves actual symbol resolution.
    env = dict(os.environ, LD_DEBUG='bindings')
    result = subprocess.run([sys.executable, '-c', CHILD, *libraries], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    (OUT / (name + '.stdout')).write_text(result.stdout)
    (OUT / (name + '.stderr')).write_text(result.stderr)
    binding = [line.strip() for line in result.stderr.splitlines()
               if 'fileHeader' in line and 'octomap' in line]
    errors = [line for line in result.stderr.splitlines()
              if re.match(r'^(double free|free\(\)|malloc|corrupted|munmap_chunk)', line)]
    results[name] = dict(libraries=libraries, returncode=result.returncode,
                         wall_s=time.monotonic()-started, bindings=binding, errors=errors)
    print(name, 'returncode=', result.returncode, 'errors=', errors, flush=True)
(OUT / 'library_probe.json').write_text(json.dumps(results, indent=2) + '\n')
