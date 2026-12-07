"""Copy selected moving observations for local CPU-only calibration analysis."""
import csv
import hashlib
import json
import os
from pathlib import Path

import paramiko

PROJECT = Path(__file__).parents[1]
OUTPUT = PROJECT / 'tests/output/camera_extrinsic_dynamic_audit/input'
REMOTE = '/home/zhaolab/outdoor_navigation'
DATASET = '/home/zhaolab/Data/benchmark_data/20261102_195714_927669_outdoor_walk01'
SCANS = REMOTE + '/tests/output/outdoor_walk01_full_v2/decoded'
SECONDS = [20., 25., 30., 38., 40., 75., 77., 105., 122., 145., 147., 173.]
START = 1793620672000000000

OUTPUT.mkdir(parents=True, exist_ok=True)
client = paramiko.SSHClient()
client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
client.connect('10.162.254.63', username='zhaolab', password=os.environ['CALIB_SSH_PASSWORD'])
sftp = client.open_sftp()
for remote, local in [(SCANS + '/scans.csv', OUTPUT / 'scans.csv'),
                      (DATASET + '/depth.csv', OUTPUT / 'depth.csv'),
                      (DATASET + '/rgb.csv', OUTPUT / 'rgb.csv'),
                      (DATASET + '/imu.csv', OUTPUT / 'imu.csv')]:
    sftp.get(remote, str(local))
with (OUTPUT / 'scans.csv').open() as file:
    scan_rows = list(csv.DictReader(file))
with (OUTPUT / 'depth.csv').open() as file:
    depth_rows = list(csv.DictReader(file))
with (OUTPUT / 'rgb.csv').open() as file:
    rgb_rows = list(csv.DictReader(file))
manifest = []
for second in SECONDS:
    desired = START + int(second * 1e9)
    depth = min(depth_rows, key=lambda row: abs(int(row['global_us']) * 1000 - desired))
    stamp = int(depth['global_us']) * 1000
    scan = min(scan_rows, key=lambda row: abs((int(row['start_utc_ns']) + int(row['end_utc_ns'])) // 2 - stamp))
    rgb = min(rgb_rows, key=lambda row: abs(int(row['global_us']) * 1000 - stamp))
    entry = dict(second=second, depth=depth, scan=scan, rgb=rgb, sha256={})
    for kind, remote, path in [('scan', SCANS + '/' + scan['path'], 'decoded/' + scan['path']),
                               ('depth', DATASET + '/' + depth['path'], depth['path']),
                               ('rgb', DATASET + '/' + rgb['path'], rgb['path'])]:
        destination = OUTPUT / path
        destination.parent.mkdir(parents=True, exist_ok=True)
        sftp.get(remote, str(destination))
        entry['sha256'][kind] = hashlib.sha256(destination.read_bytes()).hexdigest()
    manifest.append(entry)
    print(second, scan['path'], depth['path'], flush=True)
(OUTPUT / 'selection.json').write_text(json.dumps(manifest, indent=2) + '\n')
sftp.close()
client.close()
