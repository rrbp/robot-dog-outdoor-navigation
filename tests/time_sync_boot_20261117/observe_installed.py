"""Read-only observation of deployed host/PHC/LiDAR clocks; never starts services."""
from pathlib import Path
import datetime
import json
import subprocess
import time

ROOT = Path('/home/zhaolab/outdoor_navigation/runs/time_sync_boot_20261117')
OUT = ROOT / ('installed_observation_' + datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
OUT.mkdir(parents=True)
STATUS = Path('/run/dognav-time-sync/status.json')
CHRONYC = Path('/usr/local/lib/dognav-host-clock/chronyc')


def command(args):
    try:
        result = subprocess.run(args, capture_output=True, text=True, timeout=4)
        return dict(returncode=result.returncode, stdout=result.stdout, stderr=result.stderr)
    except (OSError, subprocess.TimeoutExpired) as error:
        return dict(error=str(error))


started = time.monotonic()
installed_seen = None
first_ready = None
samples = []
print('OBSERVATION=' + str(OUT), flush=True)
with (OUT / 'samples.jsonl').open('w') as output:
    while time.monotonic() - started < 900:
        now = time.monotonic()
        row = dict(observed_mono_s=now, observed_utc_ns=time.time_ns())
        try:
            state = json.loads(STATUS.read_text())
            row['sync'] = state
        except (OSError, ValueError) as error:
            state = {}
            row['status_error'] = str(error)
        if 'host_clock_startup_complete' in state and installed_seen is None:
            installed_seen = now
            print('NEW_DEPLOYMENT_OBSERVED', flush=True)
        if installed_seen is not None and state.get('ready') and first_ready is None:
            first_ready = now
            print('FIRST_READY_AFTER_NEW_DEPLOYMENT=' + str(now - installed_seen), flush=True)
        if len(samples) % 5 == 0 and CHRONYC.exists():
            row['tracking'] = command([str(CHRONYC), '-n', '-h', '127.0.0.1', 'tracking'])
            row['sources'] = command([str(CHRONYC), '-n', '-h', '127.0.0.1', 'sources'])
        if len(samples) % 10 == 0:
            row['units'] = command(['systemctl', 'show', 'dognav-host-clock.service',
                                    'dognav-time-sync.service', 'systemd-timesyncd.service',
                                    '-p', 'Id', '-p', 'ActiveState', '-p', 'SubState', '-p', 'MainPID',
                                    '-p', 'NRestarts', '-p', 'ActiveEnterTimestampMonotonic'])
        output.write(json.dumps(row) + '\n')
        output.flush()
        samples.append(row)
        if first_ready is not None and now - first_ready >= 190:
            break
        time.sleep(1)

new = [row for row in samples if 'host_clock_startup_complete' in row.get('sync', {})]
ready = [row for row in new if row['sync'].get('ready')]
phc_offsets = [row['sync']['phc']['offset_ns'] for row in new
               if isinstance(row['sync'].get('phc', {}).get('offset_ns'), (int, float))]
summary = dict(directory=str(OUT), total_samples=len(samples), deployed_samples=len(new),
               ready_samples=len(ready), first_ready_after_observed_s=(first_ready - installed_seen)
               if first_ready is not None else None,
               max_abs_phc_offset_ns=max(map(abs, phc_offsets)) if phc_offsets else None,
               production_clock_commands=0, robot_commands=0)
(OUT / 'summary.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary), flush=True)
