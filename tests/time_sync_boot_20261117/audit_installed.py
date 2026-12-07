"""Read deployed files and PHC logs. No service or hardware mutation."""
from pathlib import Path
import hashlib
import json
import re
import subprocess
import statistics

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUT = ROOT / 'runs/time_sync_boot_20261117/post_install'
OUT.mkdir(parents=True, exist_ok=True)
state = json.loads(Path('/run/dognav-time-sync/status.json').read_text())
folder = Path(state['log_directory'])
records = []
for line in (folder/'phc2sys.log').read_text().splitlines():
    m = re.search(r'phc2sys\[([\d.]+)\].*offset\s+([+-]?\d+)\s+s(\d)\s+freq\s+([+-]?\d+)', line)
    if m:
        records.append(dict(monotonic_s=float(m[1]), offset_ns=int(m[2]), servo_state=int(m[3]), frequency_ppb=int(m[4])))
tracked = [r for r in records if r['servo_state'] == 2]
recent = [r for r in tracked if r['monotonic_s'] >= tracked[-1]['monotonic_s']-600]
def stats(rows):
    return dict(samples=len(rows), max_abs_offset_ns=max(abs(r['offset_ns']) for r in rows),
                max_abs_frequency_ppb=max(abs(r['frequency_ppb']) for r in rows),
                frequency_saturation_samples=sum(abs(r['frequency_ppb']) >= 488281 for r in rows),
                median_abs_offset_ns=statistics.median(abs(r['offset_ns']) for r in rows),
                over_1ms_samples=sum(abs(r['offset_ns']) >= 1000000 for r in rows))
pairs = [(ROOT/'application/live'/name, Path('/usr/local/lib/dognav-time-sync')/name)
         for name in ('time_sync_service.py', 'clock_control.py', 'host_clock.py')]
pairs += [(ROOT/'application/live/wait_ptp_stopped.py', Path('/usr/local/lib/dognav-host-clock/wait_ptp_stopped.py'))]
pairs += [(ROOT/'application/systemd'/name, Path('/etc/systemd/system')/name)
          for name in ('dognav-time-sync.service', 'dognav-host-clock.service')]
pairs += [(ROOT/'application/config/chrony_host_clock.conf', Path('/etc/dognav-time-sync/chrony.conf'))]
files=[]
for source, installed in pairs:
    a=hashlib.sha256(source.read_bytes()).hexdigest()
    b=hashlib.sha256(installed.read_bytes()).hexdigest()
    files.append(dict(source=str(source), installed=str(installed), sha256=b, matches=a==b))
summary=dict(current_state=state, tracked_full=stats(tracked), last_10min=stats(recent),
             log_duration_s=records[-1]['monotonic_s']-records[0]['monotonic_s'],
             servo_state_counts={str(k):sum(r['servo_state']==k for r in records) for k in (0,1,2)},
             installed_files=files, ptp_log=(folder/'ptp4l.log').read_text())
(OUT/'deployed_files_and_phc.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
