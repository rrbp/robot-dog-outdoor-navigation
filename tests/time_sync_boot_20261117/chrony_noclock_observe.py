#!/usr/bin/env python3
"""Observe staged chronyd source selection without controlling system time."""
import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

REPO = Path('/home/zhaolab/outdoor_navigation')
BASE = REPO / 'runs/time_sync_boot_20261117'
RUN = BASE / ('chrony_noclock_observe_' + datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
RUN.mkdir(parents=True, exist_ok=False)
PRIVATE = Path(tempfile.mkdtemp(prefix='dognav-chrony-observe-'))
SOCKET = PRIVATE / 'cmd.sock'
CHRONYD = BASE / 'chrony_staging/usr/sbin/chronyd'
CHRONYC = BASE / 'chrony_staging/usr/bin/chronyc'
CONFIG = RUN / 'chrony.conf'
CONFIG.write_text('\n'.join([
    'server ntp.aliyun.com iburst minpoll 6 maxpoll 8',
    'server time1.cloud.tencent.com iburst minpoll 6 maxpoll 8',
    'server time.cloudflare.com iburst minpoll 6 maxpoll 8',
    'maxslewrate 100', 'maxdrift 100', 'makestep 0.001 1',
    'port 0', 'cmdport 0', f'bindcmdaddress {SOCKET}',
    f'pidfile {PRIVATE}/chronyd.pid', f'driftfile {RUN}/chrony.drift',
    f'logdir {RUN}', 'log tracking measurements statistics',
    'user zhaolab', ''
]))
command = [str(CHRONYD), '-x', '-U', '-n', '-4', '-f', str(CONFIG), '-l', str(RUN / 'chronyd.log')]

def capture(args):
    result = subprocess.run(args, capture_output=True, text=True, timeout=5)
    return {'returncode': result.returncode, 'stdout': result.stdout, 'stderr': result.stderr}

def system_observation():
    return {
        'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'wall_ns': time.time_ns(), 'mono_ns': time.monotonic_ns(),
        'timesync_status': capture(['timedatectl', 'timesync-status']),
        'time_service': capture(['systemctl', 'show', 'systemd-timesyncd', '-p', 'MainPID', '-p', 'NRestarts', '-p', 'ActiveState']),
        'dog_time_status': Path('/run/dognav-time-sync/status.json').read_text(),
    }

started = time.monotonic()
samples = []
first_ready = None
process = None
exit_reason = None
summary = {'run': str(RUN), 'private_directory': str(PRIVATE), 'command': command, 'uid': os.getuid(), 'intent': 'read-only NTP observation; -x disables all system clock control'}
print(json.dumps({'event': 'starting', **summary}), flush=True)
try:
    summary['config_check'] = capture([str(CHRONYD), '-p', '-f', str(CONFIG)])
    if summary['config_check']['returncode']:
        raise RuntimeError(summary['config_check'])
    (RUN / 'system_before.json').write_text(json.dumps(system_observation(), indent=2))
    process = subprocess.Popen(command, stdout=(RUN / 'stdout.log').open('w'), stderr=(RUN / 'stderr.log').open('w'))
    summary['pid'] = process.pid
    printed_at = -100.0
    while time.monotonic() - started < 190:
        elapsed = time.monotonic() - started
        if process.poll() is not None:
            raise RuntimeError(f'chronyd exited {process.returncode}')
        if SOCKET.exists():
            waitsync = capture([str(CHRONYC), '-h', str(SOCKET), 'waitsync', '1'])
            tracking = capture([str(CHRONYC), '-h', str(SOCKET), 'tracking'])
            sources = capture([str(CHRONYC), '-h', str(SOCKET), '-n', 'sources', '-v'])
            sample = {'elapsed_s': elapsed, 'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(), 'waitsync': waitsync, 'tracking': tracking, 'sources': sources}
            samples.append(sample)
            (RUN / 'samples.json').write_text(json.dumps(samples, indent=2))
            if waitsync['returncode'] == 0 and first_ready is None:
                first_ready = elapsed
                summary['first_waitsync_success_s'] = elapsed
                summary['first_ready_tracking'] = tracking
                print(json.dumps({'event': 'first_waitsync_success', 'elapsed_s': elapsed, 'tracking': tracking}), flush=True)
            if elapsed - printed_at >= 14:
                printed_at = elapsed
                print(json.dumps({'event': 'observation', 'elapsed_s': round(elapsed, 3), 'waitsync_rc': waitsync['returncode'], 'tracking': tracking['stdout'], 'sources': sources['stdout']}), flush=True)
        time.sleep(1 if first_ready is None else 5)
    exit_reason = 'completed_190s_observation'
except BaseException as exc:
    exit_reason = repr(exc)
    raise
finally:
    if process is not None:
        # Popen handle belongs solely to this instance; never use process-name kills.
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        summary['owned_process_returncode'] = process.returncode
        summary['owned_process_stopped'] = process.poll() is not None
    summary['elapsed_s'] = time.monotonic() - started
    summary['exit_reason'] = exit_reason
    summary['sample_count'] = len(samples)
    summary['successful_waitsync_count'] = sum(s['waitsync']['returncode'] == 0 for s in samples)
    (RUN / 'system_after.json').write_text(json.dumps(system_observation(), indent=2))
    (RUN / 'summary.json').write_text(json.dumps(summary, indent=2))
    # Only the tempfile directory created above is removed, after its child exited.
    shutil.rmtree(PRIVATE)
    print(json.dumps({'event': 'finished', **summary}), flush=True)
