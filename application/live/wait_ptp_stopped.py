"""Wait for a stopped PTP cgroup before chronyd may perform its initial step.

With Restart=on-failure, systemd can restart the host clock while its BindsTo
consumer is still stopping. This read-only ExecStartPre closes that overlap.
"""
import argparse
from pathlib import Path
import subprocess
import time


def processes_remain(unit, user=False):
    command = ['systemctl'] + (['--user'] if user else [])
    query = subprocess.run(command + ['show', unit, '-p', 'MainPID', '-p', 'ControlGroup'],
                           check=True, capture_output=True, text=True, timeout=3)
    properties = dict(line.split('=', 1) for line in query.stdout.splitlines() if '=' in line)
    main_pid = int(properties['MainPID'])
    group = properties.get('ControlGroup', '')
    if not group:
        return main_pid != 0
    events = Path('/sys/fs/cgroup') / group.lstrip('/') / 'cgroup.events'
    try:
        fields = dict(line.split() for line in events.read_text().splitlines())
    except FileNotFoundError:
        # systemd removes an empty service cgroup after its last child exits.
        return main_pid != 0
    return main_pid != 0 or int(fields['populated']) != 0


def wait(unit, user=False, timeout=50):
    deadline = time.monotonic() + timeout
    while processes_remain(unit, user):
        if time.monotonic() >= deadline:
            raise RuntimeError(f'{unit} still has processes; refusing to start host clock')
        time.sleep(.1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--unit', default='dognav-time-sync.service')
    parser.add_argument('--user', action='store_true')
    parser.add_argument('--timeout', type=float, default=50)
    args = parser.parse_args()
    wait(args.unit, args.user, args.timeout)
