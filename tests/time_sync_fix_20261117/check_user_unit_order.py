"""Exercise dependency ordering with disposable user units and harmless children."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def child(role, journal):
    def emit(event):
        with open(journal, 'a') as stream:
            stream.write(json.dumps(dict(event=event, pid=os.getpid(), mono=time.monotonic_ns()))+'\n')
    def stop(*_):
        emit(role+'_stopping')
        # Make PTP teardown slower than host's auto-restart delay.
        time.sleep(.5 if role == 'ptp' else .05)
        emit(role+'_stopped')
        sys.exit(0)
    signal.signal(signal.SIGTERM, stop)
    emit(role+'_started')
    while True:
        time.sleep(1)


def run():
    output = Path('/home/zhaolab/outdoor_navigation/runs/time_sync_fix_20261117/user_unit_order')
    output.mkdir(parents=True, exist_ok=True)
    journal = output/('events-'+str(os.getpid())+'.jsonl')
    unitdir = Path(os.environ.get('XDG_RUNTIME_DIR', '/run/user/'+str(os.getuid())))/'systemd/user'
    unitdir.mkdir(parents=True, exist_ok=True)
    prefix = 'codex-clock-order-'+str(os.getpid())
    host, ptp = prefix+'-host.service', prefix+'-ptp.service'
    paths = [unitdir/host, unitdir/ptp]
    script = str(Path(__file__).resolve())
    def ctl(*args, check=True):
        return subprocess.run(['systemctl', '--user', *args], capture_output=True, text=True, timeout=15, check=check)
    def events():
        return [json.loads(line) for line in journal.read_text().splitlines()] if journal.exists() else []
    def wait_count(kind, count):
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            matches=[e for e in events() if e['event']==kind]
            if len(matches)>=count:
                return matches[-1]
            time.sleep(.05)
        raise AssertionError(f'No {kind} #{count}: {events()}')
    try:
        paths[0].write_text(f'''[Unit]
Description=Disposable host-clock ordering test
Wants={ptp}
Before={ptp}
StartLimitIntervalSec=0
[Service]
Type=simple
ExecStartPre=/usr/bin/python3 {Path(__file__).with_name('wait_ptp_stopped.py')} --user --unit {ptp} --timeout 5
ExecStart=/usr/bin/python3 {script} child host {journal}
Restart=on-failure
RestartSec=0.1
TimeoutStopSec=3
''')
        paths[1].write_text(f'''[Unit]
Description=Disposable PTP ordering test
Requires={host}
BindsTo={host}
PartOf={host}
After={host}
[Service]
Type=simple
ExecStart=/usr/bin/python3 {script} child ptp {journal}
Restart=on-failure
TimeoutStopSec=3
''')
        ctl('daemon-reload')
        ctl('start', host)
        wait_count('ptp_started', 1)
        # An actual abnormal exit, without a systemctl restart transaction.
        ctl('kill', '--signal=SIGKILL', '--kill-who=main', host)
        wait_count('ptp_started', 2)
        first=events()
        stop=next(e for e in first if e['event']=='ptp_stopped')
        hosts=[e for e in first if e['event']=='host_started']
        assert stop['mono'] < hosts[1]['mono'], first
        assert ctl('is-active', host).stdout.strip() == 'active'
        assert ctl('is-active', ptp).stdout.strip() == 'active'
        ctl('restart', host)
        wait_count('ptp_started', 3)
        middle=events()
        ptpstops=[e for e in middle if e['event']=='ptp_stopped']
        hoststop=next(e for e in middle if e['event']=='host_stopping')
        assert ptpstops[1]['mono'] < hoststop['mono'], middle
        ctl('stop', host)
        wait_count('ptp_stopped', 3)
        assert ctl('is-active', ptp, check=False).stdout.strip() == 'inactive'
        result=dict(automatic_host_crash_restarts_ptp=True,
                    automatic_restart_waits_for_ptp_teardown=True,
                    manual_restart_stops_ptp_before_host=True,
                    explicit_host_stop_stops_ptp=True,
                    test_events=str(journal), test_scope='disposable unprivileged user units',
                    production_units_changed=False, clock_commands_sent=0, robot_commands_sent=0)
        (output/'result.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result))
    finally:
        ctl('stop', ptp, host, check=False)
        for path in paths:
            path.unlink(missing_ok=True)
        ctl('daemon-reload')
        ctl('reset-failed', host, ptp, check=False)


if __name__ == '__main__':
    if len(sys.argv)>1 and sys.argv[1]=='child':
        child(sys.argv[2], sys.argv[3])
    else:
        run()
