"""Supervise host-clock startup, PHC and LiDAR synchronisation independently."""
from pathlib import Path
import json
import os
import signal
import socket
import sys
import time
import threading

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sync import discover
from clock_control import ClockSync
from lidar import status
from host_clock import status as host_clock_status

CONFIG = Path('/etc/dognav-time-sync/config.json')
LOGS = Path('/var/log/dognav-time-sync')
STATUS = Path('/run/dognav-time-sync/status.json')
running = True


def stop(*_):
    global running
    running = False


def notify(message):
    address = os.environ.get('NOTIFY_SOCKET')
    if address:
        if address.startswith('@'):
            address = '\0' + address[1:]
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
            channel.sendto(message.encode(), address)


def publish(report):
    report.update(host_utc_ns=time.time_ns(), host_mono_ns=time.monotonic_ns())
    temporary = STATUS.with_suffix('.tmp')
    temporary.write_text(json.dumps(report, indent=2))
    temporary.replace(STATUS)
    print(json.dumps(report), flush=True)


def carrier_present(interface):
    try:
        return (Path('/sys/class/net') / interface / 'carrier').read_text().strip() == '1'
    except OSError:
        return False


def main():
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    config = json.loads(CONFIG.read_text())
    run_logs = LOGS / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '-' + str(os.getpid()))
    run_logs.mkdir(parents=True, exist_ok=False)
    clocks = None
    report = dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                  log_directory=str(run_logs), interface=config['interface'],
                  phc_device=config['phc'], lidar_ip=config['lidar_ip'],
                  phase='waiting_host_clock', ready=False,
                  reason='checking_host_clock', host_clock_startup_complete=False,
                  helpers_healthy=False, helpers_alive=False,
                  lidar_state='unavailable', phc=dict(ready=False, offset_ns=None))
    try:
        # Overwrite any old ready record before querying chrony or touching PHC.
        # systemd readiness means the supervisor is alive. Consumers decide
        # navigation readiness exclusively from this status file's ready field.
        publish(report)
        notify('READY=1\nSTATUS=Waiting for initial host-clock synchronisation')
        # Passive discovery can overlap host startup; no PHC/PTP adjustment starts yet.
        discovery_errors = []
        discovery_done = threading.Event()
        def passive_discovery():
            try:
                while running and not carrier_present(config['interface']):
                    time.sleep(.1)
                if running:
                    discover(config, run_logs)
            except BaseException as error:
                discovery_errors.append(error)
            finally:
                discovery_done.set()
        discovery_thread = threading.Thread(target=passive_discovery, name="ptp-passive-discovery")
        discovery_thread.start()
        while running:
            host = host_clock_status(config.get('chronyc', '/usr/bin/chronyc'),
                                     config.get('chrony_socket'))
            host['checked_at_mono_ns'] = time.monotonic_ns()
            report.update(host_clock=host, reason=host['reason'])
            publish(report)
            notify('STATUS=Waiting for host clock: ' + host['reason'])
            if host['ready']:
                break
            time.sleep(1)
        if not running:
            return
        # Initial chrony makestep is complete before PHC/PTP start. Runtime
        # internet loss does not restart a stable local clock hierarchy.
        report.update(host_clock_startup_complete=True, phase='starting_ptp',
                      reason='discovering_ptp_masters')
        publish(report)
        notify('STATUS=Waiting for passive PTP discovery')
        while running and not discovery_done.wait(.1):
            pass
        if not running:
            return
        if discovery_errors:
            raise discovery_errors[0]
        clocks = ClockSync(config, run_logs)
        report.update(utc_tai_offset_seconds=clocks.offset, leaps=clocks.leaps)
        clocks.start()
        while running:
            # An unpowered/disconnected robot is a normal boot-time state.
            # Keep the local clock master running while waiting for the device.
            try:
                device = status(config['lidar_ip'])
                device_state = device['state']
                device_offset = device['master_offset_ns']
            except (OSError, ValueError) as error:
                device_state, device_offset = 'unavailable', None
                print('Lidar not available: ' + str(error), flush=True)
            phc = clocks.phc_status()
            healthy = clocks.healthy()
            ready = healthy and phc['ready'] and phc.get('ptp_port') == 'MASTER' and device_state == 'locked'
            report.update(phase='ready' if ready else (phc.get('reason', 'phc_converging') if not phc['ready'] else 'waiting_lidar'),
                          ready=ready, helpers_healthy=healthy, helpers_alive=healthy,
                          reason=phc.get('reason') if not phc['ready'] else ('ready' if ready else ('waiting_ptp_master' if phc.get('ptp_port') != 'MASTER' else 'waiting_lidar_locked')),
                          carrier=phc.get('carrier'), ptp_egress_blocked=phc.get('ptp_egress_blocked'),
                          ptp_port=phc.get('ptp_port'), lidar_state=device_state,
                          lidar_master_offset_ns=device_offset, phc=phc)
            publish(report)
            notify('STATUS=lidar=' + device_state + ', PHC ready=' + str(phc['ready']))
            if not healthy:
                raise RuntimeError('Recorder ClockSync helpers are no longer healthy')
            time.sleep(1)
    finally:
        try:
            report.update(phase='stopped', ready=False, reason='stopped',
                          helpers_healthy=False, helpers_alive=False)
            publish(report)
        finally:
            if clocks is not None:
                clocks.stop()
            notify('STOPPING=1\nSTATUS=Clock synchronization stopped')


if __name__ == '__main__':
    main()
