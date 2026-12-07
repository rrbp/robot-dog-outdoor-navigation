"""Run the recorder's existing PTP/PHC synchronization without recording or motion.

Run in a Thor terminal after sudo -v, preferably inside tmux so a transient
Ethernet reconnect does not end the terminal. Ctrl-C stops only these helpers.
The reused ClockSync may briefly reset the Ethernet link while enabling PHC
hardware timestamping; it never sends robot motion commands.
"""
from pathlib import Path
import json
import signal
import sys
import time

sys.dont_write_bytecode = True
RECORDER = Path('/home/zhaolab/Code/build_bench')
if not RECORDER.exists():
    RECORDER = Path(__file__).resolve().parents[2] / 'external' / 'build_bench'
OUTPUT = Path(__file__).resolve().parents[2] / 'tests' / 'output' / 'nonmotion_validation' / 'clock_sync'
sys.path.insert(0, str(RECORDER))
from sync import ClockSync, discover
from lidar import status

running = True


def stop(*_):
    global running
    running = False


def main():
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    configuration = json.loads((RECORDER/'config.json').read_text())
    print('Using the existing recorder ClockSync; no recorder or robot controller is started.', flush=True)
    discovery = discover(configuration, OUTPUT)
    (OUTPUT/'discovery.json').write_text(json.dumps(discovery, indent=2))
    if not running:
        return
    clocks = ClockSync(configuration, OUTPUT)
    try:
        clocks.start()
        print('PTP/PHC helpers started. Keep this terminal running; Ctrl-C stops them.', flush=True)
        while running:
            device = status(configuration['lidar_ip'])
            report = {
                'host_utc_ns': time.time_ns(),
                'lidar_state': device['state'],
                'lidar_master_offset_ns': device['master_offset_ns'],
                'phc': clocks.phc_status(),
                'utc_tai_offset_seconds': clocks.offset,
            }
            (OUTPUT/'latest_status.json').write_text(json.dumps(report, indent=2))
            print(json.dumps(report), flush=True)
            time.sleep(1)
    finally:
        clocks.stop()
        print('This entry\'s PTP/PHC helpers stopped.', flush=True)


if __name__ == '__main__':
    main()
