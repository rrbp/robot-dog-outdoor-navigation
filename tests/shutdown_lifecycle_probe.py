"""Empty workbench mapping startup/exit; no sensor, replay, LIO or motion input."""
import json
import os
from pathlib import Path
import re
import resource
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time

import rclpy
import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUT = ROOT / 'tests/output/rtab_shutdown_audit/repair_validation'
REFERENCE = ROOT / 'tests/output/raw_720_20261113/lio_rtab_crop8_online/config/rtabmap_online.yaml'
LAUNCH = ROOT / 'application/web_console/console_session.launch.py'
# process_group deliberately reproduces the old duplicate-SIGINT failure.
SIGNAL_DELIVERIES = ('supervisor',)
OUT.mkdir(parents=True, exist_ok=True)
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
assert os.environ['ROS_DOMAIN_ID'] == '121'
assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
rclpy.init()
observer = rclpy.create_node('shutdown_lifecycle_probe')
results = {}

try:
    for delivery in SIGNAL_DELIVERIES:
        case = Path(tempfile.mkdtemp(prefix=delivery + '_', dir=OUT))
        config = yaml.safe_load(REFERENCE.read_text())
        config['/rtabmap/rtabmap']['ros__parameters']['navigation_grid_output'] = str(case)
        config_path = case / 'rtabmap_online.yaml'
        config_path.write_text(yaml.safe_dump(config))
        database = case / 'empty.db'
        command = ['ros2', 'launch', '--noninteractive', str(LAUNCH),
                   'workspace:=' + str(ROOT), 'group:=rtab', 'mode:=mapping',
                   'use_sim_time:=false', 'database_path:=' + str(database),
                   'rtabmap_config:=' + str(config_path), 'output_dir:=' + str(case),
                   'map_version:=shutdown_probe']
        env = dict(os.environ, ROS_LOG_DIR=str(case / 'ros'))
        logfile = case / 'launch.log'
        with logfile.open('w') as log:
            process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            try:
                ready = {'/rtabmap/finalize_navigation_grid', '/localization_state/get_parameters'}
                deadline = time.monotonic() + 40
                while True:
                    assert process.poll() is None, logfile.read_text()
                    rclpy.spin_once(observer, timeout_sec=0.1)
                    services = {name for name, _ in observer.get_service_names_and_types()}
                    text = logfile.read_text()
                    if ready <= services and 'Formal online navigation grid enabled:' in text and 'Setup callbacks' in text:
                        break
                    assert time.monotonic() < deadline, 'Node startup timed out: ' + str(logfile)
                # Capture exactly the children owned by this launch, not shared ROS processes.
                text = logfile.read_text()
                children = {name: int(pid) for name, pid in re.findall(
                    r'\[([^\]]+)\]: process started with pid \[(\d+)\]', text)}
                rtab_pid = next(pid for name, pid in children.items() if name.startswith('rtabmap-'))
                mapped = sorted({line.split()[-1] for line in Path(f'/proc/{rtab_pid}/maps').read_text().splitlines()
                                 if 'liboctomap.so' in line or 'liboctomath.so' in line})
                assert mapped and all('.so.1.9' in path for path in mapped), mapped
                started = time.monotonic()
                if delivery == 'supervisor':
                    process.send_signal(signal.SIGINT)
                else:
                    os.killpg(process.pid, signal.SIGINT)
                returncode = process.wait(timeout=35)
                shutdown_seconds = time.monotonic() - started
            finally:
                # A timeout is a failed test, not a successful forced shutdown.
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)
        text = logfile.read_text()
        clean = re.findall(r'\[([^\]]+)\]: process has finished cleanly', text)
        assert returncode == 0, text
        assert set(children) == set(clean), text
        assert not any(word in text for word in ('double free', 'malloc_consolidate', 'Traceback', 'process has died')), text
        assert all(not Path(f'/proc/{pid}').exists() for pid in children.values()), children
        with sqlite3.connect(f'file:{database}?mode=ro', uri=True) as connection:
            check = connection.execute('PRAGMA quick_check').fetchall()
            nodes = connection.execute('SELECT COUNT(*) FROM Node').fetchone()[0]
        assert check == [('ok',)] and nodes == 0, (check, nodes)
        results[delivery] = dict(command=command, output=str(case), returncode=returncode,
                                 children=children, clean_exit=clean, mapped_octomap=mapped,
                                 shutdown_seconds=shutdown_seconds, sqlite_check=check, nodes=nodes)
        (OUT / 'lifecycle.json').write_text(json.dumps(results, indent=2) + '\n')
        print(delivery, 'PASS', json.dumps(results[delivery]), flush=True)
finally:
    observer.destroy_node()
    rclpy.try_shutdown()

# Exercise real context shutdown while the installed application's executor waits.
external = '''
import threading
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from outdoor_navigation import localization_state as module
native_spin = rclpy.spin
def spin_with_shutdown(node):
    # An explicit executor exposes the context-close exception; the global
    # executor may instead shut itself down before the next spin iteration.
    executor = SingleThreadedExecutor(context=node.context)
    timer = threading.Timer(0.5, rclpy.shutdown)
    timer.start()
    try:
        native_spin(node, executor=executor)
    except ExternalShutdownException:
        print('Observed real ExternalShutdownException; passing to application main', flush=True)
        raise
    finally:
        timer.join()
        executor.shutdown()
module.rclpy.spin = spin_with_shutdown
print('installed_module=' + module.__file__, flush=True)
module.main()
print('application main returned normally; context_ok=' + str(rclpy.ok()), flush=True)
'''
completed = subprocess.run([sys.executable, '-u', '-c', external], cwd=ROOT,
                           text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=15)
(OUT / 'external_shutdown.log').write_text(completed.stdout)
assert completed.returncode == 0, completed.stdout
assert 'Observed real ExternalShutdownException' in completed.stdout, completed.stdout
assert 'application main returned normally; context_ok=False' in completed.stdout, completed.stdout
results['external_shutdown'] = dict(returncode=completed.returncode, stdout=completed.stdout)
(OUT / 'lifecycle.json').write_text(json.dumps(results, indent=2) + '\n')
print('external_shutdown PASS', completed.stdout, flush=True)
