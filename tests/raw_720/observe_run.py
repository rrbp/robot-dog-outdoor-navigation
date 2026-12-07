"""Run the requested entry unchanged and observe ROS freshness plus Linux resources."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

root = Path('/home/zhaolab/outdoor_navigation')
out = Path(sys.argv[1])
command = sys.argv[2:]
out.mkdir(parents=True, exist_ok=False)
backlog = out / 'backlog'
backlog.mkdir()
env = dict(os.environ, LIO_RUN_OUTPUT=str(out))
probe_env = dict(env, LIO_RUN_OUTPUT=str(backlog))
default_parameters = yaml.safe_load((root / 'third_party/fast_livo/config/jt128_lio.yaml').read_text())['/**']['ros__parameters']
config = dict(command=command, dataset=env['LIO_DATASET'], rate=env['LIO_PLAY_RATE'],
              ros_domain=env['ROS_DOMAIN_ID'], logical_cpus=os.cpu_count(),
              cpu_units='100% = one logical core; system CPU is normalized over all cores',
              memory_units='RSS MiB; sum RSS counts shared mappings more than once',
              input='Original PCAP -> loopback UDP -> live Hesai decoder',
              parameter_overrides={key: env[key] for key in
                                   ('LIO_MAX_ITERATIONS', 'LIO_POINT_STRIDE', 'LIO_TARGET_POINTS_PER_SECOND',
                                    'LIO_HIGH_CROP_ENABLED', 'LIO_HIGH_CROP_MIN_Z', 'LIO_HIGH_CROP_MIN_ELEVATION_DEG')
                                   if key in env},
              default_parameters=default_parameters,
              algorithms_modified=yaml.safe_load(env.get('LIO_HIGH_CROP_ENABLED',
                                                 str(default_parameters['preprocess']['high_crop_enabled']))))
(out / 'run_config.json').write_text(json.dumps(config, indent=2) + '\n')
probe_log = (out / 'backlog_probe.log').open('w')
probe = subprocess.Popen(['bash', '-c', 'source /opt/ros/jazzy/setup.bash && source install/setup.bash && exec python3 tests/adaptive_lio/probe.py'],
                         cwd=root, env=probe_env, stdout=probe_log, stderr=subprocess.STDOUT, start_new_session=True)
runner = None
metadata = {}
try:
    deadline = time.monotonic() + 30
    while not (backlog / 'probe_ready').exists():
        if probe.poll() is not None:
            raise RuntimeError('Observation probe failed; see backlog_probe.log')
        if time.monotonic() > deadline:
            raise RuntimeError('Observation probe startup timeout')
        time.sleep(.1)
    started = time.monotonic()
    log = (out / 'runner.log').open('w')
    runner = subprocess.Popen(command, cwd=root, env=env, stdout=log,
                              stderr=subprocess.STDOUT, start_new_session=True)
    print('RUN_STARTED ' + json.dumps(dict(pid=runner.pid, output=str(out))), flush=True)
    (out / 'observer_pids.json').write_text(json.dumps(dict(runner=runner.pid, probe=probe.pid)) + '\n')
    hz, pagesize = os.sysconf('SC_CLK_TCK'), os.sysconf('SC_PAGE_SIZE')
    previous, previous_system = {}, None
    last_report = started
    with (out / 'resources.csv').open('w', newline='', buffering=1) as process_log, \
            (out / 'system_resources.csv').open('w', newline='', buffering=1) as system_log:
        w, sw = csv.writer(process_log), csv.writer(system_log)
        w.writerow(['monotonic_ns', 'elapsed_s', 'pid', 'ppid', 'comm', 'cpu_percent_one_core', 'rss_mib', 'threads'])
        sw.writerow(['monotonic_ns', 'elapsed_s', 'cpu_percent_all_cores', 'mem_available_mib', 'swap_used_mib'])
        while True:
            now, table = time.monotonic(), {}
            for path in Path('/proc').glob('[0-9]*/stat'):
                try:
                    text = path.read_text()
                    end = text.rfind(')')
                    fields = text[end + 2:].split()
                    table[int(path.parent.name)] = (int(fields[1]), text[text.find('(') + 1:end],
                                                   int(fields[11]) + int(fields[12]),
                                                   int(fields[21]) * pagesize, int(fields[17]))
                except (FileNotFoundError, ProcessLookupError, PermissionError):
                    continue
            selected = {runner.pid, probe.pid}
            while True:
                children = {pid for pid, value in table.items() if value[0] in selected}
                if children <= selected:
                    break
                selected |= children
            for pid in sorted(selected & table.keys()):
                ppid, comm, ticks, rss, threads = table[pid]
                old = previous.get(pid)
                cpu = (ticks - old[1]) / hz / (now - old[0]) * 100 if old else ''
                w.writerow([time.monotonic_ns(), now - started, pid, ppid, comm, cpu, rss / 1048576, threads])
                previous[pid] = (now, ticks)
                if pid not in metadata:
                    try:
                        metadata[pid] = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode()
                    except FileNotFoundError:
                        pass
            counters = [int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
            total, idle = sum(counters), counters[3] + counters[4]
            cpu = (1 - (idle - previous_system[1]) / (total - previous_system[0])) * 100 if previous_system else ''
            previous_system = total, idle
            mem = {line.split(':')[0]: int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()}
            sw.writerow([time.monotonic_ns(), now - started, cpu, mem['MemAvailable'] / 1024,
                         (mem['SwapTotal'] - mem['SwapFree']) / 1024])
            if runner.poll() is not None:
                break
            if now - last_report >= 30:
                print('RUN_PROGRESS ' + json.dumps(dict(elapsed_s=round(now - started, 1),
                                                       processes=len(selected & table.keys()))), flush=True)
                last_report = now
            time.sleep(1)
    log.close()
    result = dict(exit_code=runner.returncode, wall_seconds=time.monotonic() - started, output=str(out))
    (out / 'run_result.json').write_text(json.dumps(result, indent=2) + '\n')
    print('RUN_FINISHED ' + json.dumps(result), flush=True)
    print('RUNNER_LOG_TAIL\n' + (out / 'runner.log').read_text(errors='replace')[-8000:], flush=True)
finally:
    if runner is not None and runner.poll() is None:
        os.killpg(runner.pid, signal.SIGINT)
        try:
            # Mapping owns a shared 130 s drain plus 10 s TERM / 5 s KILL phases.
            runner.wait(timeout=160)
        except subprocess.TimeoutExpired:
            os.killpg(runner.pid, signal.SIGKILL)
            runner.wait()
    if probe.poll() is None:
        probe.send_signal(signal.SIGUSR1)
        try:
            probe.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(probe.pid, signal.SIGKILL)
            probe.wait()
    probe_log.close()
    (out / 'processes.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print('OWNED_RUN_STOPPED', flush=True)

# Preserve the runner's failure at the outermost shell, after observation cleanup.
raise SystemExit(runner.returncode if runner.returncode >= 0 else 128 - runner.returncode)
