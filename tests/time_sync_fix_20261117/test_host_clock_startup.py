"""Unprivileged startup/state tests. All clocks, network queries and helpers are fake."""
import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

ROOT = Path('/home/zhaolab/outdoor_navigation')


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


host_clock = load('host_clock_under_test', ROOT / 'application/live/host_clock.py')
ptp_wait = load('ptp_stop_wait_under_test', ROOT / 'application/live/wait_ptp_stopped.py')


def reply(stdout='', code=0, stderr=''):
    return types.SimpleNamespace(returncode=code, stdout=stdout, stderr=stderr)


TRACKING = '''Reference ID    : 0A000001 (10.0.0.1)
Stratum         : 3
System time     : 0.000020000 seconds slow of NTP time
Leap status     : Normal
'''


class HostClock(unittest.TestCase):
    def test_native_sync_and_selected_network_source(self):
        with patch.object(host_clock.subprocess, 'run', side_effect=[
                reply(TRACKING), reply('^* 10.0.0.1 2 6 377 1 +20us +/- 1ms\n'), reply('try: 1, correction: 0.000020')]) as run:
            result = host_clock.status('/bundle/chronyc', '/run/fake/chronyd.sock')
        self.assertTrue(result['ready'])
        self.assertEqual(result['selected_ntp_source'], '10.0.0.1')
        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual(commands[-1], ['/bundle/chronyc', '-n', '-h', '/run/fake/chronyd.sock', 'waitsync', '1'])
        self.assertFalse(any('makestep' in command for command in commands))

    def test_daemon_unavailable_and_timeout(self):
        for failure in [FileNotFoundError('chronyc not found'), subprocess.TimeoutExpired('chronyc', 3)]:
            with self.subTest(failure=type(failure).__name__), patch.object(host_clock.subprocess, 'run', side_effect=failure):
                result = host_clock.status()
            self.assertFalse(result['ready'])
            self.assertEqual(result['reason'], 'chrony_unavailable')
        with patch.object(host_clock.subprocess, 'run', return_value=reply('506 Cannot talk to daemon', 1)):
            self.assertFalse(host_clock.status()['ready'])

    def test_no_network_or_local_reference_never_ready(self):
        for tracking, sources in [(TRACKING, '^? 10.0.0.1 0 6 0 - +0ns +/- 0ns\n'),
                                  (TRACKING.replace('0A000001', '00000000'), '^* 10.0.0.1\n'),
                                  (TRACKING.replace('0A000001', '7F7F0101'), '#* LOCAL(0)\n'),
                                  (TRACKING.replace('Normal', 'Not synchronised'), '^* 10.0.0.1\n')]:
            with self.subTest(tracking=tracking, sources=sources), patch.object(host_clock.subprocess, 'run', side_effect=[
                    reply(tracking), reply(sources), reply('native says synced')]):
                self.assertFalse(host_clock.status()['ready'])

    def test_native_unsynchronised_blocks_initial_ptp(self):
        with patch.object(host_clock.subprocess, 'run', side_effect=[
                reply(TRACKING), reply('^* 10.0.0.1\n'), reply('try: 1, correction: 0.050000', 1)]):
            result = host_clock.status()
        self.assertFalse(result['ready'])
        self.assertEqual(result['reason'], 'host_clock_waiting_sync')

    def test_synced_bounded_slew_does_not_delay_ptp_restart(self):
        tracking = TRACKING.replace('0.000020000', '0.020000000')
        with patch.object(host_clock.subprocess, 'run', side_effect=[
                reply(tracking), reply('^* 10.0.0.1\n'), reply('try: 1, correction: 0.020000')]):
            result = host_clock.status()
        self.assertTrue(result['ready'])
        self.assertIn('0.020000000', result['system_time'])


class ServiceStartup(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='clock-startup-test-')
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        replacements = dict(sync=types.SimpleNamespace(discover=lambda *a: None),
                            clock_control=types.SimpleNamespace(ClockSync=None),
                            lidar=types.SimpleNamespace(status=lambda *a: None),
                            host_clock=host_clock)
        with patch.dict(sys.modules, replacements):
            self.service = load('sync_service_under_test', ROOT / 'application/live/time_sync_service.py')
        s = self.service
        s.CONFIG = self.folder/'config.json'
        s.LOGS = self.folder/'logs'
        s.STATUS = self.folder/'status.json'
        s.CONFIG.write_text(json.dumps(dict(interface='test0', phc='/never-open-this', lidar_ip='192.0.2.1', chronyc='/bundle/chronyc')))
        self.events, self.reports, self.notices = [], [], []
        actual_publish = s.publish
        def publish(report):
            actual_publish(report)
            self.reports.append(copy.deepcopy(report))
        s.publish = publish
        s.notify = self.notices.append
        s.discover = lambda *a: self.events.append('discover')
        s.carrier_present = lambda *a: True
        events, status_path = self.events, s.STATUS
        class Clock:
            offset, leaps = 37, {'source': 'test-only'}
            def __init__(self, *args):
                state = json.loads(status_path.read_text())
                assert state['host_clock_startup_complete'] and not state['ready']
                events.append('construct')
            def start(self): events.append('start')
            def stop(self): events.append('stop')
            def healthy(self): return True
            def phc_status(self): return dict(ready=True, offset_ns=20, ptp_port='MASTER', carrier=True, ptp_egress_blocked=False)
        s.ClockSync = Clock
        self.devices = 0
        def device(*args):
            self.devices += 1
            return dict(state='locked', master_offset_ns=30)
        s.status = device

    def execute(self, samples, stop_after_waits=10):
        s = self.service
        s.running = True
        waits = 0
        iterator = iter(samples)
        def host(*args):
            state = json.loads(s.STATUS.read_text())
            self.assertFalse(state['ready'])
            self.assertEqual(state['phase'], 'waiting_host_clock')
            self.assertNotIn("construct", self.events)
            self.assertNotIn("start", self.events)
            return next(iterator)
        s.host_clock_status = host
        def sleep(_):
            nonlocal waits
            waits += 1
            if self.devices or waits >= stop_after_waits:
                s.running = False
        with patch.object(s.signal, 'signal'), patch.object(s.time, 'sleep', side_effect=sleep), patch('builtins.print'):
            s.main()

    def test_offline_then_real_sync_only_then_starts_helpers(self):
        self.service.STATUS.write_text(json.dumps(dict(ready=True, phase='ready')))
        self.execute([dict(ready=False, reason='chrony_unavailable'),
                      dict(ready=False, reason='host_clock_no_selected_ntp'),
                      dict(ready=True, reason='host_clock_ready')])
        self.assertEqual(self.events, ['discover', 'construct', 'start', 'stop'])
        self.assertEqual([r['phase'] for r in self.reports[:4]], ['waiting_host_clock']*4)
        self.assertTrue(any(r['ready'] for r in self.reports))
        self.assertFalse(self.reports[-1]['ready'])
        ready_notices = [n for n in self.notices if n.startswith('READY=1')]
        self.assertEqual(len(ready_notices), 1)
        self.assertEqual(self.notices[0], ready_notices[0])

    def test_offline_shutdown_never_opens_phc_or_starts_ptp(self):
        self.execute([dict(ready=False, reason='host_clock_no_selected_ntp')]*3, stop_after_waits=3)
        self.assertIn(self.events, ([], ["discover"]))
        self.assertEqual(self.devices, 0)
        self.assertFalse(any(r['ready'] for r in self.reports))
        self.assertEqual(self.reports[-1]['phase'], 'stopped')

    def test_restart_clears_old_ready_before_host_query(self):
        self.service.STATUS.write_text(json.dumps(dict(ready=True, phase='ready', host_clock_startup_complete=True)))
        self.execute([dict(ready=False, reason='chrony_unavailable')], stop_after_waits=1)
        first = self.reports[0]
        self.assertFalse(first['ready'])
        self.assertFalse(first['host_clock_startup_complete'])
        self.assertFalse(first['helpers_alive'])
        self.assertEqual(first['phase'], 'waiting_host_clock')

    def test_unit_restart_and_stop_order_are_explicit(self):
        unit = (ROOT/'application/systemd/dognav-time-sync.service').read_text()
        for entry in ('Requires=dognav-host-clock.service', 'BindsTo=dognav-host-clock.service',
                      'PartOf=dognav-host-clock.service'):
            self.assertIn(entry, unit)
        after = next(line for line in unit.splitlines() if line.startswith('After='))
        self.assertIn('dognav-host-clock.service', after)
        self.assertNotIn('time-sync.target', unit)


class HostRestartWait(unittest.TestCase):
    def test_no_previous_ptp_process_passes_immediately(self):
        with patch.object(ptp_wait.subprocess, 'run', return_value=reply('MainPID=0\nControlGroup=\n')):
            self.assertFalse(ptp_wait.processes_remain('fake.service'))

    def test_children_keep_waiting_after_main_pid_exits(self):
        with patch.object(ptp_wait.subprocess, 'run', return_value=reply('MainPID=0\nControlGroup=/fake.service\n')), \
             patch.object(Path, 'read_text', return_value='populated 1\nfrozen 0\n'):
            self.assertTrue(ptp_wait.processes_remain('fake.service'))

    def test_empty_cgroup_and_no_main_pid_pass(self):
        with patch.object(ptp_wait.subprocess, 'run', return_value=reply('MainPID=0\nControlGroup=/fake.service\n')), \
             patch.object(Path, 'read_text', return_value='populated 0\nfrozen 0\n'):
            self.assertFalse(ptp_wait.processes_remain('fake.service'))

    def test_nonempty_timeout_fails_before_chronyd_start(self):
        with patch.object(ptp_wait, 'processes_remain', return_value=True), \
             patch.object(ptp_wait.time, 'monotonic', side_effect=[0, 51]):
            with self.assertRaisesRegex(RuntimeError, 'refusing to start host clock'):
                ptp_wait.wait('fake.service')

    def test_query_failure_prevents_host_clock_start(self):
        with patch.object(ptp_wait.subprocess, 'run', side_effect=subprocess.CalledProcessError(1, 'systemctl')):
            with self.assertRaises(subprocess.CalledProcessError):
                ptp_wait.wait('fake.service')


if __name__ == '__main__':
    unittest.main()
