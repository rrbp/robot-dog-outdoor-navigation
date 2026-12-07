"""No-device regression tests for service gating and recovery."""
import importlib.util
import sys
import types
import unittest
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'application/live'))
sys.modules.setdefault('common', types.SimpleNamespace(Helper=object))
class Recorder:
    def phc_status(self):
        return self.log_status
sys.modules['sync'] = types.SimpleNamespace(ClockSync=Recorder)
from clock_control import ClockSync, Helper
import tempfile
import signal
import os
import errno

class Recovery(unittest.TestCase):
    def setUp(self):
        self.clock = ClockSync.__new__(ClockSync)
        self.clock.cfg = {'interface': 'test0'}
        self.clock.folder = Path('/fake')
        self.clock.offset = 37
        self.clock.clock_id = 123
        self.clock.last_carrier = False
        self.clock.good_samples = []
        self.clock.gated = True
        self.clock.log_status = {'ready': True, 'offset_ns': 12}
        self.clock._log_status = lambda: dict(self.clock.log_status)
        self.clock._tail = lambda _: ''
        self.gates = []
        def gate(blocked):
            self.clock.gated = blocked
            self.gates.append(blocked)
        self.clock.gate = gate
        self.mono = 100
        self.offset = 0
        self.carrier = '1'
        self.stack = [patch('clock_control.Path.read_text', side_effect=lambda **_: self.carrier),
                      patch('clock_control.time.time_ns', return_value=1_000_000_000),
                      patch('clock_control.time.clock_gettime_ns', side_effect=lambda _: 38_000_000_000+self.offset),
                      patch('clock_control.time.monotonic', side_effect=lambda: self.mono)]
        for item in self.stack: item.start()
        self.addCleanup(lambda: [item.stop() for item in reversed(self.stack)])

    def converge(self):
        for instant in range(100, 105):
            self.mono = instant
            result = self.clock._sample()
        return result

    def test_cable_down_wait_and_reconnect_reset_cannot_publish(self):
        self.carrier = '0'
        for _ in range(100):
            self.assertFalse(self.clock._sample()['ready'])
        self.carrier = '1'
        self.assertTrue(self.converge()['ready'])
        # Driver writes UTC into a TAI PHC on reconnect, while log is still good.
        self.offset = -37_000_000_000
        self.assertFalse(self.clock._sample()['ready'])
        self.assertTrue(self.clock.gated)
        self.offset = 0
        self.mono = 110
        self.assertFalse(self.clock._sample()['ready'])
        self.mono = 111
        self.clock._sample()
        self.mono = 112
        self.assertTrue(self.clock._sample()['ready'])

    def test_old_log_and_single_precision_failure_require_new_convergence(self):
        self.assertTrue(self.converge()['ready'])
        self.clock.log_status['ready'] = False
        self.assertFalse(self.clock._sample()['ready'])
        self.clock.log_status['ready'] = True
        self.mono = 110
        self.assertFalse(self.clock._sample()['ready'])
        self.mono = 111
        self.clock._sample()
        self.mono = 112
        self.assertTrue(self.clock._sample()['ready'])
        self.offset = 100_000
        self.assertFalse(self.clock._sample()['ready'])

    def test_precision_excursion_blocks_readiness_without_interrupting_ptp(self):
        self.assertTrue(self.converge()['ready'])
        self.offset = -112_000
        for instant in range(110, 115):
            self.mono = instant
            self.assertFalse(self.clock._sample()['ready'])
            self.assertFalse(self.clock.gated)
        self.offset = 0
        self.mono = 115
        self.assertFalse(self.clock._sample()['ready'])
        self.mono = 116
        self.assertFalse(self.clock._sample()['ready'])
        self.mono = 117
        self.assertTrue(self.clock._sample()['ready'])
        self.offset = -1_000_000
        self.assertFalse(self.clock._sample()['ready'])
        self.assertTrue(self.clock.gated)

    def test_admin_down_closes_gate_and_later_carrier_up_recovers(self):
        self.assertTrue(self.converge()['ready'])
        with patch('clock_control.Path.read_text', side_effect=[OSError(errno.EINVAL, 'Invalid argument'), '0x1002']):
            result = self.clock._sample()
        self.assertEqual(result['reason'], 'waiting_carrier')
        self.assertTrue(self.clock.gated)
        self.assertFalse(result['ready'])
        self.assertTrue(self.converge()['ready'])

    def test_phc_device_disappearance_is_not_reclassified_as_carrier_wait(self):
        with patch('clock_control.time.clock_gettime_ns', side_effect=OSError(errno.ENODEV, 'No such device')):
            with self.assertRaises(OSError) as caught:
                self.clock._sample()
            self.assertEqual(caught.exception.errno, errno.ENODEV)

    def test_liveness_does_not_depend_on_precision(self):
        self.clock.helpers = [types.SimpleNamespace(alive=lambda: True)]*2
        self.clock.monitor_error = None
        self.clock.log_status['ready'] = False
        self.assertTrue(self.clock.healthy())
        self.clock.helpers[1] = types.SimpleNamespace(alive=lambda: False)
        self.assertFalse(self.clock.healthy())

class CarrierRead(unittest.TestCase):
    def setUp(self):
        self.clock = ClockSync.__new__(ClockSync)
        self.clock.cfg = {'interface': 'test0'}

    def test_admin_down_einval_waits_but_up_einval_fails(self):
        with patch('clock_control.Path.read_text', side_effect=[OSError(errno.EINVAL, 'Invalid argument'), '0x1002']):
            self.assertFalse(self.clock._carrier())
        with patch('clock_control.Path.read_text', side_effect=[OSError(errno.EINVAL, 'Invalid argument'), '0x1003']):
            with self.assertRaises(OSError) as caught:
                self.clock._carrier()
            self.assertEqual(caught.exception.errno, errno.EINVAL)

    def test_unrelated_io_and_disappeared_interface_are_not_hidden(self):
        for code in [errno.EIO, errno.ENOENT, errno.ENODEV]:
            with self.subTest(errno=code), patch('clock_control.Path.read_text', side_effect=OSError(code, 'read failed')):
                with self.assertRaises(OSError) as caught:
                    self.clock._carrier()
                self.assertEqual(caught.exception.errno, code)

class HelperLifecycle(unittest.TestCase):
    def test_real_log_parser_requires_three_precise_fresh_locked_samples(self):
        clock = ClockSync.__new__(ClockSync)
        lines = ['[97] offset 99 s2', '[98] offset -99 s2', '[99] offset 12 s2']
        clock._tail = lambda _: '\n'.join(lines)
        with patch('clock_control.time.monotonic', return_value=100):
            self.assertTrue(clock._log_status()['ready'])
            lines[-1] = '[99] offset 100000 s2'
            self.assertFalse(clock._log_status()['ready'])
            lines[-1] = '[99] offset 0 s1'
            self.assertFalse(clock._log_status()['ready'])
            lines[-1] = '[96] offset 0 s2'
            self.assertFalse(clock._log_status()['ready'])
            lines.pop()
            self.assertFalse(clock._log_status()['ready'])

    def test_gate_is_scoped_and_pauses_only_ptp(self):
        clock = ClockSync.__new__(ClockSync)
        clock.cfg = {'interface': 'enP2p1s0'}
        clock.gated = None
        events = []
        clock.helpers = [types.SimpleNamespace(
            alive=lambda: True,
            pause=lambda: events.append(('signal', signal.SIGSTOP)),
            process=types.SimpleNamespace(send_signal=lambda sig: events.append(('signal', sig))),
        )]
        def run(command, **kwargs):
            if 'input' in kwargs:
                events.append(('nft', kwargs['input']))
            return types.SimpleNamespace(returncode=1)
        with patch('clock_control.subprocess.run', side_effect=run):
            clock.gate(True)
            clock.gate(False)
        self.assertEqual([kind for kind, _ in events], ['signal', 'nft', 'nft', 'signal'])
        self.assertEqual(events[0][1], signal.SIGSTOP)
        self.assertIn('oifname "enP2p1s0" udp dport { 319, 320 } drop', events[1][1])
        self.assertNotIn('drop', events[2][1])
        self.assertEqual(events[3][1], signal.SIGCONT)

    def test_suspended_helper_stops_and_actual_exit_is_detected(self):
        with tempfile.TemporaryDirectory() as folder:
            helper = Helper([sys.executable, '-c', 'import time; time.sleep(30)'], Path(folder)/'helper.log')
            helper.pause()
            self.assertTrue(helper.alive())
            status = Path(f'/proc/{helper.process.pid}/status').read_text()
            self.assertIn('T (stopped)', status)
            helper.stop()
            self.assertFalse(helper.alive())
            exited = Helper([sys.executable, '-c', 'raise SystemExit(7)'], Path(folder)/'exit.log')
            exited.process.wait(timeout=3)
            self.assertFalse(exited.alive())
            self.assertEqual(exited.process.returncode, 7)
            exited.stop()

if __name__ == '__main__': unittest.main()
