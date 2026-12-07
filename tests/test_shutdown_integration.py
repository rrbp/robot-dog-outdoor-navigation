"""No ROS, sensor or replay execution: native outcome and shell-lifecycle unit tests."""
import ast
import importlib.util
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('launch_outcome', ROOT / 'application/outdoor_navigation/launch_outcome.py')
outcome = importlib.util.module_from_spec(spec)
spec.loader.exec_module(outcome)
RUNNER = (ROOT / 'tests/raw_720/run_mapping.sh').read_text(encoding='utf-8')


def extract_function(path, name, namespace):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    function = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == name)
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), 'exec'), namespace)
    return namespace[name]


class OutcomeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / 'rtab.processes.jsonl'
        self.path.write_text('')

    def record(self, code=0):
        event = SimpleNamespace(pid=123, process_name='rtabmap-2', returncode=code)
        outcome.record_process_event(self.path, 'start', event)
        outcome.record_process_event(self.path, 'exit', event)

    def test_clean_native_exit(self):
        self.record()
        self.assertEqual(outcome.require_clean_exit(self.path, 0), {'rtabmap-2': 0})

    def test_child_failure_even_when_launch_exits_zero(self):
        for code in (-6, -11, -9, 1):
            with self.subTest(code=code):
                self.path.write_text('')
                self.record(code)
                with self.assertRaisesRegex(RuntimeError, str(code)):
                    outcome.require_clean_exit(self.path, 0)

    def test_launch_failure(self):
        self.record()
        with self.assertRaisesRegex(RuntimeError, 'launch exited with 2'):
            outcome.require_clean_exit(self.path, 2)

    def test_missing_exit_is_not_success(self):
        outcome.record_process_event(self.path, 'start', SimpleNamespace(pid=123, process_name='rtabmap-2'))
        with self.assertRaisesRegex(RuntimeError, 'Incomplete'):
            outcome.require_clean_exit(self.path, 0)

    def test_empty_record_is_not_success(self):
        with self.assertRaisesRegex(RuntimeError, 'Incomplete'):
            outcome.require_clean_exit(self.path, 0)

    def test_exit_callback_records_during_shutdown(self):
        namespace = dict(record_process_event=outcome.record_process_event,
                         LaunchConfiguration=lambda name: SimpleNamespace(perform=lambda context: str(self.path)))
        callback = extract_function(ROOT / 'application/web_console/console_session.launch.py', 'process_exited', namespace)
        event = SimpleNamespace(pid=123, process_name='rtabmap-2', returncode=-6)
        self.assertEqual(callback(event, SimpleNamespace(is_shutdown=True)), [])
        self.assertEqual(json.loads(self.path.read_text())['returncode'], -6)

    def test_web_rejects_crash_after_save_done(self):
        self.record(-6)
        log = self.path.with_name('rtab.log')
        log.write_text('Saving database/long-term memory...done!\n')
        def absent_group(*args):
            raise ProcessLookupError()
        namespace = dict(os=SimpleNamespace(killpg=absent_group), signal=signal, subprocess=subprocess,
                         require_clean_exit=outcome.require_clean_exit)
        stop = extract_function(ROOT / 'application/web_console/workflow.py', '_stop', namespace)
        process = SimpleNamespace(poll=lambda: 0, returncode=0, pid=123)
        workflow = SimpleNamespace(children={'rtab': (process, log)}, state={'mode': 'mapping'}, root=log.parent)
        with self.assertRaisesRegex(RuntimeError, 'rtabmap-2'):
            stop(workflow, 'rtab', require_flush=True)

    def test_web_accepts_clean_close_and_save(self):
        self.record()
        log = self.path.with_name('rtab.log')
        log.write_text('Saving database/long-term memory...done!\n')
        def absent_group(*args):
            raise ProcessLookupError()
        namespace = dict(os=SimpleNamespace(killpg=absent_group), signal=signal, subprocess=subprocess,
                         require_clean_exit=outcome.require_clean_exit)
        stop = extract_function(ROOT / 'application/web_console/workflow.py', '_stop', namespace)
        process = SimpleNamespace(poll=lambda: 0, returncode=0, pid=123)
        workflow = SimpleNamespace(children={'rtab': (process, log)}, state={'mode': 'mapping'}, root=log.parent)
        stop(workflow, 'rtab', require_flush=True)
        self.assertEqual(workflow.children, {})

    def test_observer_propagates_runner_exit_after_finally(self):
        tree = ast.parse((ROOT / 'tests/raw_720/observe_run.py').read_text())
        self.assertIsInstance(tree.body[-2], ast.Try)
        self.assertTrue(tree.body[-2].finalbody)
        self.assertIsInstance(tree.body[-1], ast.Raise)
        code = compile(ast.Module(body=[tree.body[-1]], type_ignores=[]), '<observer exit>', 'exec')
        for native, shell in [(0, 0), (3, 3), (-9, 137)]:
            with self.subTest(code=native), self.assertRaises(SystemExit) as caught:
                exec(code, {'runner': SimpleNamespace(returncode=native)})
            self.assertEqual(caught.exception.code, shell)


class ShellTests(unittest.TestCase):
    def test_group_wait_and_escalation_are_bounded(self):
        functions = RUNNER.split('wait_for_groups() {', 1)[1].split('\ncleanup() {', 1)[0]
        functions = 'wait_for_groups() {' + functions
        # Fake shell primitives: no real process is signalled and no real sleep occurs.
        harness = r'''
mode=$1
mock_alive=0
native=0
signals=''
if [[ $mode == failed ]]; then native=3; fi
if [[ $mode == term || $mode == kill || $mode == stuck ]]; then mock_alive=1; fi
kill() {
  if [[ $1 == -0 ]]; then [[ $mock_alive == 1 ]]; return; fi
  signals="$signals $1"
  if [[ $mode == term && $1 == -TERM ]]; then mock_alive=0; fi
  if [[ $mode == kill && $1 == -KILL ]]; then mock_alive=0; fi
  return 0
}
sleep() { SECONDS=$((SECONDS+1)); }
wait() { return "$native"; }
status=0
wait_owned 0 123 || status=$?
printf 'status=%s signals=%s\n' "$status" "$signals"
'''
        for mode, status, signals in [('clean', 0, ''), ('failed', 3, ''),
                                      ('term', 124, '-TERM'), ('kill', 124, '-TERM -KILL'),
                                      ('stuck', 124, '-TERM -KILL')]:
            with self.subTest(mode=mode):
                result = subprocess.run(['/bin/bash', '-c', 'set -eo pipefail\n' + functions + harness, '_', mode],
                                        text=True, capture_output=True, timeout=3)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(f'status={status} signals=', result.stdout)
                self.assertEqual(result.stdout.strip().split('signals=')[1].strip(), signals)

    def test_failed_overlay_does_not_execute_ros(self):
        command = re.search(r"setsid bash -c '([^']+)' _", RUNNER).group(1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            fake = path / 'ros2'
            fake.write_text('#!/bin/sh\necho WRONG_WRAPPER_STARTED\n')
            fake.chmod(0o755)
            result = subprocess.run(['/bin/bash', '-c', command, '_'], cwd=path,
                                    env=dict(os.environ, PATH=str(path) + ':' + os.environ['PATH']),
                                    text=True, capture_output=True, timeout=3)
            self.assertNotEqual(result.returncode, 0)
            self.assertNotIn('WRONG_WRAPPER_STARTED', result.stdout)


if __name__ == '__main__':
    unittest.main(verbosity=2)
