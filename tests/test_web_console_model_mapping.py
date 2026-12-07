"""Mock-only lifecycle and admission tests; no Docker, ROS, or sensors."""
from pathlib import Path
from subprocess import CompletedProcess
from threading import Barrier, Event, Lock, Thread
from time import monotonic, sleep
from types import ModuleType, SimpleNamespace
import os
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "application/web_console"))
if os.name == "nt":
    sys.modules.setdefault("fcntl", ModuleType("fcntl"))
from model_runtime import ModelRuntime
from server import ApiError, Handler
from workflow import Workflow


def wait_for(predicate):
    deadline = monotonic() + 3
    while monotonic() < deadline:
        if predicate():
            return
        sleep(0.01)
    raise AssertionError("mock lifecycle did not reach the expected state")


class ModelRuntimeTest(unittest.TestCase):
    def setUp(self):
        self.active = False
        self.listening = False
        self.start_entered, self.start_done, self.stop_entered, self.stop_done = (Event() for _ in range(4))
        for target, fake in (
            ("model_runtime.inspect_container", lambda: ("id", True, self.active)),
            ("model_runtime.container_uses_prefix_cache", lambda container_id: True),
            ("model_runtime.port_in_use", lambda: self.listening),
            ("model_runtime.available_models", lambda: []),
            ("model_runtime.docker", self.docker),
        ):
            stub = patch(target, fake)
            stub.start()
            self.addCleanup(stub.stop)
        self.runtime = ModelRuntime()
        self.addCleanup(self.finish)

    def finish(self):
        self.start_done.set()
        self.stop_done.set()
        self.runtime.close()
        self.runtime.worker.join(timeout=3)

    def docker(self, operation, *args, timeout):
        self.assertIsNone(timeout)
        if operation == "start":
            self.start_entered.set()
            self.assertTrue(self.start_done.wait(3))
            self.active = True
        elif operation == "stop":
            self.assertEqual(args, ("--time", "10", "id"))
            self.stop_entered.set()
            self.assertTrue(self.stop_done.wait(3))
            self.active = False
        else:
            raise AssertionError(operation)
        return CompletedProcess([], 0, "", "")

    def test_cancel_inflight_docker_start_and_wait_for_real_exit(self):
        self.runtime.start()
        self.assertTrue(self.start_entered.wait(3))
        self.assertEqual(self.runtime.stop()["phase"], "stopping")
        with self.assertRaises(RuntimeError):
            self.runtime.require_unloaded()
        self.start_done.set()
        self.assertTrue(self.stop_entered.wait(3))
        self.assertTrue(self.active)
        self.assertFalse(self.runtime.snapshot()["unloaded"])
        with self.assertRaises(RuntimeError):
            self.runtime.start()
        self.stop_done.set()
        wait_for(lambda: self.runtime.snapshot()["unloaded"])
        self.runtime.require_unloaded()

    def test_stopped_legacy_container_is_archived_before_cached_model_starts(self):
        operations = []

        def migrate(operation, *args, timeout=5):
            operations.append((operation, args))
            if operation == "run":
                self.active = self.listening = True
            return CompletedProcess([], 0, "", "")

        with patch("model_runtime.container_uses_prefix_cache", return_value=False), \
                patch("model_runtime.docker", side_effect=migrate), \
                patch("model_runtime.available_models", side_effect=lambda: ["Qwen3.5-4B"] if self.active else []), \
                patch("model_runtime.Path.is_file", return_value=True), \
                patch.object(self.runtime, "_start_prefix_warmup"):
            self.runtime.start()
            wait_for(lambda: self.runtime.snapshot()["phase"] == "ready")
        self.assertEqual([op for op, _ in operations], ["rename", "run"])
        self.assertIn("--enable-prefix-caching", operations[1][1])
        flags = operations[1][1]
        self.assertEqual(flags[flags.index("--mamba-cache-mode") + 1], "align")

    def test_mapping_rechecks_running_unready_container_and_port(self):
        wait_for(lambda: self.runtime.snapshot()["unloaded"])
        self.active = True
        with self.assertRaisesRegex(RuntimeError, "确认容器"):
            self.runtime.require_unloaded()
        self.active, self.listening = False, True
        with self.assertRaisesRegex(RuntimeError, "8000"):
            self.runtime.require_unloaded()
        with patch("model_runtime.inspect_container", side_effect=FileNotFoundError("docker")):
            with self.assertRaisesRegex(RuntimeError, "无法确认"):
                self.runtime.require_unloaded()


class AdmissionTest(unittest.TestCase):
    def setUp(self):
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "121"}):
            self.workflow = Workflow(ROOT, Mock(), False)
        self.addCleanup(self.workflow.worker.shutdown)
        self.finished = Event()
        self.addCleanup(self.finished.set)
        self.workflow._start_mapping = Mock(side_effect=lambda *args: self.finished.wait(3))
        self.model = Mock()
        self.loading = False

        def load_model():
            self.loading = True
            return {"phase": "checking"}

        def require_unloaded():
            if self.loading:
                raise RuntimeError("model load has been reserved")

        self.model.start.side_effect = load_model
        self.model.require_unloaded.side_effect = require_unloaded
        self.handler = Handler.__new__(Handler)
        self.handler.server = SimpleNamespace(control=Lock(), workflow=self.workflow,
                                              model=self.model, local_control=True, generation=0)
        self.handler.respond = Mock()
        bundle = patch("server.bundle_path", return_value=ROOT / "map_meta.yaml")
        bundle.start()
        self.addCleanup(bundle.stop)

    def test_concurrent_start_requests_accept_only_one(self):
        barrier = Barrier(3)
        results = []

        def post(parts, data):
            barrier.wait()
            try:
                self.handler.write_api(parts, data)
            except (RuntimeError, ApiError):
                results.append("conflict")
            else:
                results.append("accepted")

        threads = [Thread(target=post, args=(["model", "start"], {})),
                   Thread(target=post, args=(["session", "mapping"], {"name": "test"}))]
        for thread in threads:
            thread.start()
        barrier.wait()
        for thread in threads:
            thread.join(timeout=3)
        self.assertCountEqual(results, ["accepted", "conflict"])
        self.assertNotEqual(self.loading, self.workflow.mapping_active())

    def test_model_blocked_during_mapping_and_residual_mapper(self):
        for phase, mode, residual in (("mapping_starting", "localization", False),
                                      ("mapping", "mapping", True),
                                      ("finalizing", "mapping", False),
                                      ("error", "mapping", True)):
            with self.subTest(phase=phase):
                self.workflow.state.update(phase=phase, mode=mode)
                self.workflow.children = {"rtab": None} if residual else {}
                with self.assertRaises(ApiError) as error:
                    self.handler.write_api(["model", "start"], {})
                self.assertEqual(error.exception.status, 409)
        self.model.start.assert_not_called()
        self.workflow.children.clear()
        self.handler.write_api(["model", "start"], {})
        self.model.start.assert_called_once()

    def test_mapper_parent_exit_does_not_prove_group_exit(self):
        self.workflow.state.update(phase="error", mode="mapping")
        process = Mock(pid=123)
        process.poll.return_value = 0
        self.workflow.children = {"rtab": (process, ROOT / "rtab.log")}
        with patch("workflow.os.killpg", side_effect=[None, ProcessLookupError], create=True) as killpg:
            with self.assertRaisesRegex(RuntimeError, "进程组"):
                self.workflow._stop("rtab")
            self.assertTrue(self.workflow.mapping_active())
            self.workflow._stop("rtab")
            self.assertFalse(self.workflow.mapping_active())
            self.assertEqual(killpg.call_count, 2)

    def test_field_conflicts_do_not_probe_or_stop_model(self):
        self.workflow.state.update(phase="field_cleanup_failed", mode="localization")
        for parts in (["session", "mapping"], ["model", "stop"]):
            with self.assertRaises(ApiError) as error:
                self.handler.write_api(parts, {})
            self.assertEqual(error.exception.status, 409)
        self.model.require_unloaded.assert_not_called()
        self.model.stop.assert_not_called()


if __name__ == "__main__":
    unittest.main()
