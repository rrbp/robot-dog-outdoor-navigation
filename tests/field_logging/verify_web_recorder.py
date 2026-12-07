"""Exercise web field recording ownership with fake children and no ROS or hardware."""
import json
from pathlib import Path
import os
import signal
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "application"), str(ROOT / "application/web_console")]

from workflow import FIELD_BAG_TOPICS, Workflow


class Child:
    def __init__(self, output=None):
        self.output = output
        self.returncode = None

    def poll(self):
        return self.returncode

    def send_signal(self, sent):
        assert sent == signal.SIGINT
        if self.output:
            self.output.mkdir(parents=True)
            (self.output / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
        self.returncode = 0

    def wait(self, timeout):
        return self.returncode


class FakeWorkflow(Workflow):
    def __init__(self, root, field_agent):
        super().__init__(root, Mock(), use_sim_time=False, field_agent=field_agent)
        self.meta_path = root / "map_meta.yaml"
        self.meta_path.write_text("frame: map\n")
        self.state.update(phase="localizing", mode="localization", session_id="saved_map_session")
        self.inputs["phase"] = "running"
        self.recorder_commands = []
        self.lifecycle = []
        self.fail_field = False
        self.fail_recorder = False
        for role in ("odometry", "rtab", "map", "planner"):
            self._launch(role)

    def _launch(self, role, **kwargs):
        if role == "field" and self.fail_field:
            raise OSError("synthetic field launch failure")
        log = self.runs / self.state["session_id"] / f"{role}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        if role == "field":
            self.startup_status_file = kwargs["startup_status_file"]
        self.lifecycle.append(("start", role))
        self.children[role] = Child(), log

    def _spawn(self, args, log, **kwargs):
        self.recorder_commands.append(args)
        if self.fail_recorder:
            raise OSError("synthetic recorder launch failure")
        self.lifecycle.append(("start", "field_bag"))
        return Child(Path(args[args.index("-o") + 1]))

    def _stop(self, role, **kwargs):
        if role not in self.children:
            return
        self.lifecycle.append(("stop", role))
        if role == "field_bag":
            super()._stop(role, **kwargs)
        else:
            self.children.pop(role)


class FieldBagTest(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        env = patch.dict(os.environ, ROS_DOMAIN_ID="127")
        env.start()
        self.addCleanup(env.stop)
        modules = patch.dict(sys.modules, outdoor_field_session=SimpleNamespace(clock_state=lambda: (True, "")))
        modules.start()
        self.addCleanup(modules.stop)
        self.agent = Mock()
        self.agent.stop.return_value = {"message": "disarmed"}
        self.workflow = FakeWorkflow(Path(work.name), self.agent)
        self.addCleanup(lambda: None if self.workflow.closing.is_set() else self.workflow.close())

    def start(self, *, ready=True):
        self.workflow.start_field()
        self.workflow.pending.result(timeout=2)
        state = self.workflow.snapshot()
        if state["phase"] == "field_starting":
            self.assertEqual(self.workflow.startup_status_file.parent, self.workflow.runs / "saved_map_session")
            self.assertEqual(json.loads(self.workflow.startup_status_file.read_text())["phase"],
                             "waiting_localization")
            if ready:
                self.report_startup("ready")
                state = self.workflow.snapshot()
                self.assertEqual(state["phase"], "field_navigating")
        return state

    def report_startup(self, phase, message=""):
        status = self.workflow.startup_status_file
        temporary = status.with_suffix(".tmp")
        temporary.write_text(json.dumps({"phase": phase, "message": message}), encoding="utf-8")
        temporary.replace(status)

    def test_explicit_entry_stop_and_repeat_create_distinct_bags(self):
        self.assertEqual(self.workflow.recorder_commands, [])
        first = self.start()["field_recording"]
        command, = self.workflow.recorder_commands
        self.assertEqual(command[:5], ["ros2", "bag", "record", "-s", "mcap"])
        self.assertIn("--include-hidden-topics", command)
        self.assertEqual(command[command.index("--topics") + 1:], list(FIELD_BAG_TOPICS))
        self.assertTrue({"/plan", "/plan_smoothed", "/tf_static", "/grid_nav/cmd_vel",
                         "/navigate_to_pose/_action/feedback", "/agent/tool_trace"} <= set(FIELD_BAG_TOPICS))
        self.assertTrue({
            "/parameter_events", "/navigation/obstacles", "/local_costmap/published_footprint",
            "/local_costmap/costmap_raw", "/local_costmap/costmap_raw_updates",
            "/global_costmap/costmap_raw", "/global_costmap/costmap_raw_updates",
        } <= set(FIELD_BAG_TOPICS))
        self.assertFalse(any(topic.startswith(("/sensors/", "/camera/")) for topic in FIELD_BAG_TOPICS))
        self.assertEqual(first["status"], "recording")
        self.assertEqual(self.workflow.lifecycle[-2:], [("start", "field_bag"), ("start", "field")])
        self.workflow.stop_field()
        self.workflow.pending.result(timeout=2)
        self.assertEqual(self.workflow.lifecycle[-3:], [("stop", "field"), ("stop", "field_bag"), ("start", "planner")])
        self.assertTrue((self.workflow.root / first["bag"] / "metadata.yaml").is_file())
        self.assertEqual(self.workflow.snapshot()["field_recording"]["status"], "saved")
        self.agent.stop.assert_called_once()
        second = self.start()["field_recording"]
        self.assertNotEqual(first["bag"], second["bag"])
        self.workflow.close()
        self.assertTrue((self.workflow.root / second["bag"] / "metadata.yaml").is_file())
        self.assertEqual(self.workflow.children, {})

    def test_field_launch_error_flushes_recorder(self):
        self.workflow.fail_field = True
        self.start()
        self.workflow.pending.result(timeout=2)
        state = self.workflow.snapshot()
        self.assertEqual(state["phase"], "localizing")
        self.assertEqual(state["field_recording"]["status"], "saved")
        self.assertNotIn("field_bag", self.workflow.children)
        self.assertTrue(self.workflow.field_done.is_set())
        self.agent.set_session.assert_called_with(None)

    def test_native_startup_failure_flushes_waiting_recorder(self):
        state = self.start(ready=False)
        self.assertEqual(state["phase"], "field_starting")
        self.assertEqual(state["field_recording"]["status"], "recording")
        self.report_startup("failed", "synthetic native lifecycle failure")
        self.workflow.snapshot()
        self.workflow.pending.result(timeout=2)
        stopped = self.workflow.snapshot()
        self.assertEqual(stopped["phase"], "localizing")
        self.assertIn("synthetic native lifecycle failure", stopped["message"])
        self.assertEqual(stopped["field_recording"]["status"], "saved")
        self.agent.stop.assert_called_once()

    def test_field_process_exit_flushes_recorder(self):
        first = self.start()
        self.workflow.children["field"][0].returncode = 1
        self.workflow.snapshot()
        self.workflow.pending.result(timeout=2)
        self.assertEqual(self.workflow.snapshot()["field_recording"]["status"], "saved")
        self.assertTrue((self.workflow.root / first["field_recording"]["bag"] / "metadata.yaml").is_file())
        self.agent.stop.assert_called_once()

    def test_recorder_failures_are_visible_and_field_can_continue(self):
        self.workflow.fail_recorder = True
        state = self.start()
        self.assertEqual(state["phase"], "field_navigating")
        self.assertEqual(state["field_recording"]["status"], "failed")
        self.workflow.stop_field()
        self.workflow.pending.result(timeout=2)
        self.workflow.fail_recorder = False
        self.start()
        self.workflow.children["field_bag"][0].returncode = 1
        state = self.workflow.snapshot()
        self.assertEqual(state["phase"], "field_navigating")
        self.assertIn("recorder exited (1)", state["field_recording"]["message"])


if __name__ == "__main__":
    unittest.main()
