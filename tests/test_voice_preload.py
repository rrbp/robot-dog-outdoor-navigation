"""Workstation checks for startup, ownership and failed voice preload. No ROS, CUDA or audio."""
import asyncio
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import MagicMock, patch
from types import SimpleNamespace
from urllib.error import URLError

from aiohttp.test_utils import TestClient, TestServer

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'tests/voice_web'), str(ROOT/'application/web_console')]
from voice_bridge import VoiceService
import server as speech_server
from inference_process import WORKER

spec = importlib.util.spec_from_file_location("workbench_http", ROOT/"application/web_console/server.py")
workbench = importlib.util.module_from_spec(spec)
spec.loader.exec_module(workbench)

class PreloadTests(unittest.TestCase):
    def test_default_local_live_workbench_starts_models_once_before_browser(self):
        bound = MagicMock()
        bound.server_address = ("127.0.0.1", 8770)
        http = MagicMock()
        http.return_value.__enter__.return_value = bound
        model, voice, workflow, bridge, field = (MagicMock() for _ in range(5))
        def served():
            model.start.assert_called_once_with()
            voice.preload.assert_called_once_with()
            workflow.start_field.assert_not_called()
            workflow.start_mapping.assert_not_called()
            voice.ensure.assert_not_called()
            field.send.assert_not_called()
        bound.serve_forever.side_effect = served
        with patch.dict(os.environ, {"ROBOTDOG_WEB_INPUT": "live", "ROBOTDOG_WEB_SIM_TIME": "0",
                                    "ROBOTDOG_WEB_BIND": "127.0.0.1"}),              patch.dict(sys.modules, {"ros_bridge":SimpleNamespace(Bridge=lambda **kw:bridge),
                 "workflow":SimpleNamespace(Workflow=lambda *a, **kw:workflow),
                 "field_agent": SimpleNamespace(FieldAgent=lambda *a:field)}),              patch.object(workbench,"ModelRuntime",return_value=model),              patch.object(workbench,"VoiceService",return_value=voice),              patch.object(workbench,"ThreadingHTTPServer",http),              patch.object(workbench,"Thread"), patch.object(workbench.signal,"signal"):
            workbench.main()
        voice.close.assert_called_once_with()
        model.close.assert_called_once_with()

    def test_concurrent_preload_single_process_and_explicit_release(self):
        with tempfile.TemporaryDirectory() as tmp:
            s=VoiceService(tmp)
            process=MagicMock()
            process.poll.return_value=None
            process.wait.side_effect=lambda: setattr(process.poll, "return_value", 0)
            with patch.object(s,'health',side_effect=URLError("offline")),                  patch("voice_bridge.subprocess.Popen",return_value=process) as spawn:
                threads=[threading.Thread(target=s.preload) for _ in range(8)]
                for th in threads: th.start()
                for th in threads: th.join()
                spawn.assert_called_once()
                s.unload()
                s.close()
                process.terminate.assert_called_once()
                self.assertIsNone(s.owner_fd)
                self.assertIsNone(s.process)

    def test_child_exit_is_error_and_is_not_restarted_by_poll(self):
        with tempfile.TemporaryDirectory() as tmp:
            s=VoiceService(tmp)
            s.process=MagicMock()
            s.process.poll.return_value=None
            with patch.object(s.http,'open',side_effect=URLError("worker offline")),                  patch.object(s,'health',return_value={"worker_error":"exit=-9"}),                  patch("voice_bridge.subprocess.Popen") as spawn:
                for _ in range(3):
                    self.assertEqual(s.snapshot(),{"phase":"error","message":"exit=-9","owned":True})
                spawn.assert_not_called()


class WorkerTests(unittest.IsolatedAsyncioTestCase):
    async def test_low_memory_reports_failure_without_repeated_loading(self):
        app=speech_server.create_app(board_audio=False)
        with patch.object(speech_server,"load_voice",side_effect=MemoryError("allocation failed")) as load,              self.assertLogs(speech_server.LOG, level="ERROR"):
            async with TestClient(TestServer(app)) as http:
                for _ in range(25):
                    async with http.get('/health') as resp:
                        health=await resp.json()
                    if health.get('models')=='error':break
                    await asyncio.sleep(.01)
                self.assertEqual(health['models'],'error')
                self.assertEqual(health['message'],'allocation failed')
                self.assertFalse(health['busy'])
                for _ in range(2):
                    async with http.get('/health') as resp: await resp.json()
                load.assert_called_once()

    async def test_dead_worker_is_visible_from_board_health(self):
        app=speech_server.create_app(board_audio=True)
        app[WORKER]=SimpleNamespace(returncode=-9)
        async with TestClient(TestServer(app)) as http:
            async with http.get('/health') as resp: result=await resp.json()
            self.assertIn('-9',result['worker_error'])
            self.assertFalse(result['busy'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
