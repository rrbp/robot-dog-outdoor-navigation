"""Production warmup renders only the stable system/tools header."""
import json
import sys
import unittest
from io import BytesIO
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "application/web_console"))
sys.path.insert(0, str(ROOT / "navigation_agent/src/dog_nav_agent"))
from dog_nav_agent.tools import request_tools
from prefix_cache import prefill


class SilentPrefillTests(unittest.TestCase):
    def test_warmup_only_sends_full_raw_blocks_no_chat(self):
        calls = []

        class Server:
            def open(self, req, timeout):
                if isinstance(req, str):
                    return BytesIO(b'vllm:cache_config_info{block_size="16",enable_prefix_caching="True"} 1\n')
                data = json.loads(req.data)
                calls.append((req.full_url, data))
                return BytesIO(json.dumps({"tokens": list(range(51))}).encode())

        template = "{{messages[0].content}}|{{tools|tojson}}{%- set ns = namespace(multi_step_tool=true) %}unreachable"
        with patch("prefix_cache.Path.read_text", return_value=template), patch("prefix_cache.build_opener", return_value=Server()):
            result = prefill("Qwen3.5-4B", "http://local", lambda: False)
        self.assertEqual(len(calls), 8)
        self.assertEqual(len({data["prompt"] for _, data in calls[::2]}), 4)
        for (tokenize, prefix), (completion, raw) in zip(calls[::2], calls[1::2]):
            self.assertTrue(tokenize.endswith("/tokenize"))
            self.assertIn("你叫小浙", prefix["prompt"])
            self.assertNotIn("unreachable", prefix["prompt"])
            self.assertTrue(completion.endswith("/v1/completions"))
            self.assertEqual(raw, {"model":"Qwen3.5-4B","prompt":list(range(48)),"max_tokens":0,"echo":True})
        self.assertIn("48/48/48/48", result)

    def test_real_resume_menu_only_adds_resume(self):
        def names(tools):
            return [v["function"]["name"] for v in tools]

        ordinary, resumed = names(request_tools()), names(request_tools(resume=True))
        resumed.remove("resume_navigation")
        self.assertEqual(ordinary, resumed)
        self.assertNotIn("pause_navigation", ordinary)
        self.assertEqual(names(request_tools(status_only=True)), ["get_navigation_status"])

    def test_unavailable_cache_never_issues_inference(self):
        class Server:
            def open(self, req, timeout):
                assert isinstance(req, str) and req.endswith("/metrics")
                return BytesIO(b'vllm:cache_config_info{enable_prefix_caching="False"} 1\n')

        with patch("prefix_cache.build_opener", return_value=Server()):
            self.assertIn("未启用", prefill("Qwen3.5-4B", "http://local", lambda: False))


if __name__ == "__main__":
    unittest.main()
