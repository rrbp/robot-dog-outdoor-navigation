"""Prefill just the real Qwen system/tool prefix without opening a chat."""
import json
import re
from pathlib import Path
from urllib.request import ProxyHandler, Request, build_opener

from jinja2 import Environment

from dog_nav_agent.agent import AgentCore
from dog_nav_agent.tools import request_tools


def system_template(path):
    # Render only the installed template's system/tools section. Its dialog
    # section explicitly requires a user message and is intentionally excluded.
    head, boundary, _ = path.read_text().partition("{%- set ns = namespace(multi_step_tool=")
    if not boundary:
        raise ValueError("当前 Qwen 模板没有预期的系统段边界")
    env = Environment(trim_blocks=True, lstrip_blocks=True)
    # transformers uses unescaped Unicode, preserving the tool schema key order.
    env.filters["tojson"] = lambda value: json.dumps(value, ensure_ascii=False)
    return env.from_string(head)


def prefill(model, base_url, cancelled):
    http = build_opener(ProxyHandler({}))

    def post(route, **fields):
        body = json.dumps({"model": model, **fields}).encode()
        request = Request(base_url + route, body, {"Content-Type": "application/json"})
        with http.open(request, timeout=60) as response:
            return json.load(response)

    with http.open(base_url + "/metrics", timeout=5) as response:
        metric = next((line.decode() for line in response if line.startswith(b"vllm:cache_config_info{")), "")
    if 'enable_prefix_caching="True"' not in metric:
        return "当前模型未启用前缀缓存；下次启动已停止的托管容器时会更新。"
    block_size = int(re.search(r'[{,]block_size="(\d+)"', metric).group(1))
    template = system_template(Path.home() / "models" / model / "chat_template.jinja")
    system = AgentCore(None, None, {"max_tool_calls_per_turn": 8, "prefer_model_reply": True}).system
    lengths = []
    for tools in (request_tools(), request_tools(resume=True), request_tools(pause=True), []):
        if cancelled():
            return ""
        text = template.render(messages=[system], tools=tools)
        tokens = post("/tokenize", prompt=text)["tokens"]
        end = len(tokens) // block_size * block_size
        if end and not cancelled():
            # vLLM's echo-only completion precomputes the exact prefix; no new
            # text is returned. The bounded result never goes to an Agent or TTS.
            post("/v1/completions", prompt=tokens[:end], max_tokens=0, echo=True)
            lengths.append(end)
    return "固定前缀已预热（" + "/".join(map(str, lengths)) + " tokens）。"
