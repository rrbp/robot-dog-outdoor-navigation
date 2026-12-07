"""Minimal client for the local vLLM OpenAI-compatible server (127.0.0.1 only, manual 2.2 decision 5)."""
import json
import re
import time
import urllib.error
import urllib.request

class LLMError(Exception):
    pass


_PRIVATE_TAGS = ("think", "reasoning", "tool_call", "function", "tool_response")
_HIDDEN = re.compile(
    r"<(think|reasoning|tool_call|function|tool_response)(?=[\s=>])[^>]*>.*?(?:</\1\s*>|\Z)"
    r"|</(?:think|reasoning|tool_call|function|tool_response)\s*>", re.S | re.I)


def _visible(text, final=False):
    """Strip reserved protocol blocks even if a tag spans two SSE chunks."""
    visible = _HIDDEN.sub("", text)
    tag = visible.rfind("<")
    if tag >= 0 and ">" not in visible[tag:]:
        fragment = visible[tag:].lower()
        for name in _PRIVATE_TAGS:
            for marker in ("<" + name, "</" + name):
                if (fragment == marker or
                        fragment.startswith(marker) and fragment[len(marker)] in " =\t\r\n" or
                        not final and marker.startswith(fragment)):
                    return visible[:tag]
    return visible


class LLM:
    def __init__(self, base_url="http://127.0.0.1:8000/v1", model=None, timeout_s=20.0):
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s
        self.last_usage = {}            # "usage" of the last chat response (prompt_tokens etc.)
        self.model = model or self._first_model()

    def _first_model(self):
        try:
            with urllib.request.urlopen(self.base_url + "/models", timeout=self.timeout_s) as r:
                return json.load(r)["data"][0]["id"]
        except (urllib.error.URLError, OSError, KeyError, IndexError, ValueError) as e:
            raise LLMError(f"cannot list models: {e}") from e

    def healthy(self):
        try:
            with urllib.request.urlopen(self.base_url.rsplit("/v1", 1)[0] + "/health", timeout=3) as r:
                return r.status == 200
        except (urllib.error.URLError, OSError):
            return False

    def chat(self, messages, tools=None, tool_choice="auto"):
        """Return (assistant message dict, seconds). Raises LLMError on timeout / HTTP / parse errors."""
        body = {"model": self.model, "messages": messages, "temperature": 0.0, "max_tokens": 512,
                # Qwen3.5 has a thinking mode; the agent never uses it (ignored by non-thinking models)
                "chat_template_kwargs": {"enable_thinking": False}}
        if tools:
            body["tools"] = tools
            body["tool_choice"] = tool_choice
        req = urllib.request.Request(self.base_url + "/chat/completions", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        t0 = time.time()
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
                out = json.load(r)
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise LLMError(str(e)) from e
        self.last_usage = out.get("usage") or {}
        try:
            message = out["choices"][0]["message"]
            if message.get("role", "assistant") != "assistant":
                message = {"role": "assistant", "content": ""}
            elif message.get("content") is not None:
                message["content"] = _visible(message["content"], final=True)
            return message, time.time() - t0
        except (KeyError, IndexError) as e:
            raise LLMError(f"bad response: {out}") from e

    async def chat_stream(self, messages, tools=None, tool_choice="auto"):
        """Yield native assistant delta dicts. Cancel/close the iterator to close the response."""
        import httpx
        from openai import AsyncOpenAI

        request = {
            "model": self.model,
            "messages": messages,
            "temperature": 0.0,
            "max_tokens": 512,
            "extra_body": {"chat_template_kwargs": {"enable_thinking": False}},
            "stream": True,
        }
        if tools:
            request["tools"] = tools
            request["tool_choice"] = tool_choice
        async with AsyncOpenAI(
            base_url=self.base_url,
            api_key="EMPTY",  # Local vLLM has no configured API key.
            max_retries=0,
            timeout=self.timeout_s,
            http_client=httpx.AsyncClient(trust_env=False, timeout=self.timeout_s),
        ) as client:
            async with await client.chat.completions.create(**request) as stream:
                async for chunk in stream:
                    for choice in chunk.choices:
                        yield choice.delta.model_dump(exclude_none=True)

    def stream_answer(self, messages, on_content, tools=None, tool_choice="auto", *, on_tool_start=None):
        """Read vLLM SSE in system Python. Only assistant content reaches the speech callback."""
        body = {"model": self.model, "messages": messages, "temperature": 0.0, "max_tokens": 512,
                "chat_template_kwargs": {"enable_thinking": False}, "stream": True,
                "stream_options": {"include_usage": True}}
        if tools:
            body.update(tools=tools, tool_choice=tool_choice)
        req = urllib.request.Request(self.base_url + "/chat/completions", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        started = time.monotonic()
        text = ""
        emitted = 0
        calls = {}
        role = "assistant"
        self.last_usage = {}
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as response:
                for line in response:
                    if not line.startswith(b"data:"):
                        continue
                    data = line[5:].strip()
                    if data == b"[DONE]":
                        final = _visible(text, final=True)
                        if len(final) > emitted:
                            on_content(final[emitted:])
                        msg = {"role": "assistant", "content": final}
                        if calls:
                            msg["tool_calls"] = [calls[i] for i in sorted(calls)]
                        return msg, time.monotonic() - started
                    chunk = json.loads(data)
                    if chunk.get("error"):
                        raise LLMError(str(chunk["error"]))
                    if chunk.get("usage"):
                        self.last_usage = chunk["usage"]
                    for choice in chunk["choices"]:
                        delta = choice.get("delta", {})
                        role = delta.get("role") or role
                        if role != "assistant":
                            continue
                        if not calls and delta.get("tool_calls") and on_tool_start:
                            on_tool_start()
                        for part in delta.get("tool_calls") or []:
                            call = calls.setdefault(part["index"], {"id":"", "type":"function",
                                                    "function":{"name":"", "arguments":""}})
                            call["id"] += part.get("id") or ""
                            for key in ("name", "arguments"):
                                call["function"][key] += (part.get("function") or {}).get(key) or ""
                        content = delta.get("content")
                        if content:
                            text += content
                            public = _visible(text)
                            if len(public) > emitted:
                                on_content(public[emitted:])
                                emitted = len(public)
        except InterruptedError:
            raise
        except (OSError, ValueError, KeyError) as e:
            raise LLMError(str(e)) from e
        raise LLMError("答案流在结束标记之前断开")
