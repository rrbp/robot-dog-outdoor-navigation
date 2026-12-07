"""Local client for the workbench Agent's incremental reply and prerecorded tool cue."""
from contextlib import suppress
from functools import lru_cache
import json
import os
from pathlib import Path
import wave

from aiohttp import ClientError, ClientSession, ClientTimeout


@lru_cache(maxsize=1)
def notice_audio():
    import numpy as np
    path = Path(__file__).with_name("assets") / "map_query_notice.wav"
    with wave.open(str(path), "rb") as audio:
        if (audio.getframerate(), audio.getnchannels(), audio.getsampwidth()) != (24000, 1, 2):
            raise ValueError(f"Unexpected notice PCM format: {path}")
        return np.frombuffer(audio.readframes(audio.getnframes()), "<i2").astype("float32") / 32768


async def read_reply(client_id, map_context, text, source, event):
    """Pass events on arrival; cancel the same server turn if its listener leaves."""
    url = os.environ.get("DOGNAV_WEB_AGENT_URL", "http://127.0.0.1:8770").rstrip("/") + "/api/v1/agent/"
    context = {key: map_context.get(key) for key in ("session_id", "map_version")}
    async with ClientSession(headers={"X-Console-Client": client_id}, timeout=ClientTimeout(total=None)) as client:
        async with client.post(url + "order", json={}) as response:
            response.raise_for_status()
            order = (await response.json())["order"]
        request = dict(context, text=text, source=source, order=order, speak_tool_notice=True, replace_active=True)
        finished = False
        try:
            async with client.post(url + "chat", json=request) as response:
                if response.status >= 400:
                    details = await response.json()
                    raise RuntimeError(details.get("message") or response.reason)
                async for line in response.content:
                    frame = json.loads(line)
                    if frame["type"] == "error":
                        raise RuntimeError(frame["message"])
                    event(frame)
                    if frame["type"] == "final":
                        finished = True
                        return
                raise RuntimeError("Agent 的回复连接在定稿前中断。")
        finally:
            if not finished:
                with suppress(ClientError, OSError, TimeoutError):
                    async with client.post(url + "interrupt", json={"order": order}):
                        pass
