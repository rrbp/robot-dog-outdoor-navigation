"""Feed the navigation Agent's actual reply into the existing streaming TTS."""

import asyncio


class ExternalReply:
    def __init__(self):
        self.text = ""
        self.finished = False
        self.available = asyncio.Event()
        self.pieces = asyncio.Queue()

    def update(self, text, final):
        if self.finished:
            return
        if not text.startswith(self.text):
            raise ValueError("Agent 回复与已播报内容不一致")
        suffix = text[len(self.text):]
        if suffix:
            self.pieces.put_nowait(suffix)
        self.text = text
        if final:
            self.finished = True
            self.pieces.put_nowait(None)
        if suffix or final:
            self.available.set()

    async def chat_stream(self, messages):
        while True:
            text = await self.pieces.get()
            if text is None:
                return
            yield {"content": text}
