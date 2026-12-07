"""Paraformer INT8 -> existing Qwen stream -> native CosyVoice3 text/audio streams."""

import asyncio
from concurrent.futures import ThreadPoolExecutor
from contextlib import aclosing, closing
from datetime import datetime, timezone
from pathlib import Path
from queue import Empty, Queue
import sys
from threading import Event

import soundfile as sf

from dog_nav_agent.llm import LLM
from . import config, tts
from .asr import SAMPLE_RATE, SpeechStart, StreamingASR


async def reply(messages, llm, model, executor, cancel, write_pcm, on_text=None):
    """A single queue adapts the native async Qwen stream to native sync CosyVoice."""
    words = Queue()
    answer = []
    reply_text_complete = Event()

    def text_stream():
        while not cancel.is_set():
            try:
                text = words.get(timeout=0.1)  # Also wake when native TTS cancels after an error.
            except Empty:
                continue
            if text is None or cancel.is_set():
                return
            yield text

    def speak():
        with closing(tts.synthesize(model, text_stream(), cancel,
                                    reply_text_complete=reply_text_complete)) as chunks:
            for pcm in chunks:
                write_pcm(pcm)

    async def generate():
        try:
            async with aclosing(llm.chat_stream(messages)) as deltas:
                async for delta in deltas:
                    if "content" in delta:
                        text = delta["content"]
                        answer.append(text)
                        print(text, end="", flush=True)
                        words.put(text)
                        if on_text is not None:
                            await on_text(text)
            if not cancel.is_set() and any(piece.strip() for piece in answer):
                reply_text_complete.set()
        finally:
            words.put(None)

    audio = asyncio.get_running_loop().run_in_executor(executor, speak)

    async def wait_audio():
        await asyncio.shield(audio)

    try:
        async with asyncio.TaskGroup() as group:
            group.create_task(generate())
            group.create_task(wait_audio())
    finally:
        cancel.set()
        words.put(None)
        await asyncio.shield(audio)  # Executor ownership remains here even before child startup.
    print(flush=True)
    return "".join(answer)


def transcribe(path):
    asr = StreamingASR(config.ASR_MODEL)
    pieces = []
    with sf.SoundFile(path) as audio:
        for pcm in audio.blocks(blocksize=int(audio.samplerate * config.BLOCK_SECONDS),
                                dtype="float32", always_2d=True):
            text, endpoint = asr.accept(pcm[:, 0].copy(), audio.samplerate)
            print("ASR", "final" if endpoint else "partial", text, flush=True)
            if endpoint:
                pieces.append(text)
    text, _ = asr.finish()
    pieces.append(text)
    return " ".join(pieces).strip()


async def microphone(llm, model, executor):
    from .audio import Mic, Playback

    asr = StreamingASR(config.ASR_MODEL)
    speech = SpeechStart(config.VAD_MODEL)
    messages = [{"role": "system", "content": config.SYSTEM_PROMPT}]
    tasks = set()
    active = None
    previous_partial = ""
    with Mic(config.INPUT_DEVICE, config.INPUT_RATE, config.INPUT_CHANNELS,
             config.INPUT_CHANNEL, int(config.INPUT_RATE * config.BLOCK_SECONDS)) as read_mic, \
         Playback(config.OUTPUT_DEVICE, config.OUTPUT_RATE, config.OUTPUT_CHANNELS,
                  int(config.OUTPUT_RATE * config.BLOCK_SECONDS)) as player:

        async def answer(snapshot, cancel, token):
            text = await reply(snapshot, llm, model, executor, cancel,
                               lambda pcm: player.write(token, pcm))
            player.finish(token)
            while player.queued(token):
                player.check()
                await asyncio.sleep(config.BLOCK_SECONDS)
            await asyncio.sleep(player.stream.latency + config.BLOCK_SECONDS)
            messages.append({"role": "assistant", "content": text})

        def interrupt():
            if active is not None and not active[0].done() and not active[0].cancelling():
                task, cancel = active
                player.cancel()
                cancel.set()
                task.cancel()
                print("VOICE interrupted", flush=True)

        try:
            while True:
                # Closing PortAudio waits for the current read, not for an abandoned thread.
                reading = asyncio.create_task(asyncio.to_thread(read_mic))
                try:
                    pcm = await asyncio.shield(reading)
                except asyncio.CancelledError:
                    await reading
                    raise
                player.check()
                for task in tuple(tasks):
                    if task.done():
                        tasks.remove(task)
                        if not task.cancelled():
                            task.result()  # Surface Qwen/TTS failures in the main task.
                if speech.accept(pcm):
                    interrupt()
                text, endpoint = asr.accept(pcm, SAMPLE_RATE)
                if text != previous_partial:
                    print("ASR", text, flush=True)
                    previous_partial = text
                if endpoint:
                    previous_partial = ""
                    # A native silence endpoint has no utterance to send to Qwen.
                    if text:
                        interrupt()
                        messages.append({"role": "user", "content": text})
                        snapshot = [message.copy() for message in messages]
                        cancel = Event()
                        token = player.begin(model.sample_rate)
                        task = asyncio.create_task(answer(snapshot, cancel, token))
                        tasks.add(task)
                        active = (task, cancel)
        finally:
            interrupt()
            # Canceled turns still join their native TTS worker before device teardown.
            if tasks:
                await asyncio.wait(tasks)
            for task in tasks:
                if not task.cancelled():
                    task.result()


async def main():
    mode = sys.argv[1]
    if mode == "devices":
        import sounddevice
        print(sounddevice.query_devices())
        return
    if mode not in ("text", "wav", "mic"):
        raise ValueError("Use: text <text> [output.wav] | wav <input.wav> [output.wav] | mic | devices")
    llm = LLM(base_url=config.QWEN_URL, model=config.QWEN_MODEL)
    model = tts.load(config.TTS)
    with ThreadPoolExecutor(max_workers=1) as executor:
        if mode == "mic":
            await microphone(llm, model, executor)
        else:
            text = sys.argv[2] if mode == "text" else transcribe(sys.argv[2])
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
            output = Path(sys.argv[3]) if len(sys.argv) > 3 else config.ROOT / "runs/voice" / (stamp + ".wav")
            output.parent.mkdir(parents=True, exist_ok=True)
            messages = [{"role": "system", "content": config.SYSTEM_PROMPT},
                        {"role": "user", "content": text}]
            print("USER", text, flush=True)
            with sf.SoundFile(output, "w", samplerate=model.sample_rate, channels=1,
                              subtype="PCM_16") as audio:
                await reply(messages, llm, model, executor, Event(), audio.write)
            print("WAV", output, flush=True)


if __name__ == "__main__":
    asyncio.run(main())
