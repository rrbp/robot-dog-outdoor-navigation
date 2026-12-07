"""Audio evidence from opted-in web voice sessions. Both processes share CLOCK_MONOTONIC."""
from bisect import bisect_right
from contextlib import ExitStack
from datetime import datetime, timezone
from pathlib import Path
from queue import Full, Queue
from threading import Thread
from time import monotonic
import io
import json
import math
import re
import struct
import wave

ROOT = Path(__file__).resolve().parents[2] / "runs/voice_review"
RATE = 16000
INDEX = struct.Struct("<dQI")  # estimated block start on host clock, frame offset, frames
STAMP = struct.Struct("<d")


def session_path(root, session):
    if not re.fullmatch(r"[0-9a-f]{32}", session):
        raise ValueError("录音编号无效")
    return root / session


def save_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    temporary.replace(path)


class Track:
    """One writer per producer. Archive failure never backpressures the audio device."""
    def __init__(self, directory, name, channels):
        self.directory, self.name, self.channels = directory, name, channels
        self.queue = Queue(maxsize=512)
        self.error = None
        self.frames = 0
        self.thread = Thread(target=self._write, name="voice-review-" + name)
        self.thread.start()

    def _submit(self, item):
        if self.error is None:
            try:
                self.queue.put_nowait(item)
            except Full:
                self.error = "录音写入跟不上采集速度，记录已截断"

    def audio(self, timestamp, payload):
        self._submit((timestamp, payload))
        self.frames += len(payload) // (4 * self.channels)

    def event(self, kind, **fields):
        self._submit(dict(kind=kind, mono=monotonic(), sample=self.frames, **fields))

    def _write(self):
        offset = 0
        try:
            with ExitStack() as files:
                pcm, index, events = [files.enter_context((self.directory / (self.name + ext)).open("xb"))
                                      for ext in (".f32", ".idx", ".jsonl")]
                while True:
                    item = self.queue.get()
                    if item is None:
                        break
                    if isinstance(item, dict):
                        events.write((json.dumps(item, ensure_ascii=False) + "\n").encode())
                    else:
                        stamp, payload = item
                        count = len(payload) // (4 * self.channels)
                        pcm.write(payload)
                        index.write(INDEX.pack(stamp, offset, count))
                        offset += count
        except Exception as exc:
            self.error = str(exc)

    def close(self):
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=.1)
                break
            except Full:
                continue
        self.thread.join()
        save_json(self.directory / (self.name + "_end.json"), {"error": self.error})


def open_input(root, session, context, mode, channels, asr_channel, vad_channel):
    folder = session_path(root, session)
    folder.mkdir(parents=True, mode=0o700, exist_ok=False)
    meta = dict(id=session, started=datetime.now(timezone.utc).isoformat(), mode=mode,
                channels=channels, rate=RATE, asr_channel=asr_channel, vad_channel=vad_channel,
                nav_session=str(context.get("session_id") or "")[:96],
                map_version=str(context.get("map_version") or "")[:160],
                field_bag=str(context.get("field_bag") or "")[:256], volume=context.get("volume"))
    save_json(folder / "session.json", meta)
    return Track(folder, "input", channels)


def sessions(root):
    if not root.is_dir():
        return []
    rows = [json.loads(p.read_text()) for p in root.glob("*/session.json")]
    return sorted(rows, key=lambda row: row["started"], reverse=True)


def read_index(folder, track):
    p = folder / (track + ".idx")
    data = p.read_bytes() if p.exists() else b""
    return list(INDEX.iter_unpack(data[:len(data) // INDEX.size * INDEX.size]))


def capture_clock(index):
    # A blocked USB reader can deliver several blocks together. Use one mapping
    # for both the speaker track and event markers, while retaining input order.
    ordered = sorted((stamp, frame) for stamp, frame, _ in index)
    times = [row[0] for row in ordered]
    def frame_at(stamp):
        anchor, frame = ordered[max(0, bisect_right(times, stamp) - 1)]
        return frame + round((stamp - anchor) * RATE)
    return frame_at


def detail(folder):
    meta = json.loads((folder / "session.json").read_text())
    index = read_index(folder, "input")
    frame_at = capture_clock(index) if index else None
    rows, errors = [], []
    done = True
    for track in ("input", "speaker"):
        path = folder / (track + ".jsonl")
        if path.exists() and frame_at is not None:
            for line in path.read_bytes().splitlines(keepends=True):
                if not line.endswith(b"\n"):
                    continue
                e = json.loads(line)
                e["time"] = round(frame_at(e["mono"]) / RATE, 3)
                if track == "input" and e.get("input_end") is not None:
                    e["audio_time"] = round(e["sample"]/RATE, 3)
                rows.append(e)
        end = folder / (track + "_end.json")
        done &= end.exists()
        if end.exists():
            err = json.loads(end.read_text())["error"]
            if err:
                errors.append(track + ": " + err)
    return dict(**meta, duration=((index[-1][1]+index[-1][2])/RATE if index else 0),
                finished=done, errors=errors, events=sorted(rows, key=lambda e:e["time"]))


def clip(folder, track, start, seconds):
    import numpy as np
    if track not in ("asr", "alternate", "speaker") or not (
            math.isfinite(start) and start >= 0 and math.isfinite(seconds) and .01 <= seconds <= 60):
        raise ValueError("录音片段范围无效")
    meta = json.loads((folder / "session.json").read_text())
    source = read_index(folder, "input")
    if not source:
        raise ValueError("尚无麦克风数据")
    if start >= (source[-1][1]+source[-1][2])/RATE:
        raise ValueError("起点超出录音范围")
    # Map the board's DAC schedule onto the microphone sample clock. Microphone
    # samples themselves stay consecutive even if the USB reader wakes up late.
    end_frame = source[-1][1] + source[-1][2]
    first_frame = min(round(start * RATE), end_frame - 1)
    count = min(round(seconds * RATE), end_frame - first_frame)
    if track == "speaker":
        index = read_index(folder, "speaker")
        if not index:
            raise ValueError("没有扬声器播放记录")
        frame_at = capture_clock(source)
        output = np.zeros(count, dtype="<f4")
        with (folder / "speaker.f32").open("rb") as pcm:
            for stamp, offset, frames in index:
                position = frame_at(stamp) - first_frame
                lo, hi = max(0, -position), min(frames, count - position)
                if hi <= lo:
                    continue
                pcm.seek((offset + lo) * 4)
                samples = np.frombuffer(pcm.read((hi - lo) * 4), dtype="<f4")
                output[position + lo:position + lo + len(samples)] = samples
    else:
        channels = meta["channels"]
        channel = meta["asr_channel"] if track == "asr" else 1 - meta["asr_channel"]
        with (folder / "input.f32").open("rb") as pcm:
            pcm.seek(first_frame * channels * 4)
            block = pcm.read(count * channels * 4)
        output = np.frombuffer(block, dtype="<f4").reshape(-1, channels)[:, channel]
    buffer = io.BytesIO()
    with wave.open(buffer, "wb") as wav:
        wav.setparams((1, 2, RATE, 0, "NONE", "not compressed"))
        wav.writeframes(np.rint(np.clip(output, -1, 1)*32767).astype("<i2").tobytes())
    return buffer.getvalue()

