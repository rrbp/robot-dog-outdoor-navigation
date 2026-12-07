"""Silent XVF3800 output + fixed saved TTS; never open microphone or request Qwen."""

import json
import logging
import os
from pathlib import Path
import subprocess
import sys
from threading import Event, Thread
from time import monotonic_ns, sleep

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "tests/voice_web")]
SOURCE = ROOT / "tests/voice_web/diagnostics/6e16b1e9dfb64a8189fa815517e397d3/turn_0001"
OUTPUT = ROOT / "tests/voice_ab/results/audio_deadlines_20261116"


def save(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def open_silence():
    from application.voice.audio import Playback
    rows = []

    class ObservedPlayback(Playback):
        def _render(self, out, frames, timing, status):
            rows.append({"at_ns": monotonic_ns(), "frames": frames,
                         "pa_current": timing.currentTime, "pa_dac": timing.outputBufferDacTime,
                         "status": str(status)})
            super()._render(out, frames, timing, status)

    player = ObservedPlayback("reSpeaker", 16000, 2, 320,
                              latency=os.environ["PROBE_AUDIO_LATENCY"])
    offset = monotonic_ns() / 1e9 - player.stream.time
    player.stream.start()
    return player, rows, offset


def close_silence(player, rows, offset, path):
    latency = player.stream.latency
    player.stream.stop()
    player.stream.close()
    for row in rows:
        row["python_entry_late_ms"] = (row["at_ns"] / 1e9 - offset - row["pa_current"]) * 1000
    gaps = [(b["at_ns"] - a["at_ns"]) / 1e6 for a, b in zip(rows, rows[1:])]
    save(path, {"latency": latency, "error": None if player.error is None else str(player.error),
                "callbacks": rows, "max_callback_gap_ms": max(gaps),
                "max_python_entry_late_ms": max(r["python_entry_late_ms"] for r in rows)})


def audio_child(path):
    player, rows, offset = open_silence()
    print("AUDIO_READY", flush=True)
    try:
        assert sys.stdin.readline().strip() == "stop"
    finally:
        close_silence(player, rows, offset, path)


def held_gil(mode, label):
    import ctypes
    path = OUTPUT / label
    path.mkdir(parents=True)
    if mode == "same":
        player, rows, offset = open_silence()
    else:
        child = subprocess.Popen([sys.executable, __file__, "audio-child", str(path / "audio.json")],
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        assert child.stdout.readline().strip() == "AUDIO_READY"
    sleep(.5)
    start = monotonic_ns()
    ctypes.PyDLL(None).usleep(200000)  # Deliberate 200 ms GIL-held native call, diagnostic only.
    end = monotonic_ns()
    sleep(.5)
    if mode == "same":
        close_silence(player, rows, offset, path / "audio.json")
    else:
        child.stdin.write("stop\n");child.stdin.flush()
        assert child.wait(timeout=10) == 0
    save(path / "held_gil.json", {"start_ns": start, "end_ns": end})
    result = json.loads((path / "audio.json").read_text())
    print(label, {k:v for k,v in result.items() if k!='callbacks'}, flush=True)


def run(mode, label):
    import torch
    from contextlib import closing
    from application.voice import config, tts
    from segmentation import enable as segment
    from flow_steps import enable as flow_steps

    directory = OUTPUT / label
    directory.mkdir(parents=True)
    records = [json.loads(row) for row in (SOURCE / "events.jsonl").read_text().splitlines()]
    text = [row["content"] for row in records if row["event"] == "qwen_content"]
    logging.basicConfig(level=logging.INFO)
    model = flow_steps(segment(tts.load(config.TTS)))
    stages = []
    native_lm = model.model.llm
    forward, sampling = native_lm.llm.forward_one_step, native_lm.sampling_ids

    def observed_forward(*args, **kwargs):
        row = {"stage": "speech_forward", "start_ns": monotonic_ns()}
        stages.append(row)
        result = forward(*args, **kwargs)
        row["end_ns"] = monotonic_ns()
        return result

    def observed_sample(*args, **kwargs):
        row = {"stage": "speech_sample", "start_ns": monotonic_ns()}
        stages.append(row)
        result = sampling(*args, **kwargs)
        row["end_ns"] = monotonic_ns()
        return result

    native_lm.llm.forward_one_step = observed_forward
    native_lm.sampling_ids = observed_sample
    if mode == "same":
        player, callbacks, offset = open_silence()
    else:
        child = subprocess.Popen([sys.executable, __file__, "audio-child", str(directory / "audio.json")],
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        assert child.stdout.readline().strip() == "AUDIO_READY"
    beats = []
    stop = Event()

    def heartbeat():
        while not stop.wait(.002):
            beats.append(monotonic_ns())

    thread = Thread(target=heartbeat)
    thread.start()
    chunks = []
    cancel = Event()
    try:
        sleep(.5)
        started = monotonic_ns()
        # No text-arrival uncertainty or external request: exact saved delta sequence.
        with closing(tts.synthesize(model, (delta for delta in text), cancel)) as pcm:
            for block in pcm:
                chunks.append({"at_ns": monotonic_ns(), "samples": len(block)})
        ended = monotonic_ns()
        sleep(.5)
    finally:
        stop.set()
        thread.join()
        if mode == "same":
            close_silence(player, callbacks, offset, directory / "audio.json")
        else:
            child.stdin.write("stop\n")
            child.stdin.flush()
            assert child.wait(timeout=10) == 0
    gaps = [{"start_ns": a, "end_ns": b, "ms": (b-a)/1e6} for a,b in zip(beats, beats[1:])]
    result = {"mode": mode, "text_deltas": text, "started_ns": started, "ended_ns": ended,
              "torch": torch.__version__, "audio_chunks": chunks, "stages": stages,
              "heartbeat_gaps": sorted(gaps, key=lambda row: row["ms"], reverse=True)[:30]}
    save(directory / "tts.json", result)
    audio = json.loads((directory / "audio.json").read_text())
    print(json.dumps({"label": label, "mode": mode, "audio_error": audio["error"],
                      "max_callback_gap_ms": audio["max_callback_gap_ms"],
                      "max_python_entry_late_ms": audio["max_python_entry_late_ms"],
                      "max_heartbeat_gap_ms": result["heartbeat_gaps"][0]["ms"],
                      "first_pcm_ms": (chunks[0]["at_ns"]-started)/1e6,
                      "pcm_chunks": len(chunks)}, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "audio-child":
        audio_child(Path(sys.argv[2]))
    elif sys.argv[1] == "hold-gil":
        held_gil(sys.argv[2], sys.argv[3])
    else:
        run(sys.argv[1], sys.argv[2])
