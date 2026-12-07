"""Run the same Zipformer off-line, without endpoints, VAD or playback."""

import argparse
import json
from pathlib import Path

import numpy as np
import soundfile as sf
import soxr

from application.voice import config
from application.voice.asr import SAMPLE_RATE, StreamingASR


def transcribe(recognizer, wave):
    pcm, rate = sf.read(wave, dtype="float32")
    signal = soxr.resample(pcm, rate, SAMPLE_RATE)
    stream = recognizer.create_stream()
    events, previous = [], ""
    for i in range(0, len(signal), 1600):
        chunk = signal[i:i + 1600]
        stream.accept_waveform(SAMPLE_RATE, chunk)
        while recognizer.is_ready(stream):
            recognizer.decode_stream(stream)
        text = recognizer.get_result(stream)
        if text != previous:
            events.append({"audio_available_s": (i + chunk.size) / SAMPLE_RATE, "text": text})
            previous = text
    stream.accept_waveform(SAMPLE_RATE, np.zeros(int(0.66 * SAMPLE_RATE), dtype=np.float32))
    stream.input_finished()
    while recognizer.is_ready(stream):
        recognizer.decode_stream(stream)
    result = recognizer.get_result_all(stream)
    print(f"{wave}: {result.text.strip()}", flush=True)
    return {"text": result.text.strip(), "tokens": list(result.tokens),
            "token_timestamps_s": list(result.timestamps), "partial_hypotheses": events}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--wave", action="store_true", help="Analyze a single WAV, rather than a batch folder.")
    mode.add_argument("--emitted-only", action="store_true", help="Analyze a batch without HiFT replay WAVs.")
    args = parser.parse_args()
    # Use exactly the installed recognizer's models and default decoding config.
    asr = StreamingASR(config.ASR_MODEL)
    recognizer = asr.recognizer
    scope = "Same Zipformer models; no VAD/endpoint reset. Native token timestamps are recognizer estimates. ASR character substitutions/deletions are not proof of missing acoustic words."
    if args.wave:
        result = transcribe(recognizer, args.output)
        result["scope"] = scope
        args.output.with_suffix(".asr.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    else:
        variants = ("emitted",) if args.emitted_only else ("emitted", "hift_native_prefix", "hift_incremental")
        for trial in sorted(args.output.glob("*/*/trace.json")):
            results = {name: transcribe(recognizer, trial.parent / f"{name}.wav") for name in variants}
            results["scope"] = scope
            (trial.parent / "transcription.json").write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
