"""Decode XVF3800 laboratory captures with Thor's installed streaming Paraformer."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import soundfile as sf
from scipy import signal
import sherpa_onnx


FS = 16000
DEFAULT_MODEL = "models/voice/sherpa-onnx-streaming-paraformer-bilingual-zh-en"


def samples(path, *, channels):
    x, sr = sf.read(path, dtype="float32", always_2d=True)
    assert x.shape[1] == channels, (path, x.shape)
    if sr != FS:
        from math import gcd
        div = gcd(sr, FS)
        x = signal.resample_poly(x, FS // div, sr // div, axis=0)
    return x


def decode(recognizer, pcm):
    st = recognizer.create_stream()
    started = time.perf_counter()
    for i in range(0, len(pcm), 1600):
        st.accept_waveform(FS, np.ascontiguousarray(pcm[i:i + 1600], dtype=np.float32))
        while recognizer.is_ready(st):
            recognizer.decode_stream(st)
    st.accept_waveform(FS, np.zeros(10560, dtype=np.float32))
    st.input_finished()
    while recognizer.is_ready(st):
        recognizer.decode_stream(st)
    return dict(text=recognizer.get_result(st), decode_wall_s=time.perf_counter() - started,
                duration_s=len(pcm) / FS)


def rms_db(x):
    return float(20 * np.log10(max(float(np.sqrt(np.mean(np.square(x, dtype=np.float64)))), 1e-12)))


def align(source, right, phase, search_before_s, search_after_s):
    """Band-pass and correlate dry near audio to the recorded right tap."""
    sos = signal.butter(4, [300, 3500], btype="bandpass", fs=FS, output="sos")
    ref = signal.sosfiltfilt(sos, source)
    cue = round(phase["start_s"] * FS)
    lo = max(0, cue - round(search_before_s * FS))
    hi = min(len(right), cue + round(search_after_s * FS) + len(ref))
    match = signal.sosfiltfilt(sos, right[lo:hi])
    assert len(match) >= len(ref), (phase["name"], len(match), len(ref))
    dot = signal.correlate(match, ref, mode="valid", method="fft")
    energy = signal.fftconvolve(match ** 2, np.ones(len(ref)), mode="valid")
    score = dot / np.sqrt(np.maximum(energy * (ref @ ref), 1e-20))
    peak = int(np.argmax(np.abs(score)))
    return lo + peak, dict(
        signed_corr=float(score[peak]), cue_s=phase["start_s"], found_s=(lo + peak) / FS,
        cue_offset_s=(lo + peak - cue) / FS, search_before_s=search_before_s,
        search_after_s=search_after_s,
    )


def run_case(recognizer, capture, source, duration, source_offset, before, after):
    plan = json.loads((capture / "plan.json").read_text(encoding="utf-8"))
    phases = {p["name"]: p for p in plan["phases"]}
    pcm = samples(capture / "capture_original_stereo.wav", channels=2)
    dry = samples(capture / "submitted_playback_stereo.wav", channels=2)
    assert len(dry) == len(pcm)
    count = round(duration * FS)
    offset = round(source_offset * FS)
    result = {}
    for label in ("near_only", "double_talk", "far_only"):
        phase = phases[label]
        start = round(phase["start_s"] * FS)
        end = round(phase["end_s"] * FS)
        info = {}
        if source is not None and label != "far_only":
            # In double-talk only, project out the same captured far-only right waveform.
            right = pcm[:, 1]
            if label == "double_talk":
                far_start = round(phases["far_only"]["start_s"] * FS)
                far_end = round(phases["far_only"]["end_s"] * FS)
                assert far_end - far_start == end - start
                assert np.array_equal(dry[far_start:far_end], dry[start:end])
                u, v = right[far_start:far_end].astype(np.float64), right[start:end].astype(np.float64)
                fit = float((u @ v) / (u @ u))
                right = right.copy()
                right[start:end] = v - fit * u
                info["alignment_far_template"] = dict(
                    scale=fit, corr=float(np.corrcoef(u, v)[0, 1]),
                    residual_rms_dbfs=rms_db(right[start:end]),
                    note="Subtraction is used only for near alignment, never ASR input.",
                )
            start, info["near_alignment"] = align(source, right, phase, before, after)
            start += offset
            end = start + count
        assert 0 <= start < end <= len(pcm), (capture, label, start, end, len(pcm))
        item = dict(start_s=start / FS, end_s=end / FS, **info)
        for index, ch in enumerate(("left", "right")):
            data = pcm[start:end, index]
            item[ch] = dict(rms_dbfs=rms_db(data), **decode(recognizer, data))
        result[label] = item
    return dict(capture=str(capture), phases=result)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path, help="Directory containing lab groups")
    p.add_argument("--groups", nargs="+", default=["lab0", "laboff", "lab2", "lab12"])
    p.add_argument("--near", type=Path, help="Exact mono near-end replay source WAV, if available")
    p.add_argument("--reference-text", type=Path, help="Independent transcript of the selected near source window")
    p.add_argument("--seconds", type=float, default=12.5)
    p.add_argument("--near-start", type=float, default=0.0, help="Start of scored window relative to clean near source")
    p.add_argument("--search-before", type=float, default=1.0)
    p.add_argument("--search-after", type=float, default=3.0)
    p.add_argument("--model", type=Path, default=Path(DEFAULT_MODEL))
    p.add_argument("--encoder", default="encoder.int8.onnx")
    p.add_argument("--decoder", default="decoder.int8.onnx")
    p.add_argument("--tokens", default="tokens.txt")
    p.add_argument("--threads", type=int, default=2)
    p.add_argument("--provider", default="cpu")
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()

    settings = dict(tokens=str(a.model / a.tokens), encoder=str(a.model / a.encoder),
                    decoder=str(a.model / a.decoder), num_threads=a.threads, provider=a.provider,
                    sample_rate=FS, feature_dim=80, decoding_method="greedy_search",
                    enable_endpoint_detection=False)
    rec = sherpa_onnx.OnlineRecognizer.from_paraformer(**settings)
    out = dict(model=dict(runtime="sherpa-onnx", version=sherpa_onnx.__version__,
                          architecture="streaming Paraformer", **settings),
               fresh_stream_per_channel_per_phase=True, input_chunk_samples=1600,
               final_silence_samples=10560,
               alignment_note="An argmax is not proof of matching speech: inspect signed correlation, cue offset, and waveform. Right-tap correlation can be weak under speech loss, acoustic distortion, or a mismatched replay.")
    source = None
    if a.near is not None:
        clean = samples(a.near, channels=1)[:, 0]
        start = round(a.near_start * FS)
        end = min(len(clean), start + round(a.seconds * FS))
        assert 0 <= start < end and end <= len(clean)
        source = clean[:end]
        out["near_source"] = dict(path=str(a.near), start_s=start / FS, end_s=end / FS,
                                  clean_asr=decode(rec, clean[start:end]))
        a.seconds = (end - start) / FS
    if a.reference_text is not None:
        out["reference"] = dict(provenance="independent text", path=str(a.reference_text),
                                text=a.reference_text.read_text(encoding="utf-8").strip())
    elif source is not None:
        out["reference"] = dict(provenance="clean-source ASR; not independent ground truth",
                                text=out["near_source"]["clean_asr"]["text"])
    else:
        out["reference"] = dict(provenance="none; uses cue windows, ASR text is qualitative")
    out["groups"] = {}
    for name in a.groups:
        print(f"Decoding {name}", flush=True)
        out["groups"][name] = run_case(rec, a.run / name / "capture", source, a.seconds,
                                       a.near_start, a.search_before, a.search_after)
    with a.output.open("x", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
        f.write("\n")


if __name__ == "__main__":
    main()
