"""Replay the fixed-poem mel on Thor with old, candidate and native-prefix HiFT (no LM or Flow)."""

import argparse
import json
from pathlib import Path
import shutil
from types import MethodType

import numpy as np
import soundfile as sf
import torch

from application.voice import config, tts
from probe_b import load_generator_source, metrics
from synthesize_ab import VARIANTS, buffer_id, compare_pcm, write_json


GENERATOR = Path("third_party/CosyVoice/cosyvoice/hifigan/generator.py")


def tap_stream(method, capture, key):
    def call(self, *args):
        output, rad = method(self, *args)
        capture[key] = output
        return output, rad
    return call


def tap_forward(capture, key):
    def hook(module, inputs, output):
        capture[key] = output
    return hook


@torch.inference_mode()
def replay(model, old, candidate, fixture, output):
    native = model.model
    hift = native.hift
    source = hift.m_source
    oscillator = source.l_sin_gen
    rate, frame = model.sample_rate, hift.samples_per_frame
    trace = json.loads((fixture / "trace.json").read_text(encoding="utf-8"))
    saved, _ = sf.read(fixture / "emitted.wav", dtype="float32")
    saved_reference, _ = sf.read(fixture / "hift_native_prefix.wav", dtype="float32")
    capture = {}
    hooks = [
        hift.f0_predictor.register_forward_hook(tap_forward(capture, "f0")),
        oscillator.register_forward_hook(tap_forward(capture, "native_harmonics")),
    ]
    candidate_oscillator = MethodType(tap_stream(candidate.SineGen2.forward_stream, capture, "harmonics"), oscillator)
    candidate_source = MethodType(tap_stream(candidate.SourceModuleHnNSF.forward_stream, capture, "source"), source)
    old_oscillator = MethodType(old.SineGen2.forward_stream, oscillator)
    old_source = MethodType(old.SourceModuleHnNSF.forward_stream, source)
    old_cache, cache = None, None
    prefix, blocks, all_old, all_actual, all_ref, all_window = [], [], [], [], [], []
    events = {stage: (torch.cuda.Event(enable_timing=True), torch.cuda.Event(enable_timing=True))
              for stage in ("native_prefix", "old_stream", "candidate_stream")}
    try:
        for info, mel in zip(trace["blocks"], torch.load(fixture / "mel.pt", weights_only=True), strict=True):
            finalize, offset = info["finalize"], info["sample_offset"]
            start = 0 if cache is None else cache["mel_offset"]
            mel = mel.to(native.device)
            prefix.append(mel)
            full_mel = torch.cat(prefix, dim=2)
            with torch.autocast("cuda", enabled=native.fp16):
                events["native_prefix"][0].record()
                reference, ref_source = hift.inference(full_mel, finalize=finalize)
                events["native_prefix"][1].record()
                ref_f0 = capture["f0"]
                ref_harmonics = capture["native_harmonics"][0][:, start * frame:]

                oscillator.forward_stream, source.forward_stream = old_oscillator, old_source
                events["old_stream"][0].record()
                baseline, old_cache = old.CausalHiFTGenerator.inference_stream(hift, mel, old_cache, finalize=finalize)
                events["old_stream"][1].record()
                oscillator.forward_stream, source.forward_stream = candidate_oscillator, candidate_source
                events["candidate_stream"][0].record()
                actual, cache = candidate.CausalHiFTGenerator.inference_stream(hift, mel, cache, finalize=finalize)
                events["candidate_stream"][1].record()

                # Remove the source-stage difference without changing the neural window shape.
                window_mel = full_mel[:, :, start:]
                if not finalize:
                    window_mel = window_mel[:, :, :-hift.f0_predictor.condnet[0].causal_padding]
                ref_window_source = ref_source[:, :, start * frame:]
                window = hift.decode(window_mel, s=ref_window_source, finalize=finalize)
                ref_window_merge = source.l_tanh(source.l_linear(ref_harmonics))
            events["candidate_stream"][1].synchronize()
            assert start == full_mel.shape[-1] - cache["window_frames"]
            assert cache["window_frames"] == info["hift_window_frames"]
            assert cache["speech_offset"] == old_cache["speech_offset"] == offset + info["samples"]
            ref_pcm = reference[0, offset:].float().cpu().numpy()
            window_pcm = window[0, offset - start * frame:].float().cpu().numpy()
            old_pcm, actual_pcm = baseline[0].float().cpu().numpy(), actual[0].float().cpu().numpy()
            assert len(ref_pcm) == len(window_pcm) == len(old_pcm) == len(actual_pcm) == info["samples"]
            entry = {
                "index": info["index"], "finalize": finalize, "absolute_sample_offset": offset,
                "prefix_frames": full_mel.shape[-1], "window_frames": cache["window_frames"],
                "stable_f0_frames": cache["f0"].shape[-1], "rad_shape_b_h_t": list(cache["rad"].shape),
                "rad_dtype": str(cache["rad"].dtype), "mel_dtype": str(mel.dtype),
                "prefix_f0_hz": metrics(cache["f0"], ref_f0.to(full_mel)),
                "harmonic_window": metrics(capture["harmonics"], ref_harmonics),
                "merged_window_vs_prefix_slice": metrics(capture["source"].transpose(1, 2), ref_window_source),
                "merged_window_vs_same_shape_native_harmonics": metrics(capture["source"], ref_window_merge),
                "candidate_vs_native_prefix": compare_pcm(actual_pcm, ref_pcm, rate),
                "candidate_vs_same_window_with_native_source": compare_pcm(actual_pcm, window_pcm, rate),
                "same_window_with_native_source_vs_native_prefix": compare_pcm(window_pcm, ref_pcm, rate),
                "cuda_ms": {stage: a.elapsed_time(b) for stage, (a, b) in events.items()},
            }
            blocks.append(entry)
            all_ref.append(ref_pcm)
            all_window.append(window_pcm)
            all_old.append(old_pcm)
            all_actual.append(actual_pcm)
    finally:
        for hook in hooks:
            hook.remove()
    ref, window, baseline, actual = map(np.concatenate, (all_ref, all_window, all_old, all_actual))
    assert len(actual) == trace["output_samples"] == len(saved) == len(saved_reference)
    sf.write(output / "phase_candidate.wav", actual, rate, subtype="FLOAT")
    comparisons = {
        "old_stream_vs_saved_emitted": compare_pcm(baseline, saved, rate),
        "native_prefix_vs_saved_native_prefix": compare_pcm(ref, saved_reference, rate),
        "old_stream_vs_native_prefix": compare_pcm(baseline, ref, rate),
        "candidate_vs_native_prefix": compare_pcm(actual, ref, rate),
        "candidate_vs_same_window_with_native_source": compare_pcm(actual, window, rate),
        "same_window_with_native_source_vs_native_prefix": compare_pcm(window, ref, rate),
        "candidate_vs_old_stream": compare_pcm(actual, baseline, rate),
    }
    summary = {
        "comparisons": comparisons,
        "stage_max_abs": {key: max(block[key]["max_abs"] for block in blocks) for key in (
            "prefix_f0_hz", "harmonic_window", "merged_window_vs_prefix_slice",
            "merged_window_vs_same_shape_native_harmonics")},
        "cuda_ms": {key: dict(zip(("min", "median", "max"),
                                 map(float, np.percentile([b["cuda_ms"][key] for b in blocks], [0, 50, 100]))))
                    for key in blocks[0]["cuda_ms"]},
    }
    write_json(output / "phase_comparison.json", {"fixture": str(fixture), "summary": summary, "blocks": blocks})
    print(f"{fixture.parent.parent.name}/{fixture.name}: {summary}", flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixtures", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    snapshot = args.output / "candidate_generator.py"
    shutil.copyfile(args.candidate, snapshot)
    model = tts.load(config.TTS)
    hift = model.model.hift
    source = hift.m_source
    candidate = load_generator_source(snapshot)
    noise = {"initial_phase": buffer_id(source.l_sin_gen.rand_ini), "source_noise": buffer_id(source.l_sin_gen.sine_waves)}
    results = {}
    for seed in (17, 103):
        fixtures = args.fixtures / f"seed{seed}"
        old = load_generator_source(fixtures / "source_snapshot" / GENERATOR)
        setup = json.loads((fixtures / "setup.json").read_text(encoding="utf-8"))
        noise_preview_match = {name: all(value[k] == setup["noise"][name][k] for k in (
            "shape", "dtype", "device", "first_four", "last_four")) for name, value in noise.items()}
        results[str(seed)] = {"fixed_noise_preview_match": noise_preview_match, "cases": {}}
        for variant in VARIANTS:
            target = args.output / f"seed{seed}" / variant
            target.mkdir(parents=True)
            results[str(seed)]["cases"][variant] = replay(model, old, candidate, fixtures / str(seed) / variant, target)
    write_json(args.output / "summary.json", {
        "gpu": torch.cuda.get_device_name(model.model.device), "torch": str(torch.__version__),
        "cuda": torch.version.cuda, "cudnn": torch.backends.cudnn.version(), "fp16": model.model.fp16,
        "scope": "Saved mel only; no LLM or Flow inference. CUDA event timings are paired probes, not first-audio benchmarks.",
        "results": results,
    })


if __name__ == "__main__":
    main()
