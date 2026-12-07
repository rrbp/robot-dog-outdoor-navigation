"""Fixed archived speech tokens: native Flow 10 vs 6 steps, no language model."""

import json
import logging
from pathlib import Path
from time import monotonic_ns
from unittest.mock import patch


SESSION = "2d162d1f932649cd98b6ce265db2ac37"
TURN = 4  # Latest complete poem; turn 5 was cancelled before synthesis finished.
ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "tests/voice_web/diagnostics" / SESSION
OUTPUT = ROOT / "tests/voice_ab/results/flow_steps_20261116/run"
ORDER = [("warmup_10", 10), ("warmup_6", 6),
         ("pair1_10", 10), ("pair1_6", 6), ("pair2_6", 6), ("pair2_10", 10)]


def read_fixture(source, turn_id):
    turn = source / f"turn_{turn_id:04d}"
    rows = [json.loads(line) for line in (turn / "native.jsonl").read_text(encoding="utf-8").splitlines()]
    summary = json.loads((turn / "native_summary.json").read_text(encoding="utf-8"))
    starts = {row["block_index"]: row for row in rows if row["kind"] == "acoustic_started"}
    fixture = []
    for context in summary["native_contexts"]:
        index = context["index"]
        ids = [row["token"] for row in rows if row["kind"] == "speech_accepted" and row["context_index"] == index]
        blocks = []
        for row in rows:
            if row["kind"] == "native_pcm_yield" and row["context_index"] == index:
                start = starts[row["block_index"]]
                blocks.append({key: start[key] for key in ("block_index", "token_offset", "input_tokens", "finalize")}
                              | {"samples": row["samples"], "sample_offset": row["sample_offset"] - context["sample_start"]})
        assert blocks[-1]["finalize"] and blocks[-1]["input_tokens"] == len(ids)
        assert sum(block["samples"] for block in blocks) == context["sample_stop"] - context["sample_start"]
        fixture.append({"context": context, "accepted_ids": ids, "blocks": blocks})
    assert summary["status"] == "complete"
    assert sum(len(part["blocks"]) for part in fixture) == summary["wave_chunks"]
    return fixture, summary


def run_arm(native, speaker, fixture, rate, steps, target):
    import numpy as np
    import soundfile as sf
    import torch

    from replay_saved_acoustics import render_stream
    from replay_saved_segments import StageLog
    from synthesize_ab import write_json

    target.mkdir()
    decoder = native.flow.decoder
    original_forward, original_estimator = decoder.forward, decoder.forward_estimator
    calls, pcm_parts, mel_parts, block_rows = [], [], [], []
    stage_log = StageLog(monotonic_ns())

    def decode(*args, **kwargs):
        kwargs["n_timesteps"] = steps
        calls.append({"steps": steps, "estimator_events": []})
        return original_forward(*args, **kwargs)

    def estimate(*args, **kwargs):
        begin, end = [torch.cuda.Event(enable_timing=True) for _ in range(2)]
        begin.record()
        result = original_estimator(*args, **kwargs)
        end.record()
        calls[-1]["estimator_events"].append((begin, end))
        return result

    started = monotonic_ns()
    logging.getLogger().addHandler(stage_log)
    with patch.object(decoder, "forward", decode), patch.object(decoder, "forward_estimator", estimate):
        for part in fixture:
            tokens = torch.tensor([part["accepted_ids"]], dtype=torch.int32)
            mel, pcm, blocks = render_stream(native, speaker, tokens, part["blocks"])
            mel_parts.append(mel.cpu())
            pcm_parts.append(pcm)
            block_rows.extend(block | {"context_index": part["context"]["index"]} for block in blocks)
    logging.getLogger().removeHandler(stage_log)
    elapsed_ms = (monotonic_ns() - started) / 1e6
    pcm = np.concatenate(pcm_parts)
    sf.write(target / "emitted.wav", pcm, rate, subtype="FLOAT")
    torch.save(mel_parts, target / "mel.pt")
    records = []
    for block, stage, call in zip(block_rows, stage_log.rows, calls, strict=True):
        per_step = [begin.elapsed_time(end) for begin, end in call["estimator_events"]]
        assert len(per_step) == steps
        records.append(block | {"steps": steps, "audio_ms": block["samples"] * 1000 / rate,
                               "flow_cuda_ms": float(stage["flow_cuda_ms"]),
                               "hift_cuda_ms": float(stage["hift_cuda_ms"]),
                               "acoustic_wall_ms": float(stage["acoustic_wall_ms"]),
                               "estimator_step_ms": per_step,
                               "flow_outside_estimator_ms": float(stage["flow_cuda_ms"]) - sum(per_step)})
    result = {"steps": steps, "samples": pcm.size, "seconds": pcm.size / rate,
              "elapsed_ms": elapsed_ms, "flow_sum_ms": sum(row["flow_cuda_ms"] for row in records),
              "hift_sum_ms": sum(row["hift_cuda_ms"] for row in records),
              "pcm_finite": bool(np.isfinite(pcm).all()), "pcm_peak": float(np.abs(pcm).max()),
              "blocks": records}
    write_json(target / "trace.json", result)
    print(target.name, "flow_ms", round(result["flow_sum_ms"], 1), "samples", pcm.size, flush=True)
    return result


def main():
    import numpy as np
    import soundfile as sf
    import torch

    from application.voice import config
    from replay_saved_acoustics import load_acoustics
    from synthesize_ab import compare_pcm, write_json

    OUTPUT.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(level=logging.INFO)
    session = json.loads((SOURCE / "session.json").read_text(encoding="utf-8"))
    fixture, archived = read_fixture(SOURCE, TURN)
    speaker = torch.load(SOURCE / "speaker.pt", weights_only=True, map_location="cpu")
    write_json(OUTPUT / "fixture.json", {"session": SESSION, "turn": TURN, "contexts": fixture})
    write_json(OUTPUT / "plan.json", {
        "order": ORDER, "fp16": session["fp16"], "sample_rate": session["sample_rate"],
        "scope": "Offline acoustic-only comparison. Qwen stays idle; no speech LM, microphone, MPS or TRT. "
                 "All formal blocks in each arm use its stated step count. This is not the future online "
                 "early-6/later-10 schedule and does not measure live end-to-end latency.",
        "controls": "Same accepted IDs, reference tensors, archived blocks/context boundaries, native HiFT, "
                    "and model-initialized noise tables across arms. Full-shape warmup of both arms precedes AB/BA pairs.",
        "timing": "Native Flow/HiFT event spans plus per-estimator CUDA events, identical instrumentation in both arms. "
                  "No synchronization inside solver steps; events read after native PCM synchronization.",
    })
    native, rate = load_acoustics(config.TTS, session["fp16"])
    assert rate == session["sample_rate"]
    source = native.hift.m_source
    torch.save({"flow": native.flow.decoder.rand_noise.cpu(),
                "phase": source.l_sin_gen.rand_ini.cpu(),
                "harmonic": source.l_sin_gen.sine_waves.cpu(), "source": source.uv.cpu()}, OUTPUT / "noise.pt")
    results = {label: run_arm(native, speaker, fixture, rate, steps, OUTPUT / label) for label, steps in ORDER}
    reference_pcm, reference_rate = sf.read(SOURCE / f"turn_{TURN:04d}" / "synthesized.wav", dtype="float32")
    assert reference_rate == rate
    waveforms = {label: sf.read(OUTPUT / label / "emitted.wav", dtype="float32")[0]
                 for label, _ in ORDER if label.startswith("pair")}
    for pcm in waveforms.values():
        assert pcm.size == archived["wave_samples"]
    comparisons = {
        "repeat_10": compare_pcm(waveforms["pair2_10"], waveforms["pair1_10"], rate),
        "repeat_6": compare_pcm(waveforms["pair2_6"], waveforms["pair1_6"], rate),
        "steps6_vs_steps10": compare_pcm(waveforms["pair1_6"], waveforms["pair1_10"], rate),
        "steps10_vs_archived": compare_pcm(waveforms["pair1_10"], reference_pcm, rate),
    }
    mean_blocks = []
    for index in range(archived["wave_chunks"]):
        times = {steps: float(np.mean([results[f"pair{pair}_{steps}"]["blocks"][index]["flow_cuda_ms"]
                                      for pair in (1, 2)])) for steps in (10, 6)}
        mean_blocks.append({"chunk": index + 1,
                            "audio_ms": results["pair1_10"]["blocks"][index]["audio_ms"],
                            "flow10_ms": times[10], "flow6_ms": times[6],
                            "saved_ms": times[10] - times[6], "reduction_percent": 100 * (1 - times[6] / times[10])})
    write_json(OUTPUT / "summary.json", {
        "torch": str(torch.__version__), "cuda": torch.version.cuda,
        "gpu": torch.cuda.get_device_name(native.device),
        "sample_rate": rate, "runs": results, "comparisons": comparisons, "paired_mean_blocks": mean_blocks,
        "quality_scope": "PCM comparisons describe numerical changes, not pronunciation quality or human preference.",
    })
    print("COMPLETE", OUTPUT, flush=True)


if __name__ == "__main__":
    main()
