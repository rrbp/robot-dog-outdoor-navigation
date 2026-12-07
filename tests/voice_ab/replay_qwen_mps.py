"""Measure one externally provisioned Qwen/CosyVoice GPU-sharing condition."""

from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import os
from pathlib import Path
from time import monotonic_ns

from replay_qwen_concurrency import (
    MATRIX, REQUEST_PROMPT, SMOOTH_SCHEDULE, analyze_arm, qwen_request,
)
from replay_saved_segments import LOWER_TARGET, partition, read_fixture, run_arm, write_json


CONDITIONS = {"no_mps": None, "mps100": 100, "mps85": 85, "mps70": 70, "mps55": 55}
MPS_ENV = ("CUDA_MPS_PIPE_DIRECTORY", "CUDA_MPS_LOG_DIRECTORY",
           "CUDA_MPS_ACTIVE_THREAD_PERCENTAGE", "CUDA_MPS_ENABLE_PER_CTX_DEVICE_MULTIPROCESSOR_PARTITIONING",
           "CUDA_VISIBLE_DEVICES")


def condition_environment(condition):
    env = {key: os.environ.get(key) for key in MPS_ENV}
    # This only checks the experiment inputs. The supervisor proves actual client attachment.
    if condition == "no_mps":
        assert all(env[key] is None for key in MPS_ENV[:4]), env
    else:
        assert env["CUDA_MPS_PIPE_DIRECTORY"] and env["CUDA_MPS_ACTIVE_THREAD_PERCENTAGE"] == "100", env
        assert env["CUDA_MPS_ENABLE_PER_CTX_DEVICE_MULTIPROCESSOR_PARTITIONING"] is None, env
    return env


def share_noise(native, noise_path, create, torch):
    source = native.hift.m_source
    # These are model-initialized tensors (not checkpoint weights). Keep their
    # native placement; eager loading avoids first-touch file I/O during synthesis.
    tensors = {"flow_noise": (native.flow.decoder, "rand_noise"),
               "initial_phase": (source.l_sin_gen, "rand_ini"),
               "harmonic_noise": (source.l_sin_gen, "sine_waves"),
               "source_noise": (source, "uv")}
    if create:
        with noise_path.open("xb") as stream:
            torch.save({k: getattr(owner, name).detach().cpu()
                        for k, (owner, name) in tensors.items()}, stream)
    else:
        saved = torch.load(noise_path, map_location="cpu", weights_only=True)
        for key, (owner, name) in tensors.items():
            old = getattr(owner, name)
            setattr(owner, name, saved[key].to(device=old.device, dtype=old.dtype))
    return {key: {"shape": list(getattr(owner, name).shape), "dtype": str(getattr(owner, name).dtype)}
            for key, (owner, name) in tensors.items()}


def measures(data, qwen):
    analyzed = analyze_arm(data, qwen)
    first = data["segments"][0]
    chunks = [chunk for chunk in data["chunks"] if chunk["samples"]]
    gaps = [chunk["underrun_ns"] for chunk in chunks]
    late = [chunk["underrun_ns"] for chunk in chunks if chunk["segment"] > 0]
    blocks = analyzed["blocks"]
    readout = {
        "chunk3_gap_ns": gaps[2],
        "chunk3_emission_interval_ns": chunks[2]["ready_ns"] - chunks[1]["ready_ns"],
        "chunk3": chunks[2]["chunk"],
        "first_pcm_ns": data["summary"]["first_pcm_ns"],
        "max_gap_ns": max(gaps),
        "total_gap_ns": sum(gaps),
        "stalls": sum(gap > 0 for gap in gaps),
        "late_max_gap_ns": max(late) if late else None,
        "late_total_gap_ns": sum(late) if late else None,
        "late_stalls": sum(gap > 0 for gap in late) if late else None,
        "accepted_ready_ns": {str(n): first["accepted_at_ns"][n - 1] for n in (41, 66, 116)},
        "first_three_flow_ms": [block["flow_cuda_ms"] for block in blocks[:3]],
        "first_three_hift_ms": [block["hift_cuda_ms"] for block in blocks[:3]],
        "total_flow_ms": sum(block["flow_cuda_ms"] for block in blocks),
        "total_hift_ms": sum(block["hift_cuda_ms"] for block in blocks),
        "qwen_ttft_ns": qwen["first_content_ns"] - qwen["sent_ns"],
        "qwen_eof_ns": qwen["done_ns"] - qwen["sent_ns"],
        "qwen_sent_ns_from_origin": qwen["sent_ns"],
        "qwen_completion_tokens": qwen["usage"]["completion_tokens"],
    }
    return analyzed | {"headline": readout, "summary": data["summary"], "qwen": qwen}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("study", type=Path)
    parser.add_argument("condition", choices=CONDITIONS)
    parser.add_argument("--qwen-url", help="OpenAI API base URL (default: application voice config).")
    parser.add_argument("--plan-only", action="store_true")
    args = parser.parse_args()

    fixtures = {}
    for turn, scope in MATRIX:
        label = f"turn_{turn:04d}"
        fixture = read_fixture(args.session / label)
        segments = partition(fixture, True, LOWER_TARGET)
        fixtures[label] = (fixture, segments[:1] if scope == "first_context" else segments)
        print(label, scope, "IDs by context", [s["id_stop"] - s["id_start"] for s in fixtures[label][1]],
              flush=True)
    first, full = fixtures
    trials = (("warmup", full), ("rep1", first), ("rep1", full), ("rep2", full), ("rep2", first))
    if args.plan_only:
        print(args.condition, trials)
        return

    import numpy as np
    import soundfile as sf
    import torch

    from application.voice import config
    from replay_saved_acoustics import load_acoustics

    logging.basicConfig(level=logging.INFO)
    target = args.study / args.condition
    target.mkdir(parents=True)
    env = condition_environment(args.condition)
    qwen_url = args.qwen_url or config.QWEN_URL
    body = {"model": config.QWEN_MODEL,
            "messages": [{"role": "system", "content": config.SYSTEM_PROMPT},
                         {"role": "user", "content": REQUEST_PROMPT}],
            "temperature": 0.0, "max_tokens": 320, "stream": True,
            "stream_options": {"include_usage": True}}
    write_json(target / "setup_start.json", {
        "condition": args.condition, "expected_qwen_mps_percent": CONDITIONS[args.condition],
        "process_pid": os.getpid(), "env": env, "session": str(args.session.resolve()),
        "qwen_url": qwen_url, "body": body, "trial_order": trials,
        "clock": "monotonic_ns; Qwen and TTS share origin per trial",
    })
    torch.cuda.init()
    session = json.loads((args.session / "session.json").read_text(encoding="utf-8"))
    speaker = torch.load(args.session / "speaker.pt", weights_only=True, map_location="cpu")
    settings = config.TTS
    native, rate = load_acoustics(settings, session["fp16"], with_speech_lm=True)
    baseline = (native.token_hop_len, native.token_max_hop_len, native.stream_scale_factor)
    assert baseline == (25, 100, 2) and session["fp16"]
    assert not hasattr(native.llm, "vllm")
    assert speaker["flow_prompt_speech_token"][0].tolist() == session["flow_prompt_speech_ids"]
    assert rate == session["sample_rate"] and native.llm.eos_token == session["eos_id"] == 6562
    noise_path = args.study / "acoustic_noise.pt"
    noise = share_noise(native, noise_path, args.condition == "no_mps", torch)
    write_json(target / "setup_model.json", {
        "native_source": str(settings["source_dir"].resolve()),
        "sample_rate": rate, "torch": torch.__version__, "cuda": torch.version.cuda,
        "gpu": torch.cuda.get_device_name(native.device),
        "visible_sm_count": torch.cuda.get_device_properties(native.device).multi_processor_count,
        "flow_prompt_tokens": speaker["flow_prompt_speech_token"].shape[1],
        "pre_lookahead": native.flow.pre_lookahead_len, "first_context_hop": SMOOTH_SCHEDULE,
        "later_context_default_hop": baseline,
        "acoustic_noise_file": str(noise_path.resolve()), "tensors": noise,
    })

    by_label = {}
    for label, (fixture, segments) in fixtures.items():
        write_json(target / f"{label}.json", fixture | {"segments": segments})
        by_label[label] = torch.load(args.session / label / "tts_rng.pt", weights_only=True, map_location="cpu")

    def before_context(index):
        native.stream_hop_schedule = SMOOTH_SCHEDULE if index == 0 else None

    for rep, label in trials:
        output = target / rep / label
        output.mkdir(parents=True)
        fixture, segments = fixtures[label]
        print(f"{args.condition}/{rep}/{label}: starting", flush=True)
        with ThreadPoolExecutor(max_workers=1) as pool:
            origin = monotonic_ns()
            future = pool.submit(qwen_request, qwen_url, body, output, origin)
            summary = run_arm(native, speaker, by_label[label], fixture, segments, rate, output, torch, sf,
                              np, origin=origin, before_context=before_context)
            qwen = future.result()
        data = json.loads((output / "trace.json").read_text(encoding="utf-8"))
        metrics = measures(data, qwen)
        pcm, _ = sf.read(output / "emitted.wav", frames=summary["first_chunk"]["samples"], dtype="float32")
        # Store the actual first-chunk bits separately for compact evidence transfer.
        with (output / "first_pcm.f32le").open("xb") as stream:
            stream.write(pcm.astype("<f4", copy=False).tobytes())
        write_json(output / "metrics.json", metrics)
        print(json.dumps(metrics["headline"]), flush=True)


if __name__ == "__main__":
    main()
