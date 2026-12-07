"""Pair archived native TTS replay with an idle vs actively decoding Qwen."""

from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import json
import logging
from pathlib import Path
from time import monotonic_ns
from urllib.request import Request, urlopen

from replay_saved_segments import LOWER_TARGET, partition, read_fixture, run_arm, write_json


MATRIX = ((3, "first_context"), (8, "full_turn"))
SMOOTH_SCHEDULE = (25, 25, 50, 75, 100)
FINE_SCHEDULE = (25, 25, 25, 50, 50, 75, 100)
REQUEST_PROMPT = (
    "请完整背诵李白的《将进酒》原文。先写标题和作者，再逐句写诗句。"
    "背诵结束后，请用三句话说说首句、陈王典故、结句各表达了什么。不要用 Markdown。"
)


def qwen_request(url, body, target, origin):
    request = Request(url + "/chat/completions", data=json.dumps(body).encode("utf-8"),
                      headers={"Content-Type": "application/json", "Accept": "text/event-stream"})
    first_content_ns = last_content_ns = finish_ns = usage_ns = None
    content, usage = [], None
    sent_ns = monotonic_ns() - origin
    with (target / "qwen_sse.jsonl").open("x", encoding="utf-8") as archive:
        with urlopen(request, timeout=30) as response:
            headers_ns = monotonic_ns() - origin
            for line in response:
                if not line.startswith(b"data:"):
                    continue
                now = monotonic_ns() - origin
                data = line[5:].strip()
                payload = "[DONE]" if data == b"[DONE]" else json.loads(data)
                archive.write(json.dumps({"arrival_ns": now, "payload": payload},
                                         ensure_ascii=False) + "\n")
                if payload == "[DONE]":
                    done_ns = now
                    break
                for choice in payload["choices"]:
                    delta = choice["delta"].get("content")
                    if delta:
                        if first_content_ns is None:
                            first_content_ns = now
                        last_content_ns = now
                        content.append(delta)
                    if choice["finish_reason"] is not None:
                        finish_reason = choice["finish_reason"]
                        finish_ns = now
                if payload.get("usage") is not None:
                    usage, usage_ns = payload["usage"], now
    result = {"sent_ns": sent_ns, "headers_ns": headers_ns, "first_content_ns": first_content_ns,
              "last_content_ns": last_content_ns, "finish_ns": finish_ns,
              "usage_ns": usage_ns, "done_ns": done_ns, "finish_reason": finish_reason,
              "content_deltas": len(content), "usage": usage, "text": "".join(content)}
    write_json(target / "qwen_result.json", result)
    return result


def overlap_ns(start, stop, window):
    return max(0, min(stop, window[1]) - max(start, window[0]))


def analyze_arm(data, qwen):
    """Return observed host input readiness and ideal buffer budget for each Flow block."""
    stages = data["stages"]
    decode = (qwen["first_content_ns"], qwen["last_content_ns"]) if qwen else None
    rows, contexts = [], []
    previous_end = None
    for context in data["segments"]:
        stage = [row for row in stages if row["uuid"] == context["native_uuid"]]
        worker, = [row for row in stage if "llm_wall_ms" in row]
        acoustics = [row for row in stage if "flow_cuda_ms" in row]
        chunks = data["chunks"][context["chunk_start"]:context["chunk_stop"]]
        for block, acoustic, chunk in zip(context["acoustic_blocks"], acoustics, chunks, strict=True):
            n = block["input_tokens"]
            accepted = context["accepted_at_ns"][n - 1]
            # Finalization also requires the speech worker to observe EOS.
            ready = max(accepted, context["worker_done_ns"]) if block["finalize"] else accepted
            first_cut = context["acoustic_blocks"][0]["input_tokens"]
            ready_acoustic = block["started_ns"] - ready
            rows.append({
                "segment": context["segment"], "chunk": chunk["chunk"], "input_tokens": n,
                "finalize": block["finalize"], "first_cut": first_cut,
                "offset_tokens": block["token_offset"], "token_input_ready_ns": ready,
                "block_start_ns": block["started_ns"],
                "ready_minus_prev_playback_end_ns": None if previous_end is None else ready - previous_end,
                "poll_or_previous_acoustic_ns": ready_acoustic,
                "flow_cuda_ms": float(acoustic["flow_cuda_ms"]),
                "hift_cuda_ms": float(acoustic["hift_cuda_ms"]),
                "acoustic_wall_ms": float(acoustic["acoustic_wall_ms"]),
                "qwen_decode_overlap_acoustic_host_ms": (
                    overlap_ns(block["started_ns"], block["finished_ns"], decode) / 1e6 if decode else 0),
                "pcm_ready_ns": chunk["ready_ns"], "pcm_samples": chunk["samples"],
                "queued_audio_ns": chunk["queued_audio_ns"], "underrun_ns": chunk["underrun_ns"],
            })
            if chunk["ideal_play_end_ns"] is not None:
                previous_end = chunk["ideal_play_end_ns"]
        accepted = context["accepted_at_ns"]
        # Forwards queue work asynchronously; sampler wall can include waiting for it.
        def host_cost(trace, cutoff):
            completed = [row["wall_ns"] / 1e6 for row in trace if row["at_ns"] <= cutoff]
            return {"calls": len(completed), "sum_ms": sum(completed),
                    "p50_ms": sorted(completed)[len(completed) // 2]}

        first_cut_ns = accepted[context["acoustic_blocks"][0]["input_tokens"] - 1]
        contexts.append({"segment": context["segment"], "start_ns": context["started_ns"],
                         "first_accepted_ns": accepted[0], "first_flow_tokens_ready_ns": first_cut_ns,
                         "last_accepted_ns": accepted[-1], "accepted_count": len(accepted),
                         "terminal_draw": context["terminal_draw"],
                         "worker_done_ns": context["worker_done_ns"], "context_end_ns": context["finished_ns"],
                         "llm_wall_ms": float(worker["llm_wall_ms"]),
                         "llm_text_pull_ms": float(worker["text_pull_ms"]),
                         "first_cut_forward": host_cost(context["forwards"], first_cut_ns),
                         "first_cut_sample": host_cost(context["draws"], first_cut_ns)})
    return {"contexts": contexts, "blocks": rows}


def compare(traces, sample_frames):
    idle, busy = traces
    left, right = sample_frames
    return {
        "same_initial_pcm_bits": len(left) == len(right) and bool((left == right).all()),
        "same_input_ids": idle["pulled_ids"] == busy["pulled_ids"],
        "same_raw_ids_by_context": [a["raw_ids"] == b["raw_ids"]
                                    for a, b in zip(idle["segments"], busy["segments"], strict=True)],
        "same_accepted_ids_by_context": [a["accepted_ids"] == b["accepted_ids"]
                                         for a, b in zip(idle["segments"], busy["segments"], strict=True)],
        "busy_minus_idle_first_pcm_ns": busy["summary"]["first_pcm_ns"] - idle["summary"]["first_pcm_ns"],
        "busy_minus_idle_max_underrun_ns": (
            busy["summary"]["ideal_max_underrun_ns"] - idle["summary"]["ideal_max_underrun_ns"]),
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--max-tokens", type=int, default=320)
    parser.add_argument("--isolated-source", type=Path, required=True,
                        help="CosyVoice source copy with the experiment-only schedule hook.")
    parser.add_argument("--plan-only", action="store_true")
    variation = parser.add_mutually_exclusive_group()
    variation.add_argument("--supplement-c", action="store_true",
                           help="Turn 3 first context: compare B vs C with an excluded prewarm for each.")
    variation.add_argument("--first-context-only", choices=("smooth", "fine"),
                           help="Full turn 8 busy pair: baseline vs only the first context using the selected hop.")
    args = parser.parse_args()

    fixtures = []
    matrix = MATRIX[:1] if args.supplement_c else MATRIX
    hypotheses = (("smooth", SMOOTH_SCHEDULE), ("fine", FINE_SCHEDULE)) if args.supplement_c else (
        ("baseline", None), ("smooth", SMOOTH_SCHEDULE))
    if args.first_context_only:
        matrix = MATRIX[1:]
        selected = {"smooth": SMOOTH_SCHEDULE, "fine": FINE_SCHEDULE}[args.first_context_only]
        hypotheses = (("baseline", None), (args.first_context_only + "_first", selected))
    for index, (turn, scope) in enumerate(matrix):
        label = f"turn_{turn:04d}"
        fixture = read_fixture(args.session / label)
        segments = partition(fixture, True, LOWER_TARGET)
        order = ("idle", "busy") if index % 2 == 0 else ("busy", "idle")
        if args.first_context_only:
            order = ("busy",)
        fixtures.append((label, scope, fixture, segments[:1] if scope == "first_context" else segments, order))
        print(label, scope, order, "IDs by context", [s["id_stop"] - s["id_start"] for s in fixtures[-1][3]],
              flush=True)
    if args.plan_only:
        return

    import numpy as np
    import soundfile as sf
    import torch

    from application.voice import config
    from replay_saved_acoustics import load_acoustics

    args.output.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(level=logging.INFO)
    session = json.loads((args.session / "session.json").read_text(encoding="utf-8"))
    speaker = torch.load(args.session / "speaker.pt", weights_only=True, map_location="cpu")
    body = {"model": config.QWEN_MODEL,
            "messages": [{"role": "system", "content": config.SYSTEM_PROMPT},
                         {"role": "user", "content": REQUEST_PROMPT}],
            "temperature": 0.0, "max_tokens": args.max_tokens, "stream": True,
            "stream_options": {"include_usage": True}}
    write_json(args.output / "qwen_request.json", {"url": config.QWEN_URL, "body": body})
    settings = config.TTS | {"source_dir": args.isolated_source.resolve()}
    assert args.isolated_source.resolve() != config.TTS["source_dir"].resolve()
    assert "hop_schedule = getattr(self, 'stream_hop_schedule', None)" in (
        settings["source_dir"] / "cosyvoice/cli/model.py").read_text(encoding="utf-8")
    native, rate = load_acoustics(settings, session["fp16"], with_speech_lm=True)
    baseline = (native.token_hop_len, native.token_max_hop_len, native.stream_scale_factor)
    assert baseline == (25, 100, 2)
    assert not hasattr(native.llm, "vllm")
    assert rate == session["sample_rate"] and native.llm.eos_token == session["eos_id"]
    label, _, fixture, segments, _ = fixtures[0]
    rng = torch.load(args.session / label / "tts_rng.pt", weights_only=True, map_location="cpu")
    for schedule, hop in (hypotheses if args.supplement_c or args.first_context_only else hypotheses[:1]):
        native.stream_hop_schedule = hop
        warm = args.output / f"warmup_{schedule}"
        warm.mkdir()
        run_arm(native, speaker, rng, fixture, segments[:1], rate, warm, torch, sf, np)

    results = {}
    for label, scope, fixture, segments, order in fixtures:
        pair = args.output / label
        pair.mkdir()
        write_json(pair / "fixture.json", fixture | {"segments": segments, "scope": scope, "order": order})
        rng = torch.load(args.session / label / "tts_rng.pt", weights_only=True, map_location="cpu")
        results[label], schedule_traces, schedule_frames = {}, {}, {}
        for index, (schedule, hop) in enumerate(hypotheses):
            pair_order = tuple(reversed(order)) if index else order
            native.stream_hop_schedule = hop

            def before_context(segment_id):
                native.stream_hop_schedule = None if args.first_context_only and segment_id > 0 else hop

            schedule_dir = pair / schedule
            schedule_dir.mkdir()
            traces, frames, metrics = {}, {}, {}
            for arm in pair_order:
                target = schedule_dir / arm
                target.mkdir()
                print(f"{label}/{schedule}/{arm}: starting", flush=True)
                with (ThreadPoolExecutor(max_workers=1) if arm == "busy" else nullcontext()) as pool:
                    origin = monotonic_ns()
                    future = pool.submit(qwen_request, config.QWEN_URL, body, target, origin) if pool else None
                    summary = run_arm(native, speaker, rng, fixture, segments, rate, target, torch, sf, np,
                                      origin=origin, before_context=before_context)
                    qwen = future.result() if future else None
                traces[arm] = json.loads((target / "trace.json").read_text(encoding="utf-8"))
                frames[arm] = sf.read(target / "emitted.wav", frames=summary["first_chunk"]["samples"],
                                      dtype="float32")[0].view(np.uint32)
                metrics[arm] = analyze_arm(traces[arm], qwen) | {"summary": summary, "qwen": qwen}
                print(f"{label}/{schedule}/{arm}: first PCM {summary['first_pcm_ns']/1e9:.3f}s; "
                      f"max gap {summary['ideal_max_underrun_ns']/1e9:.3f}s; "
                      f"Qwen EOF {qwen['done_ns']/1e9 if qwen else None}", flush=True)
            if not args.first_context_only:
                metrics["comparison"] = compare([traces["idle"], traces["busy"]], [frames["idle"], frames["busy"]])
            results[label][schedule] = metrics
            schedule_traces[schedule] = traces
            schedule_frames[schedule] = frames
            write_json(schedule_dir / "metrics.json", metrics)
        results[label]["schedule_comparison"] = {
            arm: compare([schedule_traces[s][arm] for s, _ in hypotheses],
                         [schedule_frames[s][arm] for s, _ in hypotheses])
            for arm in order
        }
        write_json(pair / "metrics.json", results[label])
    write_json(args.output / "summary.json", {
        "session": str(args.session.resolve()), "rate": rate, "hop": baseline, "smooth_hop": SMOOTH_SCHEDULE,
        "schedules": dict(hypotheses),
        "flow_prompt_tokens": speaker["flow_prompt_speech_token"].shape[1],
        "pre_lookahead": native.flow.pre_lookahead_len, "results": results,
    })


if __name__ == "__main__":
    main()
