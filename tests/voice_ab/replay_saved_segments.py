"""Replay archived arrivals with continuous vs sentence-segmented native dual streaming."""

import argparse
from contextlib import closing
import json
import logging
from pathlib import Path
from time import monotonic_ns, sleep
from unittest.mock import patch


# CosyVoice frontend_utils.split_paragraph(lang="zh", comma_split=False).
# The offline frontend also looks ahead and merges tails; this causal test does neither.
PUNCTUATION = frozenset("。？！；：、.?!;")
LOWER_TARGET = 60


def read_events(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def read_fixture(turn):
    events = read_events(turn / "events.jsonl")
    native = read_events(turn / "native.jsonl")
    generation, = [row for row in events if row["event"] == "generation_start"]
    origin = generation["server_monotonic_ns"]
    eof, = [row for row in events if row["event"] == "qwen_stream_eof"]
    arrivals = [row for row in events if row["event"] == "qwen_content"]
    encoded = [row for row in native if row["kind"] == "text_encoded"]
    deltas, ids = [], []
    for source, tokenized in zip(arrivals, encoded, strict=True):
        assert source["content"] == tokenized["text"]
        assert len(ids) == tokenized["text_tokens_preceding"]
        delta_ids = tokenized["ids"]
        deltas.append({"index": source["index"], "text": source["content"], "ids": delta_ids,
                       "id_start": len(ids), "arrival_ns": source["server_monotonic_ns"] - origin})
        ids.extend(delta_ids)
    assert len(deltas) == eof["content_deltas"]
    assert ids == [token for delta in deltas for token in delta["ids"]]
    return {
        "deltas": deltas,
        "eof_ns": eof["server_monotonic_ns"] - origin,
        "ids": ids,
        "text": "".join(delta["text"] for delta in deltas),
        "historical_raw": [row["token"] for row in native if row["kind"] == "speech_raw_yield"],
        "historical_accepted": [row["token"] for row in native if row["kind"] == "speech_accepted"],
    }


def partition(fixture, segmented, lower_target):
    deltas = fixture["deltas"]
    ends = []
    if segmented:
        chars = 0
        pending = None
        for i, delta in enumerate(deltas):
            if pending is not None and delta["ids"]:
                # A cut becomes certain when the next token-bearing delta arrives.
                # If EOF arrives first, keep trailing empty deltas in the last context.
                ends.append((pending, delta["arrival_ns"], "sentence_boundary"))
                chars = sum(len(row["text"]) for row in deltas[pending:i])
                pending = None
            text = delta["text"]
            chars += len(text)
            # Cut at a native Chinese punctuation boundary only when it maps to a
            # whole archived delta, never by re-encoding part of that delta.
            end = text[:-1] if text.endswith(('"', '”')) else text
            if chars > lower_target and end and end[-1] in PUNCTUATION:
                pending = i + 1
    ends.append((len(deltas), fixture["eof_ns"], "archived_stream_eof"))
    segments = []
    start = 0
    for stop, eof_ns, eof_cause in ends:
        last = deltas[stop - 1]
        segments.append({
            "delta_start": start,
            "delta_stop": stop,
            "id_start": deltas[start]["id_start"],
            "id_stop": last["id_start"] + len(last["ids"]),
            "text": "".join(delta["text"] for delta in deltas[start:stop]),
            "last_delta_arrival_ns": last["arrival_ns"],
            "eof_ns": eof_ns,
            "eof_cause": eof_cause,
        })
        start = stop
    assert "".join(segment["text"] for segment in segments) == fixture["text"]
    assert [token for segment in segments
            for delta in deltas[segment["delta_start"]:segment["delta_stop"]]
            for token in delta["ids"]] == fixture["ids"]
    return segments


def wait_until(deadline, clock=monotonic_ns, wait=sleep):
    while (remaining := deadline - clock()) > 0:
        wait(remaining / 1e9)


def playback(chunks, rate):
    """Zero transport delay, no initial buffering beyond the first ready PCM."""
    play_end = None
    rows = []
    for chunk in chunks:
        ready = chunk["ready_ns"]
        if not chunk["samples"]:
            # Keep native zero-length yields in the trace without inventing playback.
            rows.append(chunk | {"ideal_play_start_ns": None, "ideal_play_end_ns": None,
                                 "underrun_ns": 0, "queued_audio_ns": None})
            continue
        begin = ready if play_end is None else max(ready, play_end)
        gap_ns = 0 if play_end is None else max(0, ready - play_end)
        play_end = begin + round(chunk["samples"] * 1e9 / rate)
        rows.append(chunk | {"ideal_play_start_ns": begin, "ideal_play_end_ns": play_end,
                             "underrun_ns": gap_ns, "queued_audio_ns": begin - ready})
    return rows


class StageLog(logging.Handler):
    def __init__(self, origin):
        super().__init__(logging.INFO)
        self.origin = origin
        self.rows = []

    def emit(self, record):
        if isinstance(record.msg, str) and record.msg.startswith("TTS_STAGE uuid="):
            fields = dict(word.split("=", 1) for word in record.getMessage().split()[1:])
            self.rows.append({"at_ns": monotonic_ns() - self.origin, **fields})


def run_arm(native, speaker, rng, fixture, segments, rate, target, torch, sf, np, *, origin=None,
            before_context=None):
    llm = native.llm
    original_bistream = llm.inference_bistream
    original_job, original_sample = native.llm_job, llm.sampling_ids
    original_forward = llm.llm.forward_one_step
    original_wave = native.token2wav
    syntheses, chunks, pcm_parts, pulled_ids = [], [], [], []
    pcm_offset = 0
    # A/B begin with equal RNG, but subsequent segments consume the one native RNG
    # stream; they do not reseed (and thereby repeat the same prefix of draws).
    torch.set_rng_state(rng["cpu"])
    torch.cuda.set_rng_state(rng["cuda"], device=native.device)
    origin = monotonic_ns() if origin is None else origin
    stages = StageLog(origin)

    def timed_ids(segment, trace):
        for delta in fixture["deltas"][segment["delta_start"]:segment["delta_stop"]]:
            asked = monotonic_ns()
            wait_until(origin + delta["arrival_ns"])
            tokens = torch.tensor([delta["ids"]], device=native.device, dtype=torch.int32)
            trace["supply"].append({
                "delta_index": delta["index"], "id_start": delta["id_start"], "ids": delta["ids"],
                "requested_ns": asked - origin, "available_ns": delta["arrival_ns"],
                "delivered_ns": monotonic_ns() - origin,
            })
            for i, token_id in enumerate(delta["ids"]):
                pulled_ids.append(token_id)
                yield tokens[:, i:i + 1]
        wait_until(origin + segment["eof_ns"])
        trace["observed_eof_ns"] = monotonic_ns() - origin

    logging.getLogger().addHandler(stages)
    try:
        for segment_id, segment in enumerate(segments):
            if before_context is not None:
                before_context(segment_id)
            trace = {"segment": segment_id, "started_ns": monotonic_ns() - origin, "supply": [],
                     "raw_ids": [], "draws": [], "forwards": [], "accepted_at_ns": [],
                     "acoustic_blocks": [], **segment}
            segment_trial_chunk_start = len(chunks)

            def raw_hook(*args, **kwargs):
                accepted = native.tts_speech_token_dict[trace["native_uuid"]]
                with closing(original_bistream(*args, **kwargs)) as tokens:
                    for token in tokens:
                        count = len(accepted)
                        trace["raw_ids"].append(token)
                        yield token
                        if len(accepted) != count:
                            trace["accepted_at_ns"].append(monotonic_ns() - origin)

            def sample_hook(scores, history, sampling, ignore_eos=True):
                started = monotonic_ns()
                token = original_sample(scores, history, sampling, ignore_eos=ignore_eos)
                now = monotonic_ns()
                trace["draws"].append({"id": token, "ignore_eos": ignore_eos,
                                       "text_tokens_pulled_in_arm": len(pulled_ids),
                                       "at_ns": now - origin, "wall_ns": now - started})
                return token

            def forward_hook(xs, masks, cache=None):
                started = monotonic_ns()
                result = original_forward(xs, masks, cache=cache)
                now = monotonic_ns()
                trace["forwards"].append({"at_ns": now - origin, "wall_ns": now - started,
                                          "input_positions": xs.shape[1], "kv_positions": masks.shape[-1]})
                return result

            def job_hook(text, prompt_text, llm_prompt_speech_token, llm_embedding, uuid, cancel_event=None):
                trace["native_uuid"] = uuid
                result = original_job(text, prompt_text, llm_prompt_speech_token, llm_embedding, uuid, cancel_event)
                trace["accepted_ids"] = list(native.tts_speech_token_dict[uuid])
                trace["worker_done_ns"] = monotonic_ns() - origin
                return result

            def wave_hook(token, prompt_token, prompt_feat, embedding, token_offset, uuid,
                          stream=False, finalize=False, speed=1.0):
                block = {"started_ns": monotonic_ns() - origin,
                         "input_tokens": token.shape[1], "token_offset": token_offset,
                         "text_tokens_pulled_in_arm": len(pulled_ids),
                         "finalize": finalize}
                if not trace["acoustic_blocks"]:
                    # token is the native host-side slice selected for the first Flow block.
                    block["speech_ids"] = token[0].tolist()
                trace["acoustic_blocks"].append(block)
                speech = original_wave(token, prompt_token, prompt_feat, embedding, token_offset, uuid,
                                       stream=stream, finalize=finalize, speed=speed)
                block["finished_ns"] = monotonic_ns() - origin
                block["samples"] = speech.shape[-1]
                return speech

            with patch.object(native, "llm_job", job_hook), \
                 patch.object(native, "token2wav", wave_hook), \
                 patch.object(llm, "inference_bistream", raw_hook), \
                 patch.object(llm, "sampling_ids", sample_hook), \
                 patch.object(llm.llm, "forward_one_step", forward_hook), \
                 closing(native.tts(text=timed_ids(segment, trace), **speaker, stream=True)) as stream:
                for event in stream:
                    pcm = event["tts_speech"].detach().float().numpy()[0]
                    chunks.append({"segment": segment_id, "chunk": len(chunks),
                                   "ready_ns": monotonic_ns() - origin,
                                   "sample_offset": pcm_offset, "samples": len(pcm)})
                    pcm_offset += len(pcm)
                    pcm_parts.append(pcm)
            trace["chunk_start"] = segment_trial_chunk_start
            trace["chunk_stop"] = len(chunks)
            trace["finished_ns"] = monotonic_ns() - origin
            syntheses.append(trace)
    finally:
        logging.getLogger().removeHandler(stages)

    chunks = playback(chunks, rate)
    playable = [chunk for chunk in chunks if chunk["samples"]]
    for trace in syntheses:
        segment_chunks = [chunk for chunk in playable if chunk["segment"] == trace["segment"]]
        trace["first_pcm_ns"] = segment_chunks[0]["ready_ns"] if segment_chunks else None
        trace["last_pcm_ns"] = segment_chunks[-1]["ready_ns"] if segment_chunks else None
        trace["pcm_chunks"] = len(segment_chunks)
        trace["samples"] = sum(chunk["samples"] for chunk in segment_chunks)
        trace["terminal_draw"] = trace["draws"][-1]
    boundaries = [
        {"from_segment": prev["segment"], "to_segment": chunk["segment"],
         "sample_offset": chunk["sample_offset"],
         "emission_gap_ns": chunk["ready_ns"] - prev["ready_ns"],
         "underrun_ns": chunk["underrun_ns"], "queued_audio_ns": chunk["queued_audio_ns"]}
        for prev, chunk in zip(playable, playable[1:]) if prev["segment"] != chunk["segment"]
    ]
    first_supply = next(delta["arrival_ns"] for delta in fixture["deltas"] if delta["ids"])
    first_pcm = playable[0]["ready_ns"] if playable else None
    actual_accepted = [token for segment in syntheses for token in segment["accepted_ids"]]
    actual_raw = [token for segment in syntheses for token in segment["raw_ids"]]
    expected = fixture["ids"][:segments[-1]["id_stop"]]
    summary = {
        "first_pcm_ns": first_pcm,
        "first_pcm_from_first_nonempty_ids_ns": first_pcm - first_supply if first_pcm is not None else None,
        "last_pcm_ns": playable[-1]["ready_ns"] if playable else None,
        "arm_wall_ns": syntheses[-1]["finished_ns"],
        "same_text_ids_as_plan": pulled_ids == expected,
        "same_text_ids_as_archived": pulled_ids == fixture["ids"],
        "same_raw_ids_as_archived": actual_raw == fixture["historical_raw"],
        "same_accepted_ids_as_archived": actual_accepted == fixture["historical_accepted"],
        "samples": pcm_offset,
        "first_chunk": ({"samples": playable[0]["samples"],
                         "speech_ids": syntheses[0]["acoustic_blocks"][0]["speech_ids"],
                         "text_tokens_pulled_at_flow_entry": (
                             syntheses[0]["acoustic_blocks"][0]["text_tokens_pulled_in_arm"])}
                        if playable and playable[0]["chunk"] == 0 else None),
        "speech_token_count": len(actual_accepted),
        "boundaries": boundaries,
        "ideal_total_underrun_ns": sum(chunk["underrun_ns"] for chunk in chunks),
        "ideal_max_underrun_ns": max((chunk["underrun_ns"] for chunk in chunks), default=0),
    }
    write_json(target / "trace.json", {"origin_monotonic_ns": origin, "summary": summary, "segments": syntheses,
                                       "chunks": chunks, "stages": stages.rows, "pulled_ids": pulled_ids})
    if pcm_parts:
        sf.write(target / "emitted.wav", np.concatenate(pcm_parts), rate, subtype="FLOAT")
        scheduled = []
        for pcm, chunk in zip(pcm_parts, chunks, strict=True):
            if chunk["underrun_ns"]:
                scheduled.append(np.zeros(round(chunk["underrun_ns"] * rate / 1e9), dtype=np.float32))
            scheduled.append(pcm)
        sf.write(target / "ideal_playback.wav", np.concatenate(scheduled), rate, subtype="FLOAT")
    return summary


def compare_first_chunks(turn, results, sf, np):
    names = ("A_continuous", "B_segmented")
    a, b = [results[name]["first_chunk"] for name in names]
    if a is None or b is None:
        return {"exact_comparison_available": False}
    pcm = [
        sf.read(turn / name / "emitted.wav", frames=chunk["samples"], dtype="float32")[0].view(np.uint32)
        for name, chunk in zip(names, (a, b), strict=True)
    ]
    overlap = min(map(len, pcm))
    split = np.flatnonzero(pcm[0][:overlap] != pcm[1][:overlap])
    return {
        "exact_comparison_available": True,
        "same_flow_input_speech_ids": a["speech_ids"] == b["speech_ids"],
        "same_pcm_bits": len(pcm[0]) == len(pcm[1]) and not len(split),
        "same_pcm_prefix_samples": int(split[0]) if len(split) else overlap,
        "pcm_sample_counts": [len(row) for row in pcm],
        "text_tokens_pulled_at_flow_entry": [a["text_tokens_pulled_at_flow_entry"],
                                            b["text_tokens_pulled_at_flow_entry"]],
        "B_minus_A_first_pcm_ns": results[names[1]]["first_pcm_ns"] - results[names[0]]["first_pcm_ns"],
    }


def write_json(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--turns", nargs="+", type=int, default=[3, 4, 6, 8])
    parser.add_argument("--lower-target", type=int, default=LOWER_TARGET)
    parser.add_argument("--plan-only", action="store_true", help="Read archive/plan; no ML imports or output directory.")
    parser.add_argument("--warmup", action="store_true", help="Run and record one excluded native first-segment warmup.")
    args = parser.parse_args()

    fixtures = {}
    for turn_id in args.turns:
        label = f"turn_{turn_id:04d}"
        fixture = read_fixture(args.session / label)
        fixtures[label] = fixture
        fixture["plans"] = {"A_continuous": partition(fixture, False, args.lower_target),
                            "B_segmented": partition(fixture, True, args.lower_target)}
    first = next(iter(fixtures.values()))
    assert all((fixture["text"], fixture["ids"]) == (first["text"], first["ids"])
               for fixture in fixtures.values())
    if args.plan_only:
        for label, fixture in fixtures.items():
            print(f"{label}: {len(fixture['deltas'])} deltas / {len(fixture['ids'])} IDs")
            for row in fixture["plans"]["B_segmented"]:
                print(f"  ID range [{row['id_start']}, {row['id_stop']}), {len(row['text'])} chars, "
                      f"{row['eof_cause']} {row['eof_ns'] / 1e9:.3f}s: {row['text']!r}")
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
    assert speaker["prompt_text"][0].tolist() == session["prompt_text_ids"]
    assert speaker["llm_prompt_speech_token"][0].tolist() == session["prompt_speech_ids"]
    assert speaker["flow_prompt_speech_token"][0].tolist() == session["flow_prompt_speech_ids"]
    native, rate = load_acoustics(config.TTS, session["fp16"], with_speech_lm=True)
    assert rate == session["sample_rate"]
    assert native.device.type == session["device"] == "cuda"
    assert native.llm.eos_token == session["eos_id"]
    assert (native.token_hop_len, native.token_max_hop_len, native.stream_scale_factor) == (25, 100, 2)
    assert not hasattr(native.llm, "vllm")
    warmup = None
    if args.warmup:
        label, fixture = next(iter(fixtures.items()))
        warmup_rng = torch.load(args.session / label / "tts_rng.pt", weights_only=True, map_location="cpu")
        target = args.output / "warmup"
        target.mkdir()
        print(f"{label}: excluded model warmup (first segment)", flush=True)
        warmup = run_arm(native, speaker, warmup_rng, fixture, fixture["plans"]["B_segmented"][:1],
                         rate, target, torch, sf, np)
        print(f"warmup: first PCM {warmup['first_pcm_ns']} ns", flush=True)
    results = {}
    first_chunks = {}
    for pair_index, (label, fixture) in enumerate(fixtures.items()):
        turn = args.output / label
        turn.mkdir()
        rng = torch.load(args.session / label / "tts_rng.pt", weights_only=True, map_location="cpu")
        order = list(fixture["plans"])
        if pair_index % 2:
            order.reverse()
        write_json(turn / "fixture.json", fixture | {"arm_order": order})
        results[label] = {}
        for arm in order:
            target = turn / arm
            target.mkdir()
            print(f"{label}/{arm}: starting native dual streaming", flush=True)
            result = run_arm(native, speaker, rng, fixture, fixture["plans"][arm], rate, target, torch, sf, np)
            results[label][arm] = result
            print(f"{label}/{arm}: {result['samples']} PCM samples; first PCM {result['first_pcm_ns']} ns", flush=True)
        first_chunks[label] = compare_first_chunks(turn, results[label], sf, np)
        write_json(turn / "first_chunk_comparison.json", first_chunks[label])
    write_json(args.output / "summary.json", {
        "source_session": str(args.session.resolve()), "sample_rate": rate,
        "fp16": native.fp16, "archived_eos": session["eos_id"], "speaker": session["speaker"],
        "prompt_source": "archived speaker.pt (no re-extraction); same tensors for every context",
        "rng_policy": "Reset to archived per-turn CPU/CUDA states once per arm; advance naturally within arm",
        "lower_target_characters_exclusive": args.lower_target,
        "excluded_warmup": warmup,
        "time_zero": "offline replay of archived generation_start; arrivals retain Qwen content timestamps",
        "audio_scope": "Native PCM-ready timing and ideal 0-transport-delay playback, not browser/speaker latency. "
                       "emitted.wav concatenates native PCM without gaps. ideal_playback.wav inserts only simulated "
                       "underrun silence, starts at first PCM, and omits initial time-to-first-PCM.",
        "first_chunk_comparisons": first_chunks,
        "results": results,
    })


if __name__ == "__main__":
    main()
