"""Denormalize fixed-poem evidence without rerunning any model."""

import argparse
import difflib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def summarize_trial(trial, rate):
    trace = read(trial / "trace.json")
    hift = read(trial / "hift_comparison.json")
    asr = read(trial / "transcription.json")
    emitted, reference = [asr[k]["text"] for k in ("emitted", "hift_native_prefix")]
    edits = difflib.SequenceMatcher(None, reference, emitted, autojunk=False).get_opcodes()
    raw = trace["raw_speech_tokens"]
    accepted = trace["accepted_speech_tokens"]
    eof = trace["bistream_eof"]
    peak_start = max(hift["blocks"], key=lambda b: b["first_40ms_vs_native"]["max_abs_error"])
    peak_end = max(hift["blocks"], key=lambda b: b["last_40ms_vs_native"]["max_abs_error"])
    return {
        "text_parts": len(trace["text_parts"]), "text_ids": len(trace["text_ids"]),
        "exact_token_decode": trace["decode"] == trace["encoded_text"],
        "generator_text_tokens_consumed": eof["text_tokens_pulled"] if eof else None,
        "raw_speech_tokens": len(raw), "accepted_speech_tokens": len(accepted),
        "raw_speech_tokens_before_eof": eof["prior_speech_yields"] if eof else None,
        "raw_speech_tokens_after_eof": len(raw) - eof["prior_speech_yields"] if eof else None,
        "forced_fill_count": sum(not event["sampled"] for event in trace["fill_events"]),
        "sampled_fill_count": sum(event["sampled"] for event in trace["fill_events"]),
        "termination": {"kind": trace["termination"], "id": trace["last_decoder_id"]}, "cancelled": trace["cancelled"],
        "blocks": len(trace["blocks"]), "samples": trace["output_samples"], "audio_s": trace["output_samples"] / rate,
        "hift_native_prefix_vs_incremental": hift["comparison"],
        "hift_incremental_replay_vs_emitted": hift["incremental_replay_vs_emitted"],
        "hift_first_40ms_peak": {"block": peak_start["index"], **peak_start["first_40ms_vs_native"]},
        "hift_last_40ms_peak": {"block": peak_end["index"], **peak_end["last_40ms_vs_native"]},
        "hift_first_block": hift["blocks"][0]["vs_native"],
        "zipformer": {"emitted": emitted, "native_prefix": reference,
                      "incremental_replay_text_equal": emitted == asr["hift_incremental"]["text"],
                      "native_prefix_to_emitted_edits": [
                         [reference[a:b], emitted[c:d]] for tag, a, b, c, d in edits if tag != "equal"]},
    }


def summarize_blank_trial(trial, rate):
    trace = read(trial / "trace.json")
    asr = read(trial / "transcription.json")
    return {
        "text_characters": len(trace["encoded_text"]),
        "text_parts": len(trace["text_parts"]),
        "zero_id_parts": sum(not part["ids"] for part in trace["text_parts"]),
        "text_ids": len(trace["text_ids"]), "exact_token_decode": trace["decode"] == trace["encoded_text"],
        "generator_eof": trace["bistream_eof"],
        "raw_speech_tokens": len(trace["raw_speech_tokens"]),
        "accepted_speech_tokens": len(trace["accepted_speech_tokens"]),
        "termination": {"kind": trace["termination"], "id": trace["last_decoder_id"]},
        "cancelled": trace["cancelled"], "blocks": len(trace["blocks"]),
        "mel_frames": sum(block["mel_shape"][2] for block in trace["blocks"]),
        "samples": trace["output_samples"], "audio_s": trace["output_samples"] / rate,
        "zipformer": asr["emitted"]["text"],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("batches", nargs="+", type=Path)
    parser.add_argument("--probe", type=Path)
    parser.add_argument("--blank-ab", action="store_true", help="Summarize raw/blank-only generator runs.")
    args = parser.parse_args()
    results = {
        "scope": "Fixed poem only, no historical SSE fragments/timing; Zipformer hypotheses are not oral ground truth.",
        "cases": {},
    }
    for batch in args.batches:
        setup = read(batch / "setup.json")
        summarize = summarize_blank_trial if args.blank_ab else summarize_trial
        for seed in setup["seeds"]:
            base = batch / str(seed)
            results["cases"][str(seed)] = {
                "arms": {trial.name: summarize(trial, setup["sample_rate"]) for trial in sorted(base.iterdir()) if trial.is_dir()},
                "entry_comparison": read(base / "entry_comparison.json"),
            }
    if args.probe:
        p = args.probe
        blocks = read(p / "hift_probe.json")["blocks"]
        keys = (
            "f0_hz_new_frames", "f0_native_prefix_vs_previously_stable_hz", "harmonic_source_same_f0",
            "merged_source_same_f0", "decode_window_same_native_source", "decode_prefix_from_incremental_source_same_f0",
        )
        results["seed17_B_probe"] = {
            **read(p / "full_flow.json"),
            "full_flow_zipformer": read(p / "full_flow_native_hift.asr.json")["text"],
            "different_voicing_frames": sum(block["f0_voicing_different_frames"] for block in blocks),
            "isolation_max_by_stage": {
                key: {"block": worst["block"], **worst[key]}
                for key in keys for worst in [max(blocks, key=lambda b: b[key]["max_abs"])]
            },
        }
    args.out.write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
