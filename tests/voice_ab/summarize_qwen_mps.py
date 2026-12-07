"""Aggregate completed Thor GPU-sharing trials without running either model."""

from argparse import ArgumentParser
from collections import defaultdict
import json
from pathlib import Path
from statistics import mean

from replay_qwen_mps import CONDITIONS
from replay_saved_segments import write_json


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def comparisons(reference, trial):
    left, right = (item["metrics"] for item in (reference, trial))
    previous, current = (item["trace"] for item in (reference, trial))
    return {
        "same_input_ids": previous["pulled_ids"] == current["pulled_ids"],
        "same_raw_ids_by_context": [a["raw_ids"] == b["raw_ids"] for a, b in
                                    zip(previous["segments"], current["segments"], strict=True)],
        "same_accepted_ids_by_context": [a["accepted_ids"] == b["accepted_ids"] for a, b in
                                         zip(previous["segments"], current["segments"], strict=True)],
        "same_first_pcm_bits": reference["first_pcm"] == trial["first_pcm"],
        "same_pcm_sample_count": left["summary"]["samples"] == right["summary"]["samples"],
        "same_qwen_text": left["qwen"]["text"] == right["qwen"]["text"],
        "same_qwen_usage": left["qwen"]["usage"] == right["qwen"]["usage"],
        "same_qwen_finish_reason": left["qwen"]["finish_reason"] == right["qwen"]["finish_reason"],
    }


def trial_metrics(item):
    data, trace = item["metrics"], item["trace"]
    h = data["headline"]
    playable = [row for row in trace["chunks"] if row["samples"]]
    takes = [row for row in data["blocks"] if row["segment"] == 0][:4]
    first = data["contexts"][0]
    qwen = data["qwen"]
    return {
        "first_pcm_s": h["first_pcm_ns"] / 1e9,
        "chunk2_gap_s": playable[1]["underrun_ns"] / 1e9,
        "chunk3_gap_s": h["chunk3_gap_ns"] / 1e9,
        "chunk4_gap_s": playable[3]["underrun_ns"] / 1e9,
        "max_gap_s": h["max_gap_ns"] / 1e9,
        "total_gap_s": h["total_gap_ns"] / 1e9,
        "stalls": h["stalls"],
        "late_max_gap_s": h["late_max_gap_ns"] / 1e9 if h["late_max_gap_ns"] is not None else None,
        "late_total_gap_s": h["late_total_gap_ns"] / 1e9 if h["late_total_gap_ns"] is not None else None,
        "late_stalls": h["late_stalls"],
        "joins_gap_s": [join["underrun_ns"] / 1e9 for join in data["summary"]["boundaries"]],
        "tts_end_s": data["summary"]["arm_wall_ns"] / 1e9,
        "qwen_ttft_s": h["qwen_ttft_ns"] / 1e9,
        "qwen_done_s": h["qwen_eof_ns"] / 1e9,
        "qwen_finish_s": (qwen["finish_ns"] - qwen["sent_ns"]) / 1e9,
        "qwen_last_text_s": (qwen["last_content_ns"] - qwen["sent_ns"]) / 1e9,
        "qwen_start_offset_s": h["qwen_sent_ns_from_origin"] / 1e9,
        "qwen_text_deltas": qwen["content_deltas"],
        "qwen_prompt_tokens": qwen["usage"]["prompt_tokens"],
        "qwen_completion_tokens": h["qwen_completion_tokens"],
        "qwen_finish_reason": qwen["finish_reason"],
        "first_accepted_s": first["first_accepted_ns"] / 1e9,
        **{f"accepted_{n}_s": timestamp / 1e9 for n, timestamp in h["accepted_ready_ns"].items()},
        "lm_first_cut_forward_host_ms": first["first_cut_forward"]["sum_ms"],
        "lm_first_cut_sample_host_ms": first["first_cut_sample"]["sum_ms"],
        "lm_first_context_wall_ms": first["llm_wall_ms"],
        "lm_first_context_text_pull_ms": first["llm_text_pull_ms"],
        "flow_total_ms": h["total_flow_ms"],
        "hift_total_ms": h["total_hift_ms"],
        "pcm_samples": data["summary"]["samples"],
        "chunks": [
            {"input_tokens": row["input_tokens"],
             "accepted_ready_s": row["token_input_ready_ns"] / 1e9,
             "input_late_by_s": (None if row["ready_minus_prev_playback_end_ns"] is None
                                 else row["ready_minus_prev_playback_end_ns"] / 1e9),
             "flow_ms": row["flow_cuda_ms"], "hift_ms": row["hift_cuda_ms"],
             "pcm_ready_s": row["pcm_ready_ns"] / 1e9} for row in takes
        ],
    }


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("--output", type=Path, help="Write JSON to a new file.")
    args = parser.parse_args()
    conditions, rows, refs = {}, [], {}
    for condition, percent in CONDITIONS.items():
        root = args.study / condition
        paths = sorted(root.glob("rep*/turn_*/metrics.json"))
        conditions[condition] = {
            "nominal_qwen_percentage": percent, "completed_formal_trials": len(paths),
            "setup_model": read(root / "setup_model.json") if paths else None,
            "setup_start": read(root / "setup_start.json") if paths else None,
        }
        for path in paths:
            turn, rep = path.parent.name, path.parent.parent.name
            item = {"metrics": read(path), "trace": read(path.with_name("trace.json")),
                    "first_pcm": path.with_name("first_pcm.f32le").read_bytes()}
            if condition == "no_mps":
                refs[rep, turn] = item
            row = trial_metrics(item) | {"condition": condition, "rep": rep, "turn": turn,
                                         "trial_directory": str(path.parent.relative_to(args.study))}
            if (rep, turn) in refs:
                ref = refs[rep, turn]
                row["comparison_to_no_mps"] = comparisons(ref, item)
                row["comparison_to_no_mps"]["same_qwen_request_body"] = (
                    conditions[condition]["setup_start"]["body"] == conditions["no_mps"]["setup_start"]["body"])
                row["delta_chunk3_vs_no_mps_s"] = (
                    row["chunk3_gap_s"] - ref["metrics"]["headline"]["chunk3_gap_ns"] / 1e9)
            rows.append(row)

    groups = defaultdict(list)
    for row in rows:
        groups[row["condition"], row["turn"]].append(row)
    means = []
    for (condition, turn), group in groups.items():
        # Preserve per-repetition results; with n=2 a mean is only a compact description.
        metrics = {key: mean(r[key] for r in group) for key, value in group[0].items()
                   if isinstance(value, (float, int))}
        means.append({"condition": condition, "turn": turn, "n": len(group), **metrics})

    result = {"qwen_done": "observed SSE [DONE], not HTTP transport EOF",
              "conditions": conditions, "formal_trials": rows, "means_by_turn": means}
    if args.output:
        write_json(args.output, result)
    print("condition\tturn\tcount\tfirst PCM (s)\tgap #3 (s)\tmax/total gap (s)\t"
          "late total (s)\tmean stalls\tQwen TTFT/[DONE] (s)\tmean Qwen new tokens")
    for row in means:
        late = f"{row['late_total_gap_s']:.3f}" if "late_total_gap_s" in row else "-"
        print(f"{row['condition']}\t{row['turn']}\t{row['n']}\t{row['first_pcm_s']:.3f}\t"
              f"{row['chunk3_gap_s']:.3f}\t{row['max_gap_s']:.3f}/{row['total_gap_s']:.3f}\t"
              f"{late}\t{row['stalls']:.1f}\t{row['qwen_ttft_s']:.3f}/{row['qwen_done_s']:.3f}\t"
              f"{row['qwen_completion_tokens']:.1f}")


if __name__ == "__main__":
    main()
