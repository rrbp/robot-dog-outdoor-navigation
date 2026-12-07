"""Summarize saved context A/B; no inference, output selection, or audio correction."""

import json
from pathlib import Path
import sys

import numpy as np
import soundfile as sf


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def seam_energy(pcm, offset, rate):
    # Adjacent 10 ms RMS windows: an acoustic observation, not a playback gate.
    frame = rate // 100
    results = []
    for dbfs in (-40, -50):
        threshold = 10 ** (dbfs / 20)
        counts = []
        for direction in (-1, 1):
            quiet = 0
            for step in range(200):
                begin = offset + step * frame if direction == 1 else offset - (step + 1) * frame
                block = pcm[begin:begin + frame]
                assert len(block) == frame
                if np.sqrt(np.mean(block.astype(np.float64) ** 2)) >= threshold:
                    break
                quiet += 1
            counts.append(quiet)
        results.append({"threshold_dbfs": dbfs, "before_s": counts[0] / 100,
                        "after_s": counts[1] / 100, "total_s": sum(counts) / 100})
    return results


def sentence_interval(pcm, sentences, index, rate):
    left, right = sentences[index:index + 2]
    start = left["asr_first_last_token_onsets_s"][1]
    end = right["asr_first_last_token_onsets_s"][0]
    frame = rate // 100
    begin = round(start * rate)
    count = (round(end * rate) - begin) // frame
    windows = pcm[begin:begin + count * frame].reshape(count, frame)
    rms = np.sqrt(np.mean(windows.astype(np.float64) ** 2, axis=1))
    best = current = 0
    for quiet in rms < 0.01:
        current = current + 1 if quiet else 0
        best = max(best, current)
    return {"reference_lines": [index + 1, index + 2], "asr_onset_interval_s": [start, end],
            "asr_text_slices": [left["asr_text_slice"], right["asr_text_slice"]],
            "right_reference_deletions": right["deletions"],
            "longest_quiet_s_at_minus40_dbfs": best / 100}


run = Path(sys.argv[1])
saved = read(run / "summary.json")
results = {}
for label, arms in saved["results"].items():
    results[label] = {}
    for arm, summary in arms.items():
        folder = run / label / arm
        trace = read(folder / "trace.json")
        coverage = read(folder / "transcription.coverage.json")
        pcm, rate = sf.read(folder / "emitted.wav", dtype="float32")
        assert len(pcm) == summary["samples"] and rate == saved["sample_rate"]
        acoustic = [row for row in trace["stages"] if "flow_cuda_ms" in row]
        lm = [row for row in trace["stages"] if "llm_excluding_text_pull_ms" in row]
        first = trace["segments"][0]
        first_block = first["acoustic_blocks"][0]
        seams = []
        for boundary in summary["boundaries"]:
            seams.append(boundary | {"pcm_boundary_s": boundary["sample_offset"] / rate,
                                     "adjacent_low_energy_windows": seam_energy(
                                         pcm, boundary["sample_offset"], rate)})
        results[label][arm] = {
            "first_pcm_s": summary["first_pcm_ns"] / 1e9,
            "first_pcm_from_first_nonempty_text_s": summary["first_pcm_from_first_nonempty_ids_ns"] / 1e9,
            "first_speech_id_s": first["draws"][0]["at_ns"] / 1e9,
            "first_flow_start_s": first_block["started_ns"] / 1e9,
            "first_flow_cuda_ms": float(acoustic[0]["flow_cuda_ms"]),
            "first_hift_cuda_ms": float(acoustic[0]["hift_cuda_ms"]),
            "first_acoustic_wall_ms": float(acoustic[0]["acoustic_wall_ms"]),
            "audio_s": len(pcm) / rate,
            "generation_wall_s": summary["arm_wall_ns"] / 1e9,
            "ideal_underruns_s": [row["underrun_ns"] / 1e9 for row in trace["chunks"] if row["underrun_ns"]],
            "flow_prefix_token_work": sum(int(row["input_tokens"]) for row in acoustic),
            "flow_cuda_sum_s": sum(float(row["flow_cuda_ms"]) for row in acoustic) / 1000,
            "hift_cuda_sum_s": sum(float(row["hift_cuda_ms"]) for row in acoustic) / 1000,
            "lm_stage_rows": lm,
            "lm_excluding_text_pull_sum_s": sum(float(row["llm_excluding_text_pull_ms"]) for row in lm) / 1000,
            "native_contexts": len(trace["segments"]),
            "native_chunks": len(trace["chunks"]),
            "seams": seams,
            "asr_bracketed_sentence_intervals": [
                sentence_interval(pcm, coverage["sentences"], index, rate) for index in (3, 7)],
            "asr_edit_observations": coverage["whole_poem"],
            "asr_sentences": coverage["sentences"],
        }

# Listening excerpts bracket lines 8–10 by the recognizer's onset estimates.
# They are derived copies of the unmodified native PCM, not matched-duration audio.
clips = run.parent / "listening"
clips.mkdir(exist_ok=True)
clip_records = []
for arm in ("A_continuous", "B_segmented"):
    folder = run / "turn_0008" / arm
    coverage = read(folder / "transcription.coverage.json")
    start = coverage["sentences"][7]["asr_first_last_token_onsets_s"][0] - 0.3
    end = coverage["sentences"][9]["asr_first_last_token_onsets_s"][1] + 0.6
    pcm, rate = sf.read(folder / "emitted.wav", dtype="float32")
    target = clips / f"turn_0008_{arm}_lines8to10.wav"
    sf.write(target, pcm[round(start * rate):round(end * rate)], rate, subtype="FLOAT")
    clip_records.append({"path": str(target), "source": str(folder / "emitted.wav"),
                         "start_s": start, "end_s": end})

report = {
    "scope": "Saved observations only. ASR edit gaps/homophones are not acoustic truth. "
             "RMS windows next to exact PCM seams do not measure perceived pauses; -40/-50 dBFS "
             "are declared analysis thresholds, never synthesis/playback gates. No trimming, "
             "normalization, fallback, retries or output filtering is applied to the experiment. "
             "ASR-bracketed sentence intervals are approximate; if the right sentence is absent, "
             "the bracket ends at a later sentence, not the intended reference boundary.",
    "results": results,
    "first_chunk_comparisons": saved["first_chunk_comparisons"],
    "listening_clips": clip_records,
}
(run.parent / "analysis.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
for turn, arms in results.items():
    for arm, row in arms.items():
        print(turn, arm, row["first_pcm_s"], row["audio_s"], row["generation_wall_s"],
              row["ideal_underruns_s"], [s["adjacent_low_energy_windows"] for s in row["seams"]])
