"""Compare complete concatenated PCM's Zipformer .asr.json to the 12-line poem.

Usage: python analyze_poem_coverage.py TURN/A.asr.json TURN/B.asr.json [...]
Also accepts per-arm transcription.json files from transcribe_ab.py --emitted-only.
One adjacent .coverage.json per input, with zero-based half-open character spans.
No model inference, pinyin normalization, acoustic judgment or acceptance rules.
"""

import argparse
from collections import Counter
import json
from pathlib import Path
import re


def text_chars(text):
    # Zipformer emits " SIL" in a final hypothesis when it recognizes silence.
    chars = ((match.group(), match.start())
             for match in re.finditer(r"(?<![A-Za-z])SIL(?![A-Za-z])|.", text))
    return [(char, offset) for char, offset in chars if char != "SIL" and char.isalnum()]


def align(reference, recognized):
    # Global ordered Levenshtein alignment. Resolve ties by more exact matches,
    # then fewer gap runs, then deterministic operation order.
    cells = {(0, 0): {"=": ((0, 0, 0), None)}}
    for i in range(len(reference) + 1):
        for j in range(len(recognized) + 1):
            if i == 0 and j == 0:
                continue
            choices = {}
            if i and j:
                op = "=" if reference[i - 1] == recognized[j - 1] else "S"
                choices[op] = (i - 1, j - 1)
            if i:
                choices["D"] = (i - 1, j)
            if j:
                choices["I"] = (i, j - 1)
            cells[i, j] = {
                op: min(((edits + (op != "="), negative_matches - (op == "="),
                          gap_runs + (op in "DI" and op != prev)), (a, b, prev))
                        for prev, ((edits, negative_matches, gap_runs), _) in cells[a, b].items())
                for op, (a, b) in choices.items()
            }

    i, j = len(reference), len(recognized)
    op = min(cells[i, j], key=lambda key: cells[i, j][key][0])
    steps = []
    while i or j:
        a, b, prev = cells[i, j][op][1]
        steps.append((op, a, i, b, j))
        i, j, op = a, b, prev
    return steps[::-1]


def summarize(steps, reference, recognized):
    counts = Counter(op for op, *_ in steps)
    gaps = []
    for op, a, i, b, j in steps:
        if op != "D":
            continue
        # Adjacent reference deletions at the same ASR cursor are one gap.
        if gaps and gaps[-1]["reference_span"][1] == a and gaps[-1]["asr_cursor"] == b:
            gaps[-1]["reference_span"][1] = i
        else:
            gaps.append({"reference_span": [a, i], "asr_cursor": b})
    for gap in gaps:
        a, i = gap["reference_span"]
        b = gap["asr_cursor"]
        gap["text"] = reference[a:i]
        gap["neighbor_token_onsets_s"] = [
            recognized[b - 1][1] if b else None,
            recognized[b][1] if b < len(recognized) else None,
        ]
    return {
        "exact": counts["="],
        "substitutions": counts["S"],
        "deletions": counts["D"],
        "insertions": counts["I"],
        "edit_distance": counts["S"] + counts["D"] + counts["I"],
        "alignment_ops": "".join(op for op, *_ in steps),
        "longest_deletion_chars": max((len(gap["text"]) for gap in gaps), default=0),
        "deletion_runs": gaps,
    }


def analyze(lines, asr):
    normalized_lines = ["".join(char for char, _ in text_chars(line)) for line in lines]
    reference = "".join(normalized_lines)
    raw_text = asr["text"]
    raw_chars = text_chars(raw_text)
    token_text = "".join(asr["tokens"])
    # Map text offsets back to ASR onsets after string reconstruction; SIL can
    # span multiple tokens (e.g. " S", "IL").
    token_onsets = [timestamp for token, timestamp in
                    zip(asr["tokens"], asr["token_timestamps_s"], strict=True) for _ in token]
    recognized = [(char, token_onsets[offset]) for char, offset in text_chars(token_text)]
    hypothesis = "".join(char for char, _ in recognized)
    assert hypothesis == "".join(char for char, _ in raw_chars), (
        "ASR text and timestamped tokens do not reconstruct the same normalized string")
    steps = align(reference, hypothesis)

    sentences, cursor = [], 0
    for number, (line, normalized) in enumerate(zip(lines, normalized_lines, strict=True), 1):
        end = cursor + len(normalized)
        # Assign insertions at a line boundary to the following line (or the
        # final line at reference EOF), so each ASR character belongs to one line.
        line_steps = [step for step in steps if cursor <= step[1] < end or
                      (end == len(reference) and step[1] == end)]
        b, j = line_steps[0][3], line_steps[-1][4]
        raw_b = raw_chars[b][1] if b < len(raw_chars) else len(raw_text)
        raw_j = raw_chars[j - 1][1] + 1 if j > b else raw_b
        sentences.append({
            "line": number,
            "reference_text": line,
            "reference_span": [cursor, end],
            "asr_span": [b, j],
            "asr_text_span": [raw_b, raw_j],
            "asr_text_slice": raw_text[raw_b:raw_j],
            "asr_first_last_token_onsets_s": [recognized[b][1], recognized[j - 1][1]] if j > b else None,
            **summarize(line_steps, reference, recognized),
        })
        cursor = end
    return {
        "scope": ("Offline Zipformer transcript alignment only; not acoustic ground truth or a gate. "
                  "S/D/I can reflect recognition errors, including homophones in S. Alphanumeric "
                  "characters only, excluding Zipformer SIL; no phonetic equivalence. "
                  "Time spans are ASR token onset estimates, not utterance end or measured pauses. "
                  "Gap times bracket neighboring recognized tokens, not the missing audio. "
                  "Character spans index normalized strings, except asr_text_span indexes asr_text. "
                  "Tied alignments may shift a neighboring substitution across a line boundary."),
        "asr_text": raw_text,
        "asr_normalized": hypothesis,
        "reference_normalized": reference,
        "whole_poem": summarize(steps, reference, recognized),
        "sentences": sentences,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asr", type=Path, nargs="+")
    args = parser.parse_args()
    lines = Path(__file__).with_name("poem.txt").read_text(encoding="utf-8").splitlines()
    for source in args.asr:
        asr = json.loads(source.read_text(encoding="utf-8"))
        result = analyze(lines, asr["emitted"] if source.name == "transcription.json" else asr)
        output = source.with_suffix(".coverage.json")
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(output)
