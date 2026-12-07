"""Compare baseline and FILL/EOF candidate with archived text IDs, speaker and RNG."""

import argparse
import ast
import inspect
import json
import logging
from pathlib import Path
from types import MethodType
from unittest.mock import patch

import soundfile as sf
import torch

from application.voice import config
from probe_b import render_full_flow
from replay_saved_acoustics import load_acoustics
from synthesize_ab import compare_variant, write_json


def load_bistream(path, native_method):
    source = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    base, = [node for node in source.body if isinstance(node, ast.ClassDef) and node.name == "Qwen2LM"]
    method, = [node for node in base.body if isinstance(node, ast.FunctionDef) and node.name == "inference_bistream"]
    scope = dict(inspect.unwrap(native_method).__globals__)
    # Load only the method body; all other LM code, including sampling, stays live and shared.
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), scope)
    return scope[method.name]


def read_lm_fixture(turn):
    events = [json.loads(line) for line in (turn / "native.jsonl").read_text(encoding="utf-8").splitlines()]
    ids = [token for row in events if row["kind"] == "text_encoded" for token in row["ids"]]
    raw_rows = [row for row in events if row["kind"] == "speech_raw_yield"]
    raw = [row["token"] for row in raw_rows]
    accepted = [row["token"] for row in events if row["kind"] == "speech_accepted"]
    first_tail = next(row for row in events if row["kind"] == "speech_sample" and not row["ignore_eos"])
    assert len(ids) == first_tail["text_tokens_pulled"]
    return ids, {
        "raw": raw,
        "accepted": accepted,
        "pre_tail_raw": [row["token"] for row in raw_rows if row["forward_index"] < first_tail["forward_index"]],
        "tail_start_forward": first_tail["forward_index"],
    }


def replay_lm(native, method, text_ids, speaker, rng):
    llm = native.llm
    forward, sample = llm.llm.forward_one_step, llm.sampling_ids
    bistream = MethodType(method, llm)
    raw, forwards, draws = [], [], []

    def record_tokens(*args, **kwargs):
        for token in bistream(*args, **kwargs):
            raw.append(token)
            yield token

    def record_forward(xs, masks, cache=None):
        forwards.append({"input_positions": xs.shape[1], "kv_positions": masks.shape[-1]})
        return forward(xs, masks, cache=cache)

    def record_sample(scores, history, sampling, ignore_eos=True):
        token = sample(scores, history, sampling, ignore_eos=ignore_eos)
        draws.append({"token": token, "ignore_eos": ignore_eos, "forward_index": len(forwards) - 1,
                      "raw_count": len(raw)})
        return token

    # Recreate the exact per-ID iterator on the same native LM stream, without a Qwen request.
    text = (torch.tensor([[token]], device=native.device, dtype=torch.int32) for token in text_ids)
    torch.set_rng_state(rng["cpu"])
    torch.cuda.set_rng_state(rng["cuda"], device=native.device)
    uuid = "offline_saved_lm_eof"
    native.tts_speech_token_dict[uuid], native.llm_end_dict[uuid] = [], False
    with patch.object(llm, "inference_bistream", record_tokens), \
         patch.object(llm.llm, "forward_one_step", record_forward), \
         patch.object(llm, "sampling_ids", record_sample):
        native.llm_job(text, speaker["prompt_text"], speaker["llm_prompt_speech_token"],
                       speaker["llm_embedding"], uuid)
    accepted = native.tts_speech_token_dict.pop(uuid)
    assert native.llm_end_dict.pop(uuid)
    tail = next(row for row in draws if not row["ignore_eos"])
    return {
        "raw": raw, "accepted": accepted, "pre_tail_raw": raw[:tail["raw_count"]],
        "tail_start_forward": tail["forward_index"], "forwards": forwards, "samples": draws,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--turns", type=int, nargs="+", default=[3, 8])
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    logging.basicConfig(level=logging.INFO)
    session = json.loads((args.session / "session.json").read_text(encoding="utf-8"))
    speaker = torch.load(args.session / "speaker.pt", weights_only=True, map_location="cpu")
    assert speaker["prompt_text"][0].tolist() == session["prompt_text_ids"]
    assert speaker["llm_prompt_speech_token"][0].tolist() == session["prompt_speech_ids"]
    assert speaker["flow_prompt_speech_token"][0].tolist() == session["flow_prompt_speech_ids"]
    native, rate = load_acoustics(config.TTS, session["fp16"], with_speech_lm=True)
    assert rate == session["sample_rate"]
    live = native.llm.inference_bistream
    methods = {"baseline": load_bistream(args.baseline, live), "candidate": load_bistream(args.candidate, live)}
    results = {}
    for turn_id in args.turns:
        name = f"turn_{turn_id:04d}"
        target = args.output / name
        target.mkdir()
        turn = args.session / name
        text_ids, archived = read_lm_fixture(turn)
        rng = torch.load(turn / "tts_rng.pt", weights_only=True, map_location="cpu")
        arms, pcm_counts = {}, {}
        for arm, method in methods.items():
            print(f"{name}/{arm}: starting native LM", flush=True)
            run = replay_lm(native, method, text_ids, speaker, rng)
            arms[arm] = run
            write_json(target / f"{arm}_trace.json", run)
            _, speech = render_full_flow(native, speaker, run["accepted"])
            pcm = speech[0].float().cpu().numpy()
            pcm_counts[arm] = len(pcm)
            sf.write(target / f"{arm}.wav", pcm, rate, subtype="FLOAT")
            print(f"{name}/{arm}: {len(run['accepted'])} accepted speech IDs; {len(pcm)} samples", flush=True)
        baseline, candidate = arms["baseline"], arms["candidate"]
        results[name] = {
            "source_text_ids": text_ids,
            "archived_first_tail_forward": archived["tail_start_forward"],
            "baseline_vs_archived": {field: compare_variant(baseline, archived, field)
                                     for field in ("raw", "accepted", "pre_tail_raw")},
            "candidate_vs_baseline": {field: compare_variant(candidate, baseline, field)
                                       for field in ("raw", "accepted", "pre_tail_raw")},
            "tail_entry": {arm: {"index": run["tail_start_forward"],
                                  **run["forwards"][run["tail_start_forward"]]} for arm, run in arms.items()},
            "terminal_draw": {arm: run["samples"][-1] for arm, run in arms.items()},
            "pcm_counts": pcm_counts,
        }
        write_json(target / "comparison.json", results[name])
    write_json(args.output / "summary.json", {
        "baseline": str(args.baseline),
        "candidate": str(args.candidate),
        "session": str(args.session),
        "sample_rate": rate,
        "fp16": native.fp16,
        "scope": "Fixed archived token iterator, prompt tensors and per-turn Torch CPU/CUDA RNG. Both arms share "
                 "native sampling, native silent filtering, same model weights and the same full Flow+HiFT noise. "
                 "No Qwen, retokenization, retries or candidate selection.",
        "results": results,
    })


if __name__ == "__main__":
    main()
