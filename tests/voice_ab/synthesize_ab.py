"""Fixed poem: isolate the native text entry and then replay the same mel through both HiFTs."""

import argparse
import json
import logging
from pathlib import Path
import platform
import re
import shutil
from threading import Event
import time

import numpy as np
import soundfile as sf
import torch

from application.voice import config, tts


HERE = Path(__file__).resolve().parent
VARIANTS = ("A_delta", "B_generator", "C_string")
BLANK_VARIANTS = ("A_delta_raw", "A_delta_normalized", "B_generator_raw", "B_generator_normalized")


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def rms(signal):
    return float(np.sqrt(np.mean(np.square(signal, dtype=np.float64))))


def compare_pcm(actual, expected, rate):
    common = min(actual.size, expected.size)
    error = actual[:common].astype(np.float64) - expected[:common]
    peak = int(np.argmax(np.abs(error))) if common else None
    return {
        "actual_samples": int(actual.size), "reference_samples": int(expected.size),
        "aligned_common_samples": common, "max_abs_error": float(abs(error[peak])) if common else None,
        "rms_error": rms(error) if common else None, "reference_rms": rms(expected[:common]) if common else None,
        "peak_error_sample": peak, "peak_error_s": peak / rate if common else None,
    }


def compare_variant(first, second, field):
    a, b = first[field], second[field]
    common = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
    return {"equal": a == b, "lengths": [len(a), len(b)], "common_prefix": common,
            "first_different": [a[common:common + 5], b[common:common + 5]]}


def plan_blank_ab(parts, replace_blank):
    """Apply only native replace_blank to the complete fixed poem, then project onto old cuts."""
    raw = "".join(parts)
    normalized = replace_blank(raw)
    char_map, normalized_parts = [], []
    raw_index = normalized_index = 0
    # Native replace_blank is deletion-only; in this fixture every blank is deleted.
    for delta_index, part in enumerate(parts):
        start = normalized_index
        for char in part:
            kept = normalized_index < len(normalized) and char == normalized[normalized_index]
            char_map.append({
                "raw_index": raw_index, "raw_char": char, "delta_index": delta_index,
                "normalized_index": normalized_index if kept else None,
                "normalized_char": char if kept else None,
            })
            raw_index += 1
            normalized_index += kept
        normalized_parts.append(normalized[start:normalized_index])
    return {
        "scope": "Text frozen before inference; not an online normalizer or an SSE replay.",
        "transform": "cosyvoice.utils.frontend_utils.replace_blank on the complete fixed poem; no other frontend action",
        "raw_text": raw, "normalized_text": normalized, "raw_delta_parts": parts,
        "normalized_delta_parts": normalized_parts, "char_map": char_map,
    }


class Capture:
    """Calls the exact native methods; hooks record inputs, outputs and existing logger events."""

    def __init__(self, model, start):
        self.model = model
        self.native = model.model
        self.start = start
        self.text_pulled = 0
        self.in_lm = False
        self.text_parts, self.samples, self.fills, self.raw = [], [], [], []
        self.checked_by_nucleus, self.redraws = [], []
        self.mel, self.blocks, self.pcm = [], [], []
        self.eof = None

    def elapsed_ms(self):
        return round((time.perf_counter() - self.start) * 1000, 3)

    def install(self):
        frontend = self.model.frontend
        native, llm = self.native, self.native.llm
        hift = native.hift
        tokenizer = frontend.tokenizer.tokenizer
        extract, to_wave = frontend._extract_text_token, native.token2wav
        llm_job, sampling_ids, hift_stream = native.llm_job, llm.sampling_ids, hift.inference_stream
        from cosyvoice.utils import common

        nucleus, redraw = common.nucleus_sampling, common.random_sampling

        def take_text(text):
            ids, lengths = extract(text)
            if isinstance(text, str):
                encoded = ids.flatten().tolist()
                decoded = tokenizer.decode(encoded, skip_special_tokens=False, clean_up_tokenization_spaces=False)
                self.text_parts.append({"text": text, "ids": encoded, "decode": decoded,
                                        "decode_exact": decoded == text, "ms": self.elapsed_ms()})
                return ids, lengths

            def pull_ids():
                for token in ids:
                    self.text_pulled += 1
                    yield token
                self.eof = {"ms": self.elapsed_ms(), "text_tokens_pulled": self.text_pulled,
                            "prior_speech_yields": len(self.raw)}

            return pull_ids(), lengths

        def watch_job(text, prompt_text, llm_prompt_speech_token, llm_embedding, uuid, cancel_event):
            self.in_lm = True
            self.uuid = uuid
            try:
                llm_job(text, prompt_text, llm_prompt_speech_token, llm_embedding, uuid, cancel_event)
            finally:
                self.accepted = native.tts_speech_token_dict[uuid][:]
                self.in_lm = False

        def watch_yields(method):
            def wrapper(*args, **kwargs):
                for i in method(*args, **kwargs):
                    self.raw.append({"id": int(i), "ms": self.elapsed_ms(), "text_tokens_pulled": self.text_pulled})
                    yield i
            return wrapper

        def watch_sampling(weighted_scores, decoded_tokens, sampling, ignore_eos=True):
            idx = len(decoded_tokens)
            top_id = sampling_ids(weighted_scores, decoded_tokens, sampling, ignore_eos=ignore_eos)
            self.samples.append({"index": idx, "id": int(top_id), "ignore_eos_arg": ignore_eos,
                                 "ms": self.elapsed_ms(), "text_tokens_pulled": self.text_pulled,
                                 "nucleus_candidate": self.checked_by_nucleus[-1],
                                 "redrawn": len(self.redraws) > 0 and self.redraws[-1][0] == idx})
            return top_id

        def watch_nucleus(*args, **kwargs):
            idx = nucleus(*args, **kwargs)
            self.checked_by_nucleus.append(int(idx))
            return idx

        def watch_redraw(weighted_scores, decoded_tokens, sampling):
            idx = redraw(weighted_scores, decoded_tokens, sampling)
            self.redraws.append([len(decoded_tokens), int(idx)])
            return idx

        def watch_mel(speech_feat, cache, finalize=False):
            # Keep GPU view until token2wav's native sync; moving it earlier would serialize Flow and HiFT.
            speech, state = hift_stream(speech_feat, cache, finalize=finalize)
            self.pending_mel = speech_feat
            return speech, state

        def watch_wave(token, prompt_token, prompt_feat, embedding, token_offset, uuid,
                       stream=False, finalize=False, speed=1.0):
            pre = self.elapsed_ms()
            speech = to_wave(token, prompt_token, prompt_feat, embedding, token_offset, uuid,
                             stream=stream, finalize=finalize, speed=speed)
            post = self.elapsed_ms()
            mel = self.pending_mel.detach().cpu()
            self.mel.append(mel)
            cache = native.hift_cache_dict[uuid]
            self.blocks.append({
                "index": len(self.blocks), "token_offset": token_offset, "flow_tokens": token.flatten().tolist(),
                "call_ms": pre, "native_output_ready_ms": post, "flow_stream": stream, "finalize": finalize,
                "mel_shape": list(mel.shape), "mel_dtype": str(mel.dtype),
                "hift_window_frames": cache["window_frames"], "hift_retained_frames": cache["mel"].shape[2],
                "hift_offset_after": cache["speech_offset"],
            })
            return speech

        class NativeEvents(logging.Handler):
            def emit(_, record):
                match = re.fullmatch(r"fill_token index (\d+) next fill_token index (\d+)", record.getMessage())
                if match and self.in_lm:
                    index, next_fill_index = map(int, match.groups())
                    sampled = bool(self.samples and self.samples[-1]["index"] == index)
                    self.fills.append({"index": index, "next_fill_index": next_fill_index, "sampled": sampled,
                                       "text_tokens_pulled": self.text_pulled, "ms": self.elapsed_ms()})

        original = {
            (frontend, "_extract_text_token"): extract, (native, "llm_job"): llm_job,
            (llm, "inference_bistream"): llm.inference_bistream, (llm, "inference"): llm.inference,
            (llm, "sampling_ids"): sampling_ids, (common, "nucleus_sampling"): nucleus,
            (common, "random_sampling"): redraw, (hift, "inference_stream"): hift_stream,
            (native, "token2wav"): to_wave,
        }
        self.original = original
        frontend._extract_text_token = take_text
        native.llm_job = watch_job
        llm.inference_bistream = watch_yields(llm.inference_bistream)
        llm.inference = watch_yields(llm.inference)
        llm.sampling_ids = watch_sampling
        common.nucleus_sampling, common.random_sampling = watch_nucleus, watch_redraw
        hift.inference_stream = watch_mel
        native.token2wav = watch_wave
        self.events = NativeEvents()
        logging.getLogger().addHandler(self.events)

    def uninstall(self):
        logging.getLogger().removeHandler(self.events)
        for (owner, name), value in self.original.items():
            setattr(owner, name, value)

    def generate(self, argument, label, output):
        cancel = Event()
        offset = 0
        self.install()
        try:
            for pcm in tts.synthesize(self.model, argument, cancel):
                block = self.blocks[len(self.pcm)]
                block.update({"sample_offset": offset, "output_ms": self.elapsed_ms(), "samples": len(pcm)})
                offset += len(pcm)
                self.pcm.append(pcm)
                print(f"{label} audio block={block['index']} samples={len(pcm)} offset={offset}", flush=True)
        finally:
            self.uninstall()
            if self.pcm:
                sf.write(output / "emitted.wav", np.concatenate(self.pcm), self.model.sample_rate, subtype="FLOAT")
            torch.save(self.mel, output / "mel.pt")
            text_ids = [i for p in self.text_parts for i in p["ids"]]
            tokenizer = self.model.frontend.tokenizer.tokenizer
            call_trace = self.samples + [dict(event, id=self.native.llm.fill_token) for event in self.fills if not event["sampled"]]
            call_trace.sort(key=lambda event: event["index"])
            llm = self.native.llm
            last_id = call_trace[-1]["id"] if call_trace else None
            termination = "native_aborted" if cancel.is_set() else (
                "eos" if last_id == llm.eos_token else "special_stop" if last_id in llm.stop_token_ids else "max_length")
            write_json(output / "trace.json", {
                "native_uuid": getattr(self, "uuid", None),
                "text_parts": self.text_parts, "encoded_text": "".join(part["text"] for part in self.text_parts),
                "text_ids": text_ids, "decode": tokenizer.decode(text_ids, skip_special_tokens=False, clean_up_tokenization_spaces=False),
                "text_tokens_pulled": self.text_pulled, "bistream_eof": self.eof,
                "fill_events": self.fills, "sampled_trajectory": self.samples,
                "raw_decoder_ids_with_controls": [event["id"] for event in call_trace],
                "raw_speech_tokens": [event["id"] for event in self.raw], "raw_speech_yield_events": self.raw,
                "accepted_speech_tokens": getattr(self, "accepted", []),
                "last_decoder_id": last_id, "termination": termination,
                "cancelled": cancel.is_set(), "blocks": self.blocks, "output_samples": offset,
            })


@torch.inference_mode()
def replay_hift(model, output):
    rate = model.sample_rate
    hift = model.model.hift
    trace = json.loads((output / "trace.json").read_text(encoding="utf-8"))
    emitted, _ = sf.read(output / "emitted.wav", dtype="float32")
    cache, prefix, native_offset = None, [], 0
    incremental_pcm, native_pcm, details = [], [], []
    for block, mel in zip(trace["blocks"], torch.load(output / "mel.pt", weights_only=True), strict=True):
        mel = mel.to(model.model.device)
        prefix.append(mel)
        with torch.cuda.amp.autocast(model.model.fp16):
            ref, _ = hift.inference(speech_feat=torch.cat(prefix, dim=2), finalize=block["finalize"])
            actual, cache = hift.inference_stream(speech_feat=mel, cache=cache, finalize=block["finalize"])
        current = actual[0].cpu().float().numpy()
        reference = ref[0, native_offset:].cpu().float().numpy()
        offset = block["sample_offset"]
        logged = emitted[offset:offset + block["samples"]]
        metrics = compare_pcm(current, reference, rate)
        boundary_width = min(int(rate * 0.04), len(current), len(reference))
        details.append({
            "index": block["index"], "finalize": block["finalize"],
            "prefix_mel_frames": sum(d.shape[2] for d in prefix),
            "native_sample_offset": native_offset, "incremental_sample_offset": cache["speech_offset"] - len(current),
            "vs_native": metrics, "first_40ms_vs_native": compare_pcm(current[:boundary_width], reference[:boundary_width], rate),
            "last_40ms_vs_native": compare_pcm(current[len(current) - boundary_width:], reference[len(reference) - boundary_width:], rate),
            "vs_emitted": compare_pcm(current, logged, rate),
        })
        native_offset += len(reference)
        incremental_pcm.append(current)
        native_pcm.append(reference)
    incremental_pcm, native_pcm = np.concatenate(incremental_pcm), np.concatenate(native_pcm)
    sf.write(output / "hift_native_prefix.wav", native_pcm, rate, subtype="FLOAT")
    sf.write(output / "hift_incremental.wav", incremental_pcm, rate, subtype="FLOAT")
    summary = compare_pcm(incremental_pcm, native_pcm, rate)
    boundary = max(details, key=lambda item: item["first_40ms_vs_native"]["max_abs_error"] or 0)
    write_json(output / "hift_comparison.json", {
        "comparison": summary, "worst_start_boundary_block": boundary["index"],
        "incremental_replay_vs_emitted": compare_pcm(incremental_pcm, emitted, rate), "blocks": details,
    })
    print(f"{output.name} HiFT: {summary}", flush=True)


def buffer_id(tensor):
    return {"data_ptr_within_process": tensor.data_ptr(), "shape": list(tensor.shape), "dtype": str(tensor.dtype),
            "device": str(tensor.device), "first_four": tensor.flatten()[:4].tolist(), "last_four": tensor.flatten()[-4:].tolist()}


def use_archived_prompt(speaker, archive_path, output):
    """Pin the archived LM/Flow token conditioning in this test, not the application."""
    archive = json.loads(archive_path.read_text(encoding="utf-8"))
    torch.save({key: value.detach().cpu() for key, value in speaker.items()}, output / "speaker_extracted.pt")
    extracted = {
        "text_ids": speaker["prompt_text"].flatten().tolist(),
        "llm_speech_ids": speaker["llm_prompt_speech_token"].flatten().tolist(),
        "flow_speech_ids": speaker["flow_prompt_speech_token"].flatten().tolist(),
    }
    text = speaker["prompt_text"].new_tensor([archive["prompt_text_ids"]])
    speech = speaker["llm_prompt_speech_token"].new_tensor([archive["prompt_speech_ids"]])
    speech_len = speaker["llm_prompt_speech_token_len"].new_tensor([speech.shape[1]])
    speaker.update({
        "prompt_text": text, "prompt_text_len": speaker["prompt_text_len"].new_tensor([text.shape[1]]),
        "llm_prompt_speech_token": speech, "llm_prompt_speech_token_len": speech_len,
        "flow_prompt_speech_token": speech, "flow_prompt_speech_token_len": speech_len,
    })
    torch.save({key: value.detach().cpu() for key, value in speaker.items()}, output / "speaker_effective.pt")
    return {
        "scope": "Test-only pin of archived prompt IDs; prompt mel/features and embeddings are newly extracted and unchanged by the pin.",
        "archive_setup": str(archive_path), "speaker_extracted": "speaker_extracted.pt",
        "speaker_effective": "speaker_effective.pt", "extracted": extracted,
        "archived": {"text_ids": archive["prompt_text_ids"], "speech_ids": archive["prompt_speech_ids"]},
        "effective": {
            "text_ids": speaker["prompt_text"].flatten().tolist(),
            "llm_speech_ids": speaker["llm_prompt_speech_token"].flatten().tolist(),
            "flow_speech_ids": speaker["flow_prompt_speech_token"].flatten().tolist(),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs="+", required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--blank-ab", action="store_true",
                      help="Run raw/blank-only across both generators; retain emitted audio without HiFT replay.")
    mode.add_argument("--blank-ab-archived-prompt", type=Path,
                      help="Run only the two whole-generator arms and use prompt IDs from this archived setup JSON.")
    args = parser.parse_args()
    archived_prompt = args.blank_ab_archived_prompt
    blank_ab = args.blank_ab or archived_prompt is not None
    args.output.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(threadName)s %(message)s")
    from application.voice.tts import SPEAKER_ID

    fixture = "  ".join((HERE / "poem.txt").read_text(encoding="utf-8").splitlines())
    # Fixed pseudo-delta boundaries crossing vocabulary boundaries, no simulated arrivals.
    cuts, i = [], 0
    while i < len(fixture):
        width = (1, 2, 1, 3, 2, 1, 4, 1)[len(cuts) % 8]
        cuts.append(fixture[i:i + width])
        i += width
    model = tts.load(config.TTS)
    from cosyvoice.utils.common import set_all_random_seed

    if blank_ab:
        from cosyvoice.utils.frontend_utils import replace_blank

        blank_plan = plan_blank_ab(cuts, replace_blank)
        write_json(args.output / "input_map.json", blank_plan)
        if archived_prompt is not None:
            variants = BLANK_VARIANTS[2:]
            pairs = ((variants[0], variants[1]),)
        else:
            variants = BLANK_VARIANTS
            pairs = ((variants[0], variants[1]), (variants[2], variants[3]),
                     (variants[0], variants[2]), (variants[1], variants[3]))
    else:
        variants = VARIANTS
        pairs = ((variants[0], variants[1]), (variants[1], variants[2]))

    native = model.model
    hift, llm = native.hift, native.llm
    source = hift.m_source
    speaker = model.frontend.spk2info[SPEAKER_ID]
    prompt_pin = use_archived_prompt(speaker, archived_prompt, args.output) if archived_prompt is not None else None
    source_manifest = config.ROOT / "patches/cosyvoice_voice_source.json"
    model_manifest = config.ROOT / "patches/voice_models.json"
    patches = [f"cosyvoice_voice_{name}.patch" for name in ("cancel", "latency", "timing", "token", "hift")]
    snapshots = [
        "application/voice/tts.py", "application/voice/config.py",
        *[f"third_party/CosyVoice/cosyvoice/{name}.py" for name in (
            "cli/cosyvoice", "cli/frontend", "cli/model", "llm/llm", "utils/common", "utils/frontend_utils",
            "hifigan/generator", "hifigan/f0_predictor", "flow/flow", "flow/flow_matching",
        )],
    ]
    for rel in snapshots:
        dest = args.output / "source_snapshot" / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(config.ROOT / rel, dest)
    write_json(args.output / "setup.json", {
        "fixture": fixture, "fixture_origin": "voice_hift_20261114/user_test.log session a541e02488c2, poem only; lines joined by two spaces as in previous audit",
        "simulated_delta_parts": cuts, "not_historical_sse_replay": True,
        "all_text_available_from_start": True, "not_performance_benchmark": "native logging and CPU diagnostic copies can perturb timing",
        "experiment": "blank_ab" if blank_ab else "entry_ab", "arms": variants, "prompt_pin": prompt_pin,
        "seeds": args.seeds, "platform": platform.platform(), "torch": str(torch.__version__),
        "cuda": torch.version.cuda, "cudnn": torch.backends.cudnn.version(), "gpu": torch.cuda.get_device_name(native.device),
        "native_archive_pins_from_manifest": json.loads(source_manifest.read_text(encoding="utf-8")),
        "model_pin_from_manifest": json.loads(model_manifest.read_text(encoding="utf-8"))["cosyvoice_revision"],
        "documented_patch_series": patches, "native_source_snapshot": snapshots,
        "tts_model": str(config.TTS["model_dir"]), "fp16": native.fp16, "trt": False, "vllm": False,
        "stream": True, "text_frontend": False, "sample_rate": model.sample_rate, "samples_per_mel_frame": hift.samples_per_frame,
        "eval_mode": {"llm": not llm.training, "flow": not native.flow.training, "hift": not hift.training},
        "prompt_text": tts.PROMPT_TEXT, "prompt_text_ids": speaker["prompt_text"].flatten().tolist(),
        "prompt_speech_ids": speaker["llm_prompt_speech_token"].flatten().tolist(),
        "prompt_flow_len": speaker["flow_prompt_speech_token"].shape[1],
        "hop": [native.token_hop_len, native.token_max_hop_len, native.stream_scale_factor],
        "flow_lookahead_speech_tokens": native.flow.pre_lookahead_len, "hift_context_mel_frames": hift.stream_context_frames,
        "speech_vocab": llm.speech_token_size, "eos_id": llm.eos_token, "fill_id": llm.fill_token,
        "mix_text_speech_ratio": llm.mix_ratio, "native_silent_ids": list(native.silent_tokens),
        "sampler": {"name": llm.sampling.func.__name__, "settings": llm.sampling.keywords}, "noise": {
            "fixed_same_object_across_cases": True,
            "construction_seeds": "cosyvoice3.yaml seeds 1986; native CausalConditionalCFM calls set_all_random_seed(0) during construction. See saved config.",
            "initial_phase": buffer_id(source.l_sin_gen.rand_ini),
            "source_noise": buffer_id(source.l_sin_gen.sine_waves),
            "source_uv": buffer_id(source.uv), "flow_noise": buffer_id(native.flow.decoder.rand_noise),
        },
    })
    (args.output / "cosyvoice3.yaml").write_bytes((config.TTS["model_dir"] / "cosyvoice3.yaml").read_bytes())
    for seed in args.seeds:
        base = args.output / str(seed)
        base.mkdir()
        if archived_prompt is not None:
            arguments = ((part for part in [fixture]), (part for part in [blank_plan["normalized_text"]]))
        elif blank_ab:
            arguments = ((part for part in cuts), (part for part in blank_plan["normalized_delta_parts"]),
                         (part for part in [fixture]), (part for part in [blank_plan["normalized_text"]]))
        else:
            arguments = ((part for part in cuts), (part for part in [fixture]), fixture)
        for variant, argument in zip(variants, arguments, strict=True):
            dest = base / variant
            dest.mkdir()
            set_all_random_seed(seed)
            print(f"START seed={seed} variant={variant}", flush=True)
            Capture(model, time.perf_counter()).generate(argument, variant, dest)
            print(f"FINISH seed={seed} variant={variant}", flush=True)
        if not blank_ab:
            for variant in variants:
                replay_hift(model, base / variant)
        records = {variant: json.loads((base / variant / "trace.json").read_text(encoding="utf-8")) for variant in variants}
        comparisons = {
            f"{a}_vs_{b}": {
                field: compare_variant(records[a], records[b], field)
                for field in ("text_ids", "raw_decoder_ids_with_controls", "raw_speech_tokens", "accepted_speech_tokens")
            }
            for a, b in pairs
        }
        if blank_ab:
            for a, b in pairs:
                pair = comparisons[f"{a}_vs_{b}"]
                common = pair["raw_speech_tokens"]["common_prefix"]
                pair["first_divergent_speech_yield_events"] = [
                    records[variant]["raw_speech_yield_events"][common:common + 1] for variant in (a, b)
                ]
        write_json(base / "entry_comparison.json", comparisons)


if __name__ == "__main__":
    main()
