"""Decode archived accepted speech IDs with paired acoustic paths, without running the LM."""

import argparse
import json
import logging
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
import soundfile as sf
import torch

from application.voice import config
from probe_b import metrics, render_full_flow
from synthesize_ab import buffer_id, compare_pcm, write_json


def load_acoustics(settings, fp16, with_speech_lm=False):
    source = settings["source_dir"]
    weights = settings["model_dir"]
    sys.path[:0] = [str(source), str(source / "third_party" / "Matcha-TTS")]
    from hyperpyyaml import load_hyperpyyaml
    from cosyvoice.cli.model import CosyVoice3Model

    overrides = {"hifigan": None}
    if with_speech_lm:
        overrides["qwen_pretrain_path"] = str(weights / "CosyVoice-BlankEN")
    else:
        # The fixed-token experiment needs no speech LM or training GAN.
        overrides["llm"] = None
    with (weights / "cosyvoice3.yaml").open(encoding="utf-8") as stream:
        configs = load_hyperpyyaml(stream, overrides=overrides)
    native = CosyVoice3Model(llm=configs["llm"], flow=configs["flow"], hift=configs["hift"], fp16=fp16)
    if with_speech_lm:
        native.llm.load_state_dict(torch.load(weights / "llm.pt", map_location="cpu", weights_only=True))
        native.llm.to(native.device).eval()
    native.flow.load_state_dict(torch.load(weights / "flow.pt", map_location="cpu", weights_only=True))
    native.flow.to(native.device).eval()
    native.hift.load_state_dict({
        key.replace("generator.", ""): tensor
        for key, tensor in torch.load(weights / "hift.pt", map_location="cpu", weights_only=True).items()
    })
    native.hift.to(native.device).eval()
    return native, configs["sample_rate"]


def read_turn(turn):
    rows = [json.loads(line) for line in (turn / "native.jsonl").read_text(encoding="utf-8").splitlines()]
    receipt = json.loads((turn / "native_summary.json").read_text(encoding="utf-8"))
    worker, = [row for row in rows if row["kind"] == "speech_worker_exited"]
    accepted = [row for row in rows if row["kind"] == "speech_accepted"]
    raw = [row["token"] for row in rows if row["kind"] == "speech_raw_yield"]
    eos, = [row for row in rows if row["kind"] == "speech_sample" and row["eos"]]
    starts = [row for row in rows if row["kind"] == "acoustic_started"]
    chunks = [row for row in rows if row["kind"] == "native_pcm_yield"]
    tokens = [row["token"] for row in accepted]
    accepted_indices = [row["raw_index"] for row in accepted]
    kept = set(accepted_indices)
    rejected = [{"raw_index": i, "token": token} for i, token in enumerate(raw) if i not in kept]
    assert receipt["status"] == "complete" and not worker["cancel_set"]
    assert len(tokens) == worker["accepted_count"] and len(raw) == worker["raw_yield_count"]
    assert accepted_indices == sorted(kept) and tokens == [raw[i] for i in accepted_indices]
    assert not eos["ignore_eos"] and eos["text_tokens_pulled"] == worker["text_tokens_pulled"]
    assert len(starts) == len(chunks) == receipt["wave_chunks"]
    assert [row["finalize"] for row in starts] == [False] * (len(chunks) - 1) + [True]
    assert starts[-1]["input_tokens"] == len(tokens)

    blocks, sample_offset = [], 0
    for index, (start, chunk) in enumerate(zip(starts, chunks, strict=True)):
        assert index == start["block_index"] == chunk["block_index"] == chunk["chunk_index"]
        assert sample_offset == chunk["sample_offset"]
        blocks.append({key: start[key] for key in ("block_index", "token_offset", "input_tokens", "finalize")}
                      | {key: chunk[key] for key in ("samples", "sample_offset")})
        sample_offset += chunk["samples"]
    assert sample_offset == receipt["wave_samples"]
    return tokens, blocks, {
        "raw_token_count": len(raw),
        "accepted_token_count": len(tokens),
        "filtered_token_positions": rejected,
        "text_tokens_pulled": worker["text_tokens_pulled"],
        "archived_eos_id": eos["token"],
        "archived_samples": sample_offset,
    }


@torch.inference_mode()
def render_stream(native, speaker, tokens, blocks):
    hift = native.hift
    inference_stream = hift.inference_stream
    uuid = "offline_saved_acoustics"
    mel_parts, wav_parts, actual_blocks = [], [], []
    # Record the exact post-offset mel handed to the production HiFT.
    def capture(speech_feat, cache, finalize=False):
        mel_parts.append(speech_feat)
        return inference_stream(speech_feat=speech_feat, cache=cache, finalize=finalize)

    native.hift_cache_dict[uuid] = None
    mel_offset = 0
    with patch.object(hift, "inference_stream", capture):
        for block in blocks:
            finalize = block["finalize"]
            assert mel_offset == block["token_offset"] * native.flow.token_mel_ratio
            chunk = native.token2wav(
                token=tokens[:, :block["input_tokens"]],
                prompt_token=speaker["flow_prompt_speech_token"],
                prompt_feat=speaker["prompt_speech_feat"],
                embedding=speaker["flow_embedding"],
                token_offset=block["token_offset"],
                uuid=uuid,
                stream=not finalize,
                finalize=finalize,
            )
            n_frames = mel_parts[-1].shape[-1]
            mel_offset += n_frames
            assert chunk.shape[-1] == block["samples"]
            assert native.hift_cache_dict[uuid]["speech_offset"] == block["sample_offset"] + block["samples"]
            wav_parts.append(chunk[0].float().cpu().numpy())
            actual_blocks.append(block | {"streaming_flow": not finalize, "new_mel_frames": n_frames})
    del native.hift_cache_dict[uuid]
    return torch.cat(mel_parts, dim=-1), np.concatenate(wav_parts), actual_blocks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--turns", type=int, nargs="+", default=[3, 8])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(level=logging.INFO)
    session = json.loads((args.session / "session.json").read_text(encoding="utf-8"))
    speaker = torch.load(args.session / "speaker.pt", weights_only=True, map_location="cpu")
    assert speaker["flow_prompt_speech_token"][0].tolist() == session["flow_prompt_speech_ids"]
    native, sample_rate = load_acoustics(config.TTS, session["fp16"])
    assert sample_rate == session["sample_rate"]
    source = native.hift.m_source
    noise = {
        "flow_noise": native.flow.decoder.rand_noise,
        "initial_phase": source.l_sin_gen.rand_ini,
        "harmonic_noise": source.l_sin_gen.sine_waves,
        "source_noise": source.uv,
    }
    results = {}
    for turn_id in args.turns:
        name = f"turn_{turn_id:04d}"
        target = args.output / name
        target.mkdir()
        turn = args.session / name
        accepted, blocks, receipt = read_turn(turn)
        tokens = torch.tensor([accepted], dtype=torch.int32)
        samples = len(accepted) * native.flow.token_mel_ratio * native.hift.samples_per_frame
        assert receipt["archived_eos_id"] == session["eos_id"] and samples == receipt["archived_samples"]
        print(f"{name}: {len(accepted)} saved accepted tokens, {len(blocks)} acoustic blocks", flush=True)
        stream_mel, stream_pcm, actual_blocks = render_stream(native, speaker, tokens, blocks)
        full_mel, full_speech = render_full_flow(native, speaker, accepted)
        with torch.inference_mode(), torch.autocast("cuda", enabled=native.fp16):
            same_mel_speech, _ = native.hift.inference(stream_mel, finalize=True)
        full_pcm = full_speech[0].float().cpu().numpy()
        same_mel_pcm = same_mel_speech[0].float().cpu().numpy()
        original_pcm, original_rate = sf.read(turn / "synthesized.wav", dtype="float32")
        assert original_rate == sample_rate
        assert len(stream_pcm) == len(full_pcm) == len(same_mel_pcm) == len(original_pcm) == samples
        for label, pcm in (
            ("stream_flow_incremental_hift", stream_pcm),
            ("full_flow_full_hift", full_pcm),
            ("stream_flow_full_hift", same_mel_pcm),
        ):
            sf.write(target / f"{label}.wav", pcm, sample_rate, subtype="FLOAT")
        torch.save({"stream_flow": stream_mel.cpu(), "full_flow": full_mel.cpu()}, target / "mel.pt")
        results[name] = receipt | {
            "accepted_speech_ids": accepted,
            "blocks": actual_blocks,
            "replay_stream_vs_archived": compare_pcm(stream_pcm, original_pcm, sample_rate),
            "same_mel_full_vs_incremental_hift": compare_pcm(same_mel_pcm, stream_pcm, sample_rate),
            "full_mel_vs_stream_mel": metrics(full_mel, stream_mel),
            "full_flow_vs_stream_full_hift": compare_pcm(full_pcm, same_mel_pcm, sample_rate),
        }
        write_json(target / "replay.json", results[name])
        print(f"{name}: wrote three paired waveforms ({samples} samples each)", flush=True)
    write_json(args.output / "summary.json", {
        "session": str(args.session),
        "sample_rate": sample_rate,
        "fp16": native.fp16,
        "torch": str(torch.__version__),
        "cuda": torch.version.cuda,
        "gpu": torch.cuda.get_device_name(native.device),
        "shared_noise_tables": {key: buffer_id(tensor) for key, tensor in noise.items()},
        "scope": "No Qwen, LM forward, speech resampling, or prompt re-extraction. Native CPU-initialized acoustic "
                 "noise tables are shared across all arms. Original browser noise tables were not archived.",
        "results": results,
    })


if __name__ == "__main__":
    main()
