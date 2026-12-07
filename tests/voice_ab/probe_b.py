"""Same accepted B tokens through full Flow; same saved B mel through isolated HiFT stages."""

import argparse
import importlib.util
import json
from pathlib import Path

import soundfile as sf
import torch

from application.voice import config, tts
from synthesize_ab import buffer_id, write_json


ORIGINAL_GENERATOR = Path(__file__).resolve().parent / (
    "results/seed17/source_snapshot/third_party/CosyVoice/cosyvoice/hifigan/generator.py"
)


def load_generator_source(path):
    spec = importlib.util.spec_from_file_location("voice_ab_generator_snapshot", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def metrics(first, second):
    assert first.shape == second.shape, (first.shape, second.shape)
    error = first.float() - second.float()
    return {"shape": list(first.shape), "max_abs": error.abs().max().item(),
            "rms": error.square().mean().sqrt().item(), "nonzero": error.count_nonzero().item()}


@torch.inference_mode()
def render_full_flow(native, prompt, accepted_tokens):
    token = torch.tensor([accepted_tokens], device=native.device, dtype=torch.int32)
    length = torch.tensor([token.shape[1]], device=native.device, dtype=torch.int32)
    with torch.cuda.amp.autocast(native.fp16):
        mel, _ = native.flow.inference(
            token=token, token_len=length,
            prompt_token=prompt["flow_prompt_speech_token"].to(native.device),
            prompt_token_len=torch.tensor([prompt["flow_prompt_speech_token"].shape[1]], device=native.device, dtype=torch.int32),
            prompt_feat=prompt["prompt_speech_feat"].to(native.device),
            prompt_feat_len=torch.tensor([prompt["prompt_speech_feat"].shape[1]], device=native.device, dtype=torch.int32),
            embedding=prompt["flow_embedding"].to(native.device),
            streaming=False, finalize=True,
        )
        speech, _ = native.hift.inference(speech_feat=mel, finalize=True)
    return mel, speech


def full_flow(model, trace, output):
    prompt = model.frontend.spk2info[tts.SPEAKER_ID]
    accepted = trace["accepted_speech_tokens"]
    mel, speech = render_full_flow(model.model, prompt, accepted)
    torch.save(mel.cpu(), output / "full_flow_mel.pt")
    sf.write(output / "full_flow_native_hift.wav", speech[0].cpu().float().numpy(), model.sample_rate, subtype="FLOAT")
    summary = {"accepted_speech_tokens": len(accepted), "streaming": False, "finalize": True,
               "mel_shape": list(mel.shape), "mel_dtype": str(mel.dtype), "samples": speech.shape[1],
               "wave": "full_flow_native_hift.wav"}
    print("Full Flow:", summary, flush=True)
    return summary


@torch.inference_mode()
def probe_hift(model, trace, trial):
    native = model.model
    hift = native.hift
    source = hift.m_source
    oscillator = source.l_sin_gen
    # The recorded diagnosis compares the original FP64-carry oscillator.
    old_stream = load_generator_source(ORIGINAL_GENERATOR).SineGen2.forward_stream
    rate = model.sample_rate
    frame_size = hift.samples_per_frame
    f0_lookahead = hift.f0_predictor.condnet[0].causal_padding
    hift.f0_predictor.to(torch.float64)
    phase, previous_f0_end, audio_offset = None, 0, 0
    mel_parts, stable_f0_parts, independent_source_parts, details = [], [], [], []
    for block, stored_mel in zip(trace["blocks"], torch.load(trial / "mel.pt", weights_only=True), strict=True):
        finalize = block["finalize"]
        mel_parts.append(stored_mel.to(native.device))
        mel = torch.cat(mel_parts, dim=-1)
        context_start = mel.shape[-1] - block["hift_window_frames"]
        window = mel[:, :, context_start:]
        with torch.cuda.amp.autocast(native.fp16):
            # F0-only comparison at the absolute time each new frame became stable.
            full_f0 = hift.f0_predictor(mel.to(torch.float64), finalize=finalize).to(mel)
            window_f0 = hift.f0_predictor(window.to(torch.float64), finalize=finalize).to(mel)
            f0_reference = full_f0[:, previous_f0_end:]
            f0_window = window_f0[:, previous_f0_end - context_start:]
            stable_f0_parts.append(f0_reference)
            f0 = hift.f0_upsamp(full_f0[:, None]).transpose(1, 2)
            f0_new = hift.f0_upsamp(f0_reference[:, None]).transpose(1, 2)
            source_offset = previous_f0_end * frame_size

            # Same F0 on both source paths. Compare pre- and post-source linear merge separately.
            full_harmonic_source, _, _ = oscillator(f0)
            next_harmonic_source, phase = old_stream(oscillator, f0_new, phase, source_offset)
            full_source = source.l_tanh(source.l_linear(full_harmonic_source)).transpose(1, 2)
            incremental_source = source.l_tanh(source.l_linear(next_harmonic_source)).transpose(1, 2)
            independent_source_parts.append(incremental_source)

            # Same *native* source on both decode paths to isolate the bounded decode window.
            full_decode_mel = mel if finalize else mel[:, :, :-f0_lookahead]
            window_decode_mel = window if finalize else window[:, :, :-f0_lookahead]
            reference = hift.decode(x=full_decode_mel, s=full_source, finalize=finalize)
            window_decode = hift.decode(x=window_decode_mel, s=full_source[:, :, context_start * frame_size:],
                                        finalize=finalize)
            oscillator_only = hift.decode(x=full_decode_mel, s=torch.cat(independent_source_parts, dim=-1),
                                          finalize=finalize)
        reference = reference[:, audio_offset:]
        window_decode = window_decode[:, audio_offset - context_start * frame_size:]
        oscillator_only = oscillator_only[:, audio_offset:]
        assert reference.shape[-1] == block["samples"]
        width = min(reference.shape[-1], int(rate * 0.04))
        entry = {
            "block": block["index"], "finalize": finalize, "saved_sample_offset": audio_offset,
            "absolute_mel_window_start": context_start, "source_offset": source_offset,
            "f0_hz_new_frames": metrics(f0_window, f0_reference),
            "f0_native_prefix_vs_previously_stable_hz": metrics(torch.cat(stable_f0_parts, dim=-1), full_f0),
            "f0_voicing_different_frames": int(((f0_window > oscillator.voiced_threshold)
                                               != (f0_reference > oscillator.voiced_threshold)).sum().item()),
            "harmonic_source_same_f0": metrics(next_harmonic_source, full_harmonic_source[:, source_offset:]),
            "merged_source_same_f0": metrics(incremental_source, full_source[:, :, source_offset:]),
            "decode_window_same_native_source": metrics(window_decode, reference),
            "decode_window_first_40ms": metrics(window_decode[:, :width], reference[:, :width]),
            "decode_window_last_40ms": metrics(window_decode[:, -width:], reference[:, -width:]),
            "decode_prefix_from_incremental_source_same_f0": metrics(oscillator_only, reference),
            "decode_prefix_from_incremental_source_first_40ms": metrics(oscillator_only[:, :width], reference[:, :width]),
            "decode_prefix_from_incremental_source_last_40ms": metrics(oscillator_only[:, -width:], reference[:, -width:]),
        }
        details.append(entry)
        print("HiFT probe:", block["index"], {key: entry[key]["max_abs"] for key in (
            "f0_hz_new_frames", "harmonic_source_same_f0", "merged_source_same_f0",
            "decode_window_same_native_source", "decode_prefix_from_incremental_source_same_f0")}, flush=True)
        previous_f0_end = full_f0.shape[-1]
        audio_offset += reference.shape[-1]
    return details


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    trace = json.loads((args.trial / "trace.json").read_text(encoding="utf-8"))
    setup = json.loads((args.trial.parent.parent / "setup.json").read_text(encoding="utf-8"))
    model = tts.load(config.TTS)
    native = model.model
    source = native.hift.m_source
    noise = {"initial_phase": buffer_id(source.l_sin_gen.rand_ini), "source_noise": buffer_id(source.l_sin_gen.sine_waves),
             "source_uv": buffer_id(source.uv), "flow_noise": buffer_id(native.flow.decoder.rand_noise)}
    sample_identity = {name: all(noise[name][key] == setup["noise"][name][key]
                                 for key in ("first_four", "last_four", "shape", "dtype", "device")) for name in noise}
    print("Reloaded fixed-noise preview identity (not full tensor compare):", sample_identity, flush=True)
    write_json(args.output / "full_flow.json", {
        "from": str(args.trial), "no_lm_inference": True, "fp16": native.fp16, "fixed_noise_preview_match": sample_identity,
        "full_flow": full_flow(model, trace, args.output),
    })
    write_json(args.output / "hift_probe.json", {"from": str(args.trial), "fp16": native.fp16, "blocks": probe_hift(model, trace, args.trial)})
