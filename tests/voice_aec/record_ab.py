"""One manual AEC case: fixed far-end WAV, independent near-end speech, stereo capture.

Default is offline planning only. --execute opens the explicitly selected local audio
device. Prepare/query temporary XVF controls manually with the official xvf_host CLI;
this script never writes firmware controls or accesses a remote machine.
"""

import argparse
import json
import time
import wave
from datetime import datetime, timezone
from pathlib import Path


def schedule(seconds, quiet=3.0, tail=5.0, warmup=0.0, ner_only=False):
    """Seconds are relative to the submitted playback/capture stream start."""
    phases = [
        ("baseline_quiet", quiet, False, False),
        ("far_only", seconds, True, False),
        ("quiet_gap_1", quiet, False, False),
        ("near_only", seconds, False, True),
        ("quiet_gap_2", quiet, False, False),
        ("double_talk", seconds, True, True),
        ("near_only_release", quiet, False, True),
        ("recovery_quiet", tail, False, False),
    ]
    if ner_only:
        phases = phases[:5]
    if warmup:
        phases.insert(0, ("warmup_far_only", warmup, True, False))
    result = []
    start = 0.0
    for name, duration, far, near in phases:
        result.append(dict(name=name, start_s=start, end_s=start + duration,
                           far_end=far, near_end_speak=near))
        start += duration
    return result


def cue_events(phases):
    events = []
    for phase in phases:
        if phase["name"] in ("near_only", "double_talk"):
            for remaining in (3, 2, 1):
                events.append((phase["start_s"] - remaining,
                               f"{phase['name']}: prepare to SPEAK in {remaining}s"))
        action = "SPEAK near-end phrase" if phase["near_end_speak"] else "near-end SILENT"
        if phase["name"] == "near_only_release":
            action = "CONTINUE SPEAKING; far playback has stopped"
        events.append((phase["start_s"], f"{phase['name']}: {action}"))
    return sorted(events, key=lambda event: event[0])


def write_wav(path, pcm, channels):
    with wave.open(str(path), "wb") as stream:
        stream.setnchannels(channels)
        stream.setsampwidth(2)
        stream.setframerate(16000)
        stream.writeframes(pcm)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--playback", type=Path, required=True,
                        help="Fixed 16 kHz mono signed PCM16 WAV; use same file for every case")
    parser.add_argument("--output", type=Path, required=True,
                        help="New case directory (must not already exist for --execute)")
    parser.add_argument("--device", required=True,
                        help="sounddevice device name or integer ID (same duplex device)")
    parser.add_argument("--params", type=Path, required=True,
                        help="Exact xvf_host readback snapshot (plaintext or JSON); copied verbatim")
    parser.add_argument("--execute", action="store_true",
                        help="Explicitly open local microphone/speaker and record this one case")
    parser.add_argument("--warmup-seconds", type=float, default=0.0,
                        help="Optional far-only convergence before scored case; use 30 for A0")
    parser.add_argument("--ner-only", action="store_true", help="Record quiet, far-only and near-only phases")
    args = parser.parse_args()
    params = args.params.read_text(encoding="utf-8")
    with wave.open(str(args.playback), "rb") as source:
        assert (source.getframerate(), source.getnchannels(), source.getsampwidth(),
                source.getcomptype()) == (16000, 1, 2, "NONE"), "Need 16 kHz mono PCM16 WAV"
        count = source.getnframes()
        raw = source.readframes(count)
    assert count > 0, "Playback WAV is empty"
    assert args.warmup_seconds >= 0
    phases = schedule(count / 16000, warmup=args.warmup_seconds, ner_only=args.ner_only)
    plan = dict(playback_source=str(args.playback.resolve()), device=args.device,
                sample_rate=16000, capture_channels=2, sample_format="signed PCM16",
                params_snapshot_source=str(args.params.resolve()),
                params_snapshot_saved="params_snapshot.txt", params_snapshot_text=params, phases=phases,
                warmup_seconds=args.warmup_seconds, scored_start_s=args.warmup_seconds,
                preparation="Raw NER only; no AEC warmup or double-talk." if args.ner_only else
                "Use --warmup-seconds 30 or manually converge AEC first; "
                "keep gain, volume and geometry unchanged. Warmup repeats the fixed reference and is captured.",
                near_end_instruction=("Use the independent near source only in near_only. " if args.ner_only else
                "Speak the same marked phrase ONLY in near_only, double_talk and "
                "near_only_release (continue across the far-end stop); ") +
                "use an independent physical source, never route near-end audio into this USB playback stream.",
                timing_note="Phase cues are host-clock approximations, not acoustic-onset measurements.")
    print(json.dumps(plan, ensure_ascii=False, indent=2), flush=True)
    if not args.execute:
        print("PLAN ONLY: no audio device opened and no output files written. Add --execute to record.")
        return

    import numpy as np
    import sounddevice as sd

    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "plan.json").write_text(json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf-8")
    (args.output / "params_snapshot.txt").write_bytes(args.params.read_bytes())
    # Preserve submitted file byte-for-byte as well as the exact padded duplex reference.
    (args.output / "source_original.wav").write_bytes(args.playback.read_bytes())
    mono = np.frombuffer(raw, dtype="<i2")
    playback = np.zeros((round(phases[-1]["end_s"] * 16000), 2), dtype="int16")
    for phase in phases:
        if phase["far_end"]:
            start = round(phase["start_s"] * 16000)
            frames = round((phase["end_s"] - phase["start_s"]) * 16000)
            playback[start:start + frames, :] = np.resize(mono, frames)[:, None]
    write_wav(args.output / "submitted_playback_stereo.wav", playback.astype("<i2").tobytes(), 2)
    device = int(args.device) if args.device.isdecimal() else args.device
    print("Starting: keep the near-end source silent until SPEAK cue.", flush=True)
    started = time.monotonic()
    timing = dict(started_utc=datetime.now(timezone.utc).isoformat(), cues=[],
                  stream_start_host_monotonic_s=started)
    (args.output / "timing.json").write_text(json.dumps(timing, indent=2), encoding="utf-8")
    # One uninterrupted native duplex stream: both USB playback channels receive
    # the same far-end samples, and both capture channels are retained unchanged.
    capture = sd.playrec(playback, samplerate=16000, channels=2, dtype="int16",
                         device=device, blocking=False)
    for planned, message in cue_events(phases):
        time.sleep(max(0.0, started + planned - time.monotonic()))
        actual = time.monotonic() - started
        print(f"stream {actual:7.3f}s / scored {actual - args.warmup_seconds:+7.3f}s "
              f"[planned {planned:.3f}s] {message}", flush=True)
        timing["cues"].append(dict(message=message, planned_stream_s=planned,
                                   actual_host_s=actual))
    status = sd.wait()
    timing.update(finished_utc=datetime.now(timezone.utc).isoformat(),
                  elapsed_host_s=time.monotonic() - started,
                  portaudio_status=str(status), capture_frames=len(capture))
    write_wav(args.output / "capture_original_stereo.wav", capture.astype("<i2").tobytes(), 2)
    for channel in range(2):
        write_wav(args.output / f"capture_channel{channel}.wav",
                  capture[:, channel].astype("<i2").tobytes(), 1)
    (args.output / "timing.json").write_text(json.dumps(timing, indent=2), encoding="utf-8")
    print(f"Saved {args.output.resolve()}; PortAudio status: {status}", flush=True)
    assert not status, f"Audio overflow/underflow: {status}; retained WAVs are not a clean timing trial"


if __name__ == "__main__":
    main()
