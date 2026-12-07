"""Measure raw mic near/echo ratio across XVF3800 PCM,0 playback levels."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import wave

import numpy as np
import sounddevice as sd

from calibrate_io import FS, HOST, ROOT, metrics, pcm_wav, route


LAB = Path(__file__).resolve().parent
KEYS = ("VERSION", "AUDIO_MGR_OP_L", "AUDIO_MGR_OP_R", "AUDIO_MGR_MIC_GAIN",
        "AUDIO_MGR_REF_GAIN", "AUDIO_MGR_SYS_DELAY", "AEC_HPFONOFF", "AEC_FAR_EXTGAIN",
        "AEC_ASROUTONOFF", "PP_ECHOONOFF", "PP_DTSENSITIVE", "PP_LIMITONOFF",
        "PP_LIMITPLIMIT")


def mixer(command, control, *value):
    return subprocess.check_output(["amixer", "-c", "Array", command, control, *value], text=True)


def stereo_levels(readback):
    left, right = re.findall(r"Front (?:Left|Right): Playback (\d+) \[\d+%\] \[([-.\d]+)dB\]", readback)
    return [int(left[0]), int(right[0])], [float(left[1]), float(right[1])]


def measure(folder):
    plan = json.loads((folder / "plan.json").read_text(encoding="utf-8"))
    with wave.open(str(folder / "capture_original_stereo.wav"), "rb") as source:
        raw = np.frombuffer(source.readframes(source.getnframes()), dtype="<i2").reshape(-1, 2)
    # Ignore stream/Windows playback launch transients and post-playback decay.
    windows = {"baseline_quiet": (0.5, 2.5)}
    windows.update(dict.fromkeys(("quiet_gap_1", "quiet_gap_2", "recovery_quiet"), (0.5, 2.5)))
    windows.update(dict.fromkeys(("near_only", "far_only", "double_talk"), (1.0, 13.0)))
    result = {}
    for phase in plan["phases"]:
        name = phase["name"]
        if name not in windows:
            continue
        a, b = windows[name]
        start = round(FS * (phase["start_s"] + a))
        end = round(FS * (phase["start_s"] + b))
        result[name] = dict(window_s=[a, b], **metrics(raw[start:end]))
        if name in ("near_only", "far_only", "double_talk"):
            pcm_wav(folder / f"{name}_processed.wav", raw[start:end, :1])
    # Channel 0 is the processed output. Channel 1 is raw mic 0, before MIC_GAIN.
    near = result["near_only"]["rms_dbfs"][1]
    echo = result["far_only"]["rms_dbfs"][1]
    quiet = result["baseline_quiet"]["rms_dbfs"][1]
    return dict(near_dbfs=near, echo_dbfs=echo, quiet_dbfs=quiet, ner_db=near - echo,
                measurements=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stamp")
    parser.add_argument("--levels", type=int, nargs="+", help="Fixed PCM,0 dB levels in trial order")
    parser.add_argument("--ner-only", action="store_true")
    args = parser.parse_args()
    assert not args.ner_only or args.levels, "--ner-only requires explicit --levels"
    password = sys.stdin.readline()

    def xvf(key, *values):
        result = subprocess.check_output(["sudo", "-S", "-p", "", "./xvf_host", key, *map(str, values)],
                                         cwd=HOST, input=password, text=True)
        if not values:
            return next(line.split(None, 1)[1] for line in result.splitlines() if line.startswith(key + " "))

    base = ROOT / "runs/xvf3800_tuning"
    levels = sorted(set(args.levels or [-6]), reverse=True)
    group = "00-PLAYBACK_NER-" + "_".join(str(level).replace("-", "minus") for level in levels) + "dB"
    summary = base / group / args.stamp
    summary.mkdir(parents=True)
    device, = (i for i, d in enumerate(sd.query_devices())
               if d["name"].startswith("reSpeaker XVF3800 4-Mic Array: USB Audio")
               and d["max_input_channels"] >= 2 and d["max_output_channels"] >= 2)
    for direction in ("c", "p"):
        state = Path(f"/proc/asound/Array/pcm0{direction}/sub0/status").read_text()
        assert state.strip() == "closed", state
    params = {key: xvf(key) for key in KEYS}
    pcm0 = mixer("sget", "PCM,0")
    pcm1 = mixer("sget", "PCM,1")
    start_raw, start_db = stereo_levels(pcm0)
    (summary / "before.json").write_text(json.dumps(dict(xvf=params, pcm0=pcm0, pcm1=pcm1), indent=2))
    route_r = route(params["AUDIO_MGR_OP_R"])
    offset = 0
    readings = []
    reason = "test range exhausted"
    try:
        xvf("AUDIO_MGR_OP_R", 1, 0)
        params["AUDIO_MGR_OP_R"] = xvf("AUDIO_MGR_OP_R")
        assert route(params["AUDIO_MGR_OP_R"]) == (1, 0)
        for trial, requested in enumerate(args.levels or [None] * 8, 1):
            if requested is not None or readings:
                level = ([raw + offset for raw in start_raw] if requested is None else
                         [round(raw + requested - db) for raw, db in zip(start_raw, start_db)])
                setting = ",".join(map(str, level))
                mixer("sset", "PCM,0", setting)
            actual_mixer = mixer("sget", "PCM,0")
            _, actual_db = stereo_levels(actual_mixer)
            folder = base / f"00-PCM0-{actual_db[0]:g}dB_{actual_db[1]:g}dB" / args.stamp
            if args.levels:
                folder /= f"trial_{trial:02}"
            folder.mkdir(parents=True)
            snapshot = folder / "settings.txt"
            snapshot.write_text("\n".join(f"{k} {v}" for k, v in params.items()) +
                                "\n" + actual_mixer + pcm1, encoding="utf-8")
            print(f"Trial {trial}: PCM,0 {actual_db} dB.", flush=True)
            command = [sys.executable, str(LAB / "record_ab.py"), "--execute",
                       "--playback", str(LAB / "far_speech.wav"), "--output", str(folder / "capture"),
                       "--params", str(snapshot), "--device", str(device)]
            command += ["--ner-only"] if args.ner_only else ["--warmup-seconds", "14.5"]
            readbacks = {"before_stream": [actual_mixer, mixer("sget", "PCM,1")]}
            with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as recording:
                for line in recording.stdout:
                    print(line, end="", flush=True)
                    if line.startswith("stream"):
                        phase = line.split("] ", 1)[1].split(": ", 1)[0]
                        if args.ner_only and phase == "baseline_quiet":
                            readbacks["opened_before_level"] = [mixer("sget", "PCM,0"), mixer("sget", "PCM,1")]
                            # Set the trial volume after USB opens, with playback still silent.
                            readbacks["opened_set_level"] = [mixer("sset", "PCM,0", setting), mixer("sget", "PCM,1")]
                        if phase in ("warmup_far_only", "far_only", "double_talk") and "prepare" not in line:
                            readbacks[phase] = [mixer("sget", "PCM,0"), mixer("sget", "PCM,1")]
                code = recording.wait()
            readbacks["after_stream"] = [mixer("sget", "PCM,0"), mixer("sget", "PCM,1")]
            (folder / "mixer_readbacks.json").write_text(json.dumps(readbacks, indent=2))
            if code:
                raise subprocess.CalledProcessError(code, command)
            row = dict(path=str(folder), trial=trial, requested_db=requested, pcm0_db=actual_db, offset=offset,
                       stream_pcm0_db={name: stereo_levels(controls[0])[1] for name, controls in readbacks.items()},
                       **measure(folder / "capture"))
            readings.append(row)
            (folder / "measurements.json").write_text(json.dumps(row, indent=2))
            print("NER_RESULT " + json.dumps({k: v for k, v in row.items() if k != "measurements"}), flush=True)

            if args.levels:
                continue
            if row["near_dbfs"] - row["quiet_dbfs"] < 3:
                reason = "near-only signal is within 3 dB of quiet; NER is not resolved"
                break
            if row["echo_dbfs"] - row["quiet_dbfs"] < 3:
                reason = "far-only signal is within 3 dB of quiet; NER is not resolved"
                break
            if abs(row["ner_db"] + 6) < 1.5 or (offset == 0 and row["ner_db"] > -6):
                reason = "target reached"
                break
            # Coarse attenuation at first, finer correction near the target.
            delta = round(np.clip(-6.0 - row["ner_db"], -6, 6))
            offset = min(0, offset - delta)
            if min(start_raw) + offset < 0 or offset in {r["offset"] for r in readings}:
                reason = "no untested attenuation step toward the target"
                break
        if args.levels:
            reason = "fixed trials completed"
    finally:
        xvf("AUDIO_MGR_OP_R", *route_r)
        mixer("sset", "PCM,0", ",".join(map(str, start_raw)))
        restored = dict(right=xvf("AUDIO_MGR_OP_R"), pcm0=mixer("sget", "PCM,0"),
                        pcm1=mixer("sget", "PCM,1"))
        (summary / "restored.json").write_text(json.dumps(restored, indent=2))
        (summary / "results.json").write_text(json.dumps(
            dict(reason=reason, start_db=start_db, readings=readings), indent=2))
        print("NER_SUMMARY " + str(summary), flush=True)


if __name__ == "__main__":
    main()
