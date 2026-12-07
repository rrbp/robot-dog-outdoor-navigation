"""Nonvisual XVF3800 chapter 4/6/7/8 measurements. Run after sudo -v."""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
import tempfile
import time
import wave

import numpy as np
import sounddevice as sd
from scipy.signal import welch

from calibrate_io import FS, HOST, RUNS, metrics, pcm_wav, route, xvf


DEVICE = "reSpeaker"
LEFT, RIGHT = "AUDIO_MGR_OP_L", "AUDIO_MGR_OP_R"
MIC, REF = "AUDIO_MGR_MIC_GAIN", "AUDIO_MGR_REF_GAIN"
ASR = "AEC_ASROUTONOFF"
CONVERGED = "AEC_AECCONVERGED"
EMPHASIS = "AEC_AECEMPHASISONOFF"
GAIN, MAX_GAIN, AUTO_GAIN = "PP_AGCGAIN", "PP_AGCMAXGAIN", "PP_AGCONOFF"


def dump(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def snapshot(keys):
    return {k: xvf(k) for k in keys}


@contextmanager
def settings(out, keys):
    before = snapshot(keys)
    dump(out / "settings_before.json", before)
    try:
        yield before
    finally:
        sd.stop()
        for key, old in reversed(before.items()):
            args = route(old) if key in (LEFT, RIGHT) else old.split()
            xvf(key, *args)
        after = snapshot(keys)
        dump(out / "settings_after.json", after)
        for key in keys:
            if key != GAIN:  # The adaptive gain resumes changing when AGC is on.
                assert before[key] == after[key], (key, before[key], after[key])


def channels(left, right):
    xvf(LEFT, *left)
    xvf(RIGHT, *right)
    assert route(xvf(LEFT)) == left and route(xvf(RIGHT)) == right


def play_pcm(speech, leading=1, trailing=1):
    mono = np.r_[np.zeros(round(leading * FS), dtype=np.int16), speech,
                 np.zeros(round(trailing * FS), dtype=np.int16)]
    return np.repeat(mono[:, None], 2, axis=1)


def capture(out, label, play, poll=()):
    pcm_wav(out / f"{label}_submitted.wav", play)
    data = sd.playrec(play, samplerate=FS, channels=2, dtype="int16", device=DEVICE)
    trace = []
    started = time.monotonic()
    if poll:
        while (elapsed := time.monotonic() - started) < len(play) / FS:
            trace.append(dict(s=elapsed, **snapshot(poll)))
            time.sleep(0.5)
    status = sd.wait()
    pcm_wav(out / f"{label}.wav", data)
    print(f"Saved {label}: {len(data)/FS:.1f}s; PortAudio: {status}", flush=True)
    assert not status, status
    return data, trace


def power(x):
    y = x.astype(np.float64) / 32768
    return float(np.mean(y ** 2))


def db(x):
    return float(10 * np.log10(max(x, 1e-24)))


def silence(out, speech):
    report = {}
    with settings(out, (LEFT, RIGHT, REF)) as before:
        for label, value in (("original", before[REF]), ("calibrated", "1.5")):
            xvf(REF, value)
            channels((12, 0), (0, 0))
            active = snapshot((REF, "AEC_AECSILENCELEVEL"))
            data, trace = capture(out, label, play_pcm(speech, leading=13),
                                  ("AEC_AECSILENCELEVEL",))
            quiet = data[2 * FS:12 * FS, 0]
            talk = data[13 * FS:(13 * FS + len(speech)), 0]
            report[label] = dict(settings=active, silence_power=power(quiet),
                                 silence_rms_dbfs=db(power(quiet)),
                                 silence_nonzero=int(np.count_nonzero(quiet)),
                                 silence_1s_power=[power(c) for c in np.split(quiet, 10)],
                                 speech_1s_power=[power(talk[i:i + FS])
                                                  for i in range(0, len(talk), FS)],
                                 speech=metrics(talk[:, None]), threshold_trace=trace)
            dump(out / "report.json", report)


def filters(out, speech):
    def export(name):
        with (out / f"export_{name}.log").open("wb") as log:
            subprocess.run(["sudo", "-n", "./xvf_host", "--get-aec-filter",
                            str(out / f"{name}.bin")], cwd=HOST, stdout=log,
                           stderr=subprocess.STDOUT, check=True)

    with settings(out, (LEFT, RIGHT, ASR, REF, MIC)):
        xvf(REF, "1.5")
        xvf(MIC, "10")
        xvf(ASR, 0)
        channels((7, 0), (3, 0))
        before = snapshot((MIC, REF, ASR, CONVERGED, EMPHASIS, "AUDIO_MGR_SYS_DELAY"))
        export("before")
        data, trace = capture(out, "fixed_far", play_pcm(np.tile(speech, 2)), (CONVERGED,))
        after = snapshot((CONVERGED, "AEC_AECPATHCHANGE"))
        export("after")
    rows = []
    for mic in range(4):
        h0 = np.fromfile(out / f"before.bin.f0.m{mic}", dtype="<f4")
        h = np.fromfile(out / f"after.bin.f0.m{mic}", dtype="<f4")
        squared_response = np.abs(np.fft.rfft(h)) ** 2
        rows.append(dict(mic=mic, taps=h.size, peak_sample=int(np.argmax(np.abs(h))),
                         peak_db=db(float(np.max(squared_response))),
                         mean_power_db=db(float(np.mean(squared_response))),
                         energy_after_sample_200_fraction=float(np.sum(h[200:] ** 2) / np.sum(h ** 2)),
                         changed_samples=int(np.count_nonzero(h0 != h))))
    dump(out / "report.json", dict(before=before, after=after, trace=trace, filters=rows,
                                   residual_and_mic0_by_second=[metrics(data[i:i+FS])
                                                               for i in range(0, len(data), FS)]))


def agc(out, cases):
    report = {}
    with settings(out, (GAIN, MAX_GAIN, MIC, REF, RIGHT, LEFT)):
        xvf(REF, "1.5")
        xvf(MIC, "10")
        channels((6, 2), (1, 0))  # Keep a simultaneous raw mic to verify the external source.
        for label, maximum in cases:
            xvf(MAX_GAIN, maximum)
            xvf(GAIN, 1)
            active = snapshot((AUTO_GAIN, GAIN, MAX_GAIN, "PP_AGCDESIREDLEVEL", MIC, REF))
            assert active[AUTO_GAIN] == "1", active
            # Keep the verified duplex USB stream. Capture-only made 2.0.6
            # lose USB control while polling PP_AGCGAIN; the playback is silence.
            silent_play = np.zeros((20 * FS, 2), dtype=np.int16)
            pcm = sd.playrec(silent_play, samplerate=FS, channels=2, dtype="int16", device=DEVICE)
            t0 = time.monotonic()
            trace = []
            try:
                time.sleep(2)
                print(f"NEAR_START {label}", flush=True)
                while (elapsed := time.monotonic() - t0) < 18:
                    trace.append(dict(s=elapsed, gain=float(xvf(GAIN))))
                    time.sleep(0.5)
            finally:
                print(f"NEAR_STOP {label}", flush=True)
            status = sd.wait()
            pcm_wav(out / f"{label}.wav", pcm)
            print(f"Saved {label}; PortAudio: {status}", flush=True)
            assert not status, status
            report[label] = dict(settings=active, gain_trace=trace,
                                 per_second=[metrics(c) for c in np.split(pcm, 20)],
                                 speech=metrics(pcm[3 * FS:17 * FS]),
                                 silence_before=metrics(pcm[:FS]),
                                 silence_after=metrics(pcm[19 * FS:]))
            dump(out / "report.json", report)


def emphasis(out, speech):
    controls = {ASR: 0, "PP_MIN_NS": 1, "PP_MIN_NN": 1, "PP_ECHOONOFF": 0,
                "PP_NLATTENONOFF": 0, AUTO_GAIN: 0, REF: 1.5, MIC: 10}
    report = {}
    with settings(out, (LEFT, RIGHT, *controls, EMPHASIS)):
        for key, value in controls.items():
            xvf(key, value)
        channels((7, 0), (5, 0))    # Simultaneous unmasked core residual and reference.
        xvf(EMPHASIS, 1)
        capture(out, "warmup", play_pcm(np.tile(speech, 2)))
        for repeat, mode in enumerate((1, 0, 0, 1), start=1):
            xvf(EMPHASIS, mode)
            label = f"{repeat}_mode{mode}"
            active = snapshot((*controls, EMPHASIS, CONVERGED))
            data, trace = capture(out, label, play_pcm(speech, leading=3, trailing=3), (CONVERGED,))
            scored = data[4 * FS:15 * FS].astype(np.float64) / 32768
            f, psd = welch(scored, fs=FS, nperseg=1024, axis=0)
            np.savetxt(out / f"{label}_psd.csv", np.column_stack([f, psd]), delimiter=",",
                       header="Hz,residual_psd,reference_psd", comments="")
            bands = {f"{lo}-{hi}": [db(float(v)) for v in np.sum(psd[(f >= lo) & (f < hi)], axis=0) * (f[1]-f[0])]
                     for lo, hi in ((125, 500), (500, 2000), (2000, 4000), (4000, 6500), (6500, 7800))}
            report[label] = dict(settings=active, converged_trace=trace,
                                 residual_ref_by_second=[metrics(data[i:i+FS]) for i in range(0, len(data), FS)],
                                 scored=metrics(data[4 * FS:15 * FS]),
                                 pre=metrics(data[FS:2 * FS]), tail=metrics(data[-FS:]),
                                 bands_residual_reference_dbfs=bands)
            dump(out / "report.json", report)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage", choices=("silence", "filters", "agc", "emphasis"))
    p.add_argument("--agc-weak-max", type=int, help="Optional extra weak-source A/B with this gain cap")
    args = p.parse_args()
    out = Path(tempfile.mkdtemp(prefix=f"CH_{args.stage}_", dir=RUNS))
    print(f"RUN_DIR {out}", flush=True)
    if args.stage == "agc":
        maximum = int(xvf(MAX_GAIN))
        cases = [("normal", maximum), ("weak", maximum)]
        if args.agc_weak_max is not None:
            cases.append(("weak_candidate", args.agc_weak_max))
        agc(out, cases)
    else:
        with wave.open(str(Path(__file__).with_name("far_speech.wav")), "rb") as speech_wav:
            assert (speech_wav.getframerate(), speech_wav.getnchannels(), speech_wav.getsampwidth()) == (FS, 1, 2)
            speech = np.frombuffer(speech_wav.readframes(speech_wav.getnframes()), dtype="<i2")
        {"silence": silence, "filters": filters, "emphasis": emphasis}[args.stage](out, speech)
