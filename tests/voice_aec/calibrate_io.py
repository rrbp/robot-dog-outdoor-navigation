"""XMOS input-tap measurements. Run on Thor after sudo -v."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
import wave

import numpy as np
from scipy.signal import correlate, correlation_lags
import sounddevice as sd

ROOT = Path(__file__).resolve().parents[2]
FS = 16000
HOST = ROOT / "downloads/voice/xvf3800_host"
RUNS = ROOT / "runs/voice_aec"


def xvf(key, *args):
    r = subprocess.run(["sudo", "-n", "./xvf_host", key, *map(str, args)],
                       cwd=HOST, check=True, text=True, stdout=subprocess.PIPE)
    return next(line.split(None, 1)[1].strip() for line in r.stdout.splitlines()
                if line.startswith(key + " ")) if not args else None


def route(value):
    return tuple(map(int, re.sub(r"\w+\[(\d+)\]", r"\1", value).split()))


def pcm_wav(path, x):
    with wave.open(str(path), "wb") as w:
        w.setparams((x.shape[1], 2, FS, len(x), "NONE", "not compressed"))
        w.writeframes(x.astype("<i2").tobytes())


def metrics(x):
    norm = x.astype(float) / 32768.0
    eps = 1e-12
    return dict(peak_dbfs=(20*np.log10(np.maximum(eps, np.max(abs(norm), axis=0)))).tolist(),
                rms_dbfs=(20*np.log10(np.maximum(eps, np.sqrt(np.mean(norm**2, axis=0))))).tolist(),
                rail=np.count_nonzero((x == 32767) | (x == -32768), axis=0).tolist())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--gains", nargs=2, metavar=("MIC", "REF"),
                   help="Temporary gain pair; restore both after the same tap measurements")
    args = p.parse_args()
    RUNS.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="IO_", dir=RUNS))
    initial = {key: xvf(key) for key in ("AUDIO_MGR_OP_L","AUDIO_MGR_OP_R",
               "AUDIO_MGR_MIC_GAIN","AUDIO_MGR_REF_GAIN","AUDIO_MGR_SYS_DELAY","AEC_AECCONVERGED")}
    print(out, initial, flush=True)
    rng = np.random.default_rng(6201)
    noise = np.clip(rng.normal(0, 0.027, 4*FS), -.09, .09)
    with wave.open(str(ROOT/"tests/voice_aec/far_speech.wav"),"rb") as w:
        speech = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(float)/32768
    data = np.concatenate([np.zeros(FS), noise, np.zeros(FS//2), speech, np.zeros(FS//2)])
    play = np.repeat(np.rint(data*32767).astype(np.int16)[:,None],2,axis=1)
    pcm_wav(out/"submitted.wav", play)
    report = {"before": initial, "results": []}
    try:
        if args.gains:
            xvf("AUDIO_MGR_REF_GAIN", args.gains[1])
            xvf("AUDIO_MGR_MIC_GAIN", args.gains[0])
        report["measured_gains"] = {key: xvf(key) for key in ("AUDIO_MGR_MIC_GAIN", "AUDIO_MGR_REF_GAIN")}
        print(report["measured_gains"], flush=True)
        setups = [("ref", (4,0), (12,0)), *((f"mic{i}", (3,i), (5,0)) for i in range(4))]
        for label, left, right in setups:
            xvf("AUDIO_MGR_OP_L", *left)
            xvf("AUDIO_MGR_OP_R", *right)
            assert route(xvf("AUDIO_MGR_OP_L")) == left
            assert route(xvf("AUDIO_MGR_OP_R")) == right
            length = len(play) if label == "ref" else 6*FS
            pcm = sd.playrec(play[:length], samplerate=FS, channels=2, dtype="int16",
                             device="reSpeaker", blocking=True)
            status = sd.get_status()
            pcm_wav(out/(label+".wav"),pcm)
            x = pcm[round(1.5*FS):round(4.8*FS)].astype(float)
            x -= np.mean(x, axis=0)
            c = correlate(x[:,0],x[:,1],method="fft")
            lags = correlation_lags(len(x),len(x))
            keep = np.abs(lags) <= 320
            j = np.argmax(np.abs(c[keep]))
            item = dict(name=label,left=left,right=right, portaudio=str(status),
                        noise=metrics(pcm[round(1.5*FS):round(4.8*FS)]),
                        left_lag_samples=int(lags[keep][j]),
                        signed_corr=float(c[keep][j]/np.linalg.norm(x[:,0])/np.linalg.norm(x[:,1])))
            if label == "ref":
                item["speech"] = metrics(pcm[round(5.7*FS):round(20*FS)])
            report["results"].append(item)
            print(json.dumps(item), flush=True)
            assert not status, status
    finally:
        if args.gains:
            xvf("AUDIO_MGR_REF_GAIN", initial["AUDIO_MGR_REF_GAIN"])
            xvf("AUDIO_MGR_MIC_GAIN", initial["AUDIO_MGR_MIC_GAIN"])
        xvf("AUDIO_MGR_OP_L", *route(initial["AUDIO_MGR_OP_L"]))
        xvf("AUDIO_MGR_OP_R", *route(initial["AUDIO_MGR_OP_R"]))
        report["restored"] = {k: xvf(k) for k in initial}
        (out/"report.json").write_text(json.dumps(report,indent=2)+"\n")
    for key in ("AUDIO_MGR_OP_L","AUDIO_MGR_OP_R","AUDIO_MGR_MIC_GAIN","AUDIO_MGR_REF_GAIN"):
        assert report["restored"][key] == initial[key]


if __name__ == "__main__":
    main()
