"""The calibrated XVF3800 profile used by board voice sessions."""

import logging
from pathlib import Path
from subprocess import check_output

HOST = Path(__file__).resolve().parents[2] / "downloads/voice/xvf3800_host/xvf_host"
DSP = {"AUDIO_MGR_REF_GAIN": 8, "AUDIO_MGR_MIC_GAIN": 90, "AUDIO_MGR_SYS_DELAY": 30, "PP_ECHOONOFF": 0}
INITIAL_AGC_GAIN = 8.5
PLAYBACK_DB = -17
LOG = logging.getLogger(__name__)


def apply_dsp():
    for key, value in DSP.items():
        check_output([HOST, key, str(value)], cwd=HOST.parent, text=True)
        readback = check_output([HOST, key], cwd=HOST.parent, text=True)
        actual = next(line.split()[1] for line in readback.splitlines() if line.startswith(key + " "))
        if float(actual) != value:
            raise RuntimeError(f"XVF3800 {key}: expected {value}, got {actual}")
    # AGC will update this value as audio arrives; seed it only once per session.
    check_output([HOST, "PP_AGCGAIN", str(INITIAL_AGC_GAIN)], cwd=HOST.parent, text=True)
    LOG.info("XVF3800 DSP profile %s, initial AGC gain %.1f", DSP, INITIAL_AGC_GAIN)


def apply_playback_level():
    level = f"{PLAYBACK_DB}dB"
    readback = check_output(["amixer", "-c", "Array", "--", "sset", "PCM,0", f"{level},{level}"], text=True)
    if readback.count(f"[{PLAYBACK_DB:.2f}dB]") != 2:
        raise RuntimeError(f"XVF3800 PCM,0 did not set {level} on both channels:\n{readback}")
    LOG.info("XVF3800 PCM,0: %d dB on both channels", PLAYBACK_DB)
