#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$ROOT"
python3 -m venv --system-site-packages .venv_voice
printf '%s\n' "$ROOT/.venv_gpu/lib/python3.12/site-packages" > .venv_voice/lib/python3.12/site-packages/outdoor_gpu.pth
dpkg-deb -x downloads/voice/libportaudio2_19.6.0-1.2build3_arm64.deb .venv_voice/native
ln -sfn libportaudio.so.2 .venv_voice/native/usr/lib/aarch64-linux-gnu/libportaudio.so
source application/scripts/gpu_env.sh
.venv_voice/bin/python -m pip install --no-index --find-links downloads/voice/wheels Cython wheel
.venv_voice/bin/python -m pip install --no-index --find-links downloads/voice/wheels --no-build-isolation -r application/voice/requirements.txt
.venv_voice/bin/python -m pip freeze --local > application/voice/requirements.lock.txt
