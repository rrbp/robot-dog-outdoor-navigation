#!/usr/bin/env bash
# No network access: all ARM64 wheels were cached on Windows and uploaded first.
set -e
cd /home/zhaolab/outdoor_navigation
python3 -m venv --system-site-packages .venv_gpu
.venv_gpu/bin/python -m pip install --no-index --find-links .downloads/wheels -r application/requirements_gpu.txt
.venv_gpu/bin/python -m pip freeze > logs/python_gpu_freeze.txt
