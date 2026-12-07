#!/usr/bin/env bash
# Runtime only: ROS/C++ builds use system Python; GPU nodes use .venv_gpu explicitly.
export CUDA_PATH=/home/zhaolab/outdoor_navigation/.venv_gpu/lib/python3.12/site-packages/nvidia/cu13
export LD_LIBRARY_PATH="$CUDA_PATH/lib:${LD_LIBRARY_PATH:-}"
export CUPY_CACHE_DIR=/home/zhaolab/outdoor_navigation/.cache/cupy
export HF_HUB_OFFLINE=1
export TRANSFORMERS_OFFLINE=1
