#!/bin/bash
# Start the local LLM server (vLLM in Docker) for agent_core. Listens on 127.0.0.1:8000 only.
# Usage: scripts/serve_vllm.sh <model dir under ~/models> [extra vllm args...]
#   scripts/serve_vllm.sh Qwen3.5-4B
#   scripts/serve_vllm.sh Qwen3-30B-A3B-Instruct-2507-FP8
# Stop: docker rm -f dognav-vllm      Logs: docker logs -f dognav-vllm
# Env: GPU_UTIL (fraction of the 59 GiB unified memory vLLM may take; default per model)
set -e
MODEL=${1:?model dir name under ~/models}; shift
IMAGE=ghcr.io/nvidia-ai-iot/vllm:latest-jetson-thor
ENVS=""
case "$MODEL" in
  Qwen3.5-*)   # XML tool calls (<function=...>), has a thinking mode; skip the vision encoder
    ARGS="--tool-call-parser qwen3_coder --reasoning-parser qwen3 --language-model-only --enable-prefix-caching --mamba-cache-mode align"
    UTIL=${GPU_UTIL:-0.30} ;;
  Qwen3-*)     # Qwen3 2507 Instruct: JSON tool calls inside <tool_call>, no thinking
    ARGS="--tool-call-parser hermes"
    UTIL=${GPU_UTIL:-0.60}   # 29.5 GiB weights + ~4 GiB KV cache (0.55 is too little for 16k context); leaves room for ROS 2 / Nav2
    # block-FP8 checkpoints: vLLM 0.19 picks a CUTLASS kernel that only runs on sm100 and crashes
    # on Thor (sm110, "This kernel only supports sm100f"); force the Marlin FP8 path instead
    case "$MODEL" in *FP8*) ENVS="-e VLLM_TEST_FORCE_FP8_MARLIN=1" ;; esac ;;
  *) echo "unknown model family: $MODEL (add a case here)"; exit 1 ;;
esac
docker rm -f dognav-vllm >/dev/null 2>&1 || true
# FOREGROUND=1 (dognav-llm.service): stay attached so systemd sees the server; otherwise run detached
if [ "${FOREGROUND:-0}" = 1 ]; then MODE="--rm"; else MODE="-d"; fi
docker run $MODE --name dognav-vllm --runtime nvidia --network host --ipc host $ENVS \
  -v "$HOME/models:/models:ro" -v "$HOME/.cache/dognav-vllm:/root/.cache" \
  "$IMAGE" \
  vllm serve "/models/$MODEL" --served-model-name "$MODEL" \
    --host 127.0.0.1 --port 8000 \
    --enable-auto-tool-choice $ARGS \
    --max-model-len 16384 --gpu-memory-utilization "$UTIL" "$@"
if [ "$MODE" = "-d" ]; then echo "started dognav-vllm ($MODEL); wait for: curl -s 127.0.0.1:8000/v1/models"; fi
