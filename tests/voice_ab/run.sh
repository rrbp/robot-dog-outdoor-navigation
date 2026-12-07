#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$ROOT"
source application/scripts/gpu_env.sh
export LD_LIBRARY_PATH="$ROOT/.venv_voice/native/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH"
export PYTHONPATH="$ROOT/navigation_agent/src/dog_nav_agent:$ROOT${PYTHONPATH:+:$PYTHONPATH}"
SCRIPT=$1
shift
exec "$ROOT/.venv_voice/bin/python" -u "tests/voice_ab/$SCRIPT" "$@"
