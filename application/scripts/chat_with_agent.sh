#!/usr/bin/env bash
set -eo pipefail
ROOT=/home/zhaolab/outdoor_navigation
source "$ROOT/application/scripts/field_env.sh"
exec "$ROOT/.venv_cli/bin/python" "$ROOT/application/scripts/field_chat.py"
