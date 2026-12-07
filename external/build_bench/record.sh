#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
detached=0
if [[ ${1:-} == --detach ]]; then
  detached=1
  shift
fi
if [[ ${1:-} == --inside-tmux ]]; then
  shift
  if [[ " $* " != *" --camera-only "* && " $* " != *" --no-lidar "* ]]; then sudo -v; fi
  exec .venv/bin/python -u record.py "$@"
fi
if tmux has-session -t build_bench 2>/dev/null; then
  if [[ $(tmux display-message -p -t build_bench '#{pane_dead}') == 1 ]]; then
    tmux kill-session -t build_bench
  else
    echo 'Recorder session already exists. Reattach: tmux attach -t build_bench' >&2
    exit 1
  fi
fi
printf -v command '%q ' "$PWD/record.sh" --inside-tmux "$@"
tmux new-session -d -s build_bench -c "$PWD"
tmux set-option -t build_bench remain-on-exit on
tmux respawn-pane -k -t build_bench "$command"
if [[ $detached == 1 ]]; then
  echo 'Started. View progress: tmux attach -t build_bench'
  exit 0
fi
exec tmux attach-session -t build_bench
