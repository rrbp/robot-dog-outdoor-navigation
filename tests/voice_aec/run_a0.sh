#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
LAB="$ROOT/tests/voice_aec"
HOST="$ROOT/downloads/voice/xvf3800_host"
export LD_LIBRARY_PATH="$ROOT/.venv_voice/native/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
case_group=A0
if [[ "${1:-}" == B ]]; then
    case_group=B
    shift
fi

cd "$HOST"
sudo -v
mkdir -p "$ROOT/runs/voice_aec"
trial=$(mktemp -d "$ROOT/runs/voice_aec/${case_group}_$(date +%Y%m%d_%H%M%S)_XXXX")
echo "本轮目录：$trial"

# Keep the native processed left channel. Save and restore the exact right route.
route_pair() {
    sed -nE 's/^AUDIO_MGR_OP_R .*\[([0-9]+)\] +([0-9]+) *$/\1 \2/p' "$1"
}
sudo -n ./xvf_host AUDIO_MGR_OP_R | tee "$trial/right_before.txt"
read -r right_category right_source < <(route_pair "$trial/right_before.txt")
if [[ "$case_group" == B ]]; then
    sudo -n ./xvf_host PP_ECHOONOFF | tee "$trial/echo_before.txt"
    grep -E '^PP_ECHOONOFF[[:space:]]+1[[:space:]]*$' "$trial/echo_before.txt"
fi

restore_settings() {
    local status=$?
    local failed=0
    trap - EXIT
    if [[ "$case_group" == B ]]; then
        sudo -n ./xvf_host PP_ECHOONOFF 1 &&
            sudo -n ./xvf_host PP_ECHOONOFF | tee "$trial/echo_restored.txt" &&
            grep -qE '^PP_ECHOONOFF[[:space:]]+1[[:space:]]*$' "$trial/echo_restored.txt" ||
            { echo "未能确认 PP_ECHOONOFF 已恢复为 1" >&2; failed=1; }
    fi
    sudo -n ./xvf_host AUDIO_MGR_OP_R "$right_category" "$right_source" &&
        sudo -n ./xvf_host AUDIO_MGR_OP_R | tee "$trial/right_restored.txt" &&
        [[ "$(route_pair "$trial/right_restored.txt")" == "$right_category $right_source" ]] ||
        { echo "未能确认右路已恢复为 ($right_category,$right_source)" >&2; failed=1; }
    if ((failed)); then
        exit 1
    fi
    exit "$status"
}
trap restore_settings EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

if [[ "$case_group" == B ]]; then
    sudo -n ./xvf_host PP_ECHOONOFF 0
fi
sudo -n ./xvf_host AUDIO_MGR_OP_R 1 0
for key in VERSION BLD_MSG AUDIO_MGR_OP_L AUDIO_MGR_OP_R SHF_BYPASS AEC_ASROUTONOFF \
    AUDIO_MGR_MIC_GAIN AUDIO_MGR_REF_GAIN AUDIO_MGR_SYS_DELAY PP_ECHOONOFF PP_DTSENSITIVE \
    PP_GAMMA_E PP_GAMMA_ETAIL PP_GAMMA_ENL PP_FMIN_SPEINDEX PP_MIN_NS PP_MIN_NN PP_AGCONOFF; do
    sudo -n ./xvf_host "$key"
done > "$trial/settings.txt"
amixer -c Array scontents >> "$trial/settings.txt"

if [[ "$case_group" == B ]]; then
    grep -E '^PP_ECHOONOFF[[:space:]]+0[[:space:]]*$' "$trial/settings.txt"
    grep -E '^SHF_BYPASS[[:space:]]+0[[:space:]]*$' "$trial/settings.txt"
fi

echo "预热约 30 秒。近端先保持静音；远端由板端自动播放。"
"$ROOT/.venv_voice/bin/python" -u "$LAB/record_ab.py" \
    --playback "$LAB/far_speech.wav" --output "$trial/capture" \
    --device "${1:-reSpeaker}" --params "$trial/settings.txt" \
    --warmup-seconds 30 --execute
