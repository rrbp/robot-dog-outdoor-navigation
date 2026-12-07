#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
LAB="$ROOT/tests/voice_aec"
cd "$ROOT/downloads/voice/xvf3800_host"
export LD_LIBRARY_PATH="$ROOT/.venv_voice/native/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
groups=(xmos)
if [[ "${1:-}" == --sweep ]]; then
    groups=(lab0 laboff lab2 lab12)
    shift
fi
device=${1:-reSpeaker}
sudo -v
mkdir -p "$ROOT/runs/voice_aec"
trial=$(mktemp -d "$ROOT/runs/voice_aec/XMOS_$(date +%Y%m%d_%H%M%S)_XXXX")
echo "本轮目录：$trial"

# Right slot is the single-mic AEC residual only with ASROUTONOFF=0.
keys=(AEC_ASROUTONOFF AUDIO_MGR_OP_L AUDIO_MGR_OP_R PP_ECHOONOFF PP_DTSENSITIVE
      PP_AGCONOFF PP_MIN_NS PP_MIN_NN PP_GAMMA_E PP_GAMMA_ETAIL PP_GAMMA_ENL)
targets=(0 '6 3' '7 0' 1 0 0 1 1 1 1 1)
before=()

query() {
    sudo -n ./xvf_host "$@"
}

# Canonicalize native tuples such as MUX_PROCESSED[6] 3 for comparisons and writes.
values() {
    awk -v key="$1" '$1 == key { $1=""; sub(/^ +/,""); sub(/ +$/,""); print }' "$2" |
        sed -E 's/[[:alnum:]_]+\[([0-9]+)\]/\1/g'
}

for key in SHF_BYPASS "${keys[@]}"; do
    query "$key"
done > "$trial/settings_before.txt"
[[ "$(values SHF_BYPASS "$trial/settings_before.txt")" == 0 ]]
for key in "${keys[@]}"; do
    original=$(values "$key" "$trial/settings_before.txt")
    [[ -n "$original" ]]
    before+=("$original")
done

restore() {
    local status=$? failed=0 i key
    local -a items
    trap - EXIT
    for ((i=${#keys[@]}-1; i>=0; --i)); do
        key=${keys[i]}
        read -ra items <<< "${before[i]}"
        if ! query "$key" "${items[@]}" ||
            ! query "$key" | tee -a "$trial/settings_restored.txt" ||
            [[ "$(values "$key" "$trial/settings_restored.txt")" != "${before[i]}" ]]; then
            echo "未能确认 $key 已恢复为 ${before[i]}" >&2
            failed=1
        fi
    done
    if ((failed)); then
        exit 1
    fi
    exit "$status"
}
trap restore EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

for i in "${!keys[@]}"; do
    read -ra items <<< "${targets[i]}"
    query "${keys[i]}" "${items[@]}"
done
for group in "${groups[@]}"; do
    echo_on=1
    dt=0
    case "$group" in
        laboff) echo_on=0 ;;
        lab2) dt=2 ;;
        lab12) dt=12 ;;
    esac
    if [[ "$group" != xmos ]]; then
        query PP_ECHOONOFF "$echo_on"
        query PP_DTSENSITIVE "$dt"
        # The route and the frozen AGC stay unchanged across all four cases.
        targets[3]=$echo_on
        targets[4]=$dt
        run="$trial/$group"
        mkdir "$run"
    else
        run=$trial
    fi
    echo "测试组：$group · $run"
    for key in VERSION BLD_MSG SHF_BYPASS "${keys[@]}" PP_AGCGAIN PP_LIMITONOFF PP_LIMITPLIMIT \
        PP_NLATTENONOFF PP_NLAEC_MODE PP_MGSCALE PP_ATTNS_MODE PP_FMIN_SPEINDEX AEC_AECCONVERGED; do
        query "$key"
    done > "$run/settings.txt"
    [[ "$(values SHF_BYPASS "$run/settings.txt")" == 0 ]]
    for i in "${!keys[@]}"; do
        [[ "$(values "${keys[i]}" "$run/settings.txt")" == "${targets[i]}" ]] ||
            { echo "诊断设置未生效：${keys[i]}" >&2; exit 1; }
    done
    amixer -c Array scontents >> "$run/settings.txt"

    echo "左路：最终处理输出；右路：麦克风 0 的核心 AEC 残差。"
    echo "预热约 30 秒。近端先保持静音；远端由板端自动播放。"
    "$ROOT/.venv_voice/bin/python" -u "$LAB/record_ab.py" \
        --playback "$LAB/far_speech.wav" --output "$run/capture" \
        --device "$device" --params "$run/settings.txt" \
        --warmup-seconds 30 --execute
done
