#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
LAB="$ROOT/tests/voice_aec"
cd "$ROOT/downloads/voice/xvf3800_host"
export LD_LIBRARY_PATH="$ROOT/.venv_voice/native/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
sudo -v
if [[ "${1:-}" == --verify-gains ]]; then
    "$ROOT/.venv_voice/bin/python" -u "$LAB/calibrate_io.py" --gains 10 1.5
    shift
fi
test_route=(1 0)
if [[ "${1:-}" == --asr-tap ]]; then
    test_route=(7 3)
    shift
fi
mkdir -p "$ROOT/runs/voice_aec"
trial=$(mktemp -d "$ROOT/runs/voice_aec/NATIVE_$(date +%Y%m%d_%H%M%S)_XXXX")
echo "本轮目录：$trial"

query() {
    sudo -n ./xvf_host "$@"
}
value() {
    awk -v key="$1" '$1 == key { $1=""; sub(/^ +/,""); sub(/ +$/,""); print }' "$2" |
        sed -E 's/[[:alnum:]_]+\[([0-9]+)\]/\1/g'
}

query PP_DTSENSITIVE > "$trial/settings_before.txt"
query AUDIO_MGR_OP_R >> "$trial/settings_before.txt"
query AUDIO_MGR_MIC_GAIN >> "$trial/settings_before.txt"
query AUDIO_MGR_REF_GAIN >> "$trial/settings_before.txt"
query PP_ECHOONOFF >> "$trial/settings_before.txt"
before_dt=$(value PP_DTSENSITIVE "$trial/settings_before.txt")
before_r=$(value AUDIO_MGR_OP_R "$trial/settings_before.txt")
before_mic=$(value AUDIO_MGR_MIC_GAIN "$trial/settings_before.txt")
before_ref=$(value AUDIO_MGR_REF_GAIN "$trial/settings_before.txt")
before_echo=$(value PP_ECHOONOFF "$trial/settings_before.txt")
[[ -n "$before_dt" && -n "$before_r" && -n "$before_mic" && -n "$before_ref" && "$before_echo" == 1 ]]
read -ra route <<< "$before_r"
front_changed=0
echo_changed=0

restore() {
    local status=$? failed=0
    trap - EXIT
    query PP_DTSENSITIVE "$before_dt" || failed=1
    query AUDIO_MGR_OP_R "${route[@]}" || failed=1
    if ((echo_changed)); then
        query PP_ECHOONOFF "$before_echo" || failed=1
    fi
    if ((front_changed)); then
        query AUDIO_MGR_REF_GAIN "$before_ref" || failed=1
        query AUDIO_MGR_MIC_GAIN "$before_mic" || failed=1
    fi
    query PP_DTSENSITIVE >> "$trial/settings_restored.txt" || failed=1
    query AUDIO_MGR_OP_R >> "$trial/settings_restored.txt" || failed=1
    query AUDIO_MGR_MIC_GAIN >> "$trial/settings_restored.txt" || failed=1
    query AUDIO_MGR_REF_GAIN >> "$trial/settings_restored.txt" || failed=1
    query PP_ECHOONOFF >> "$trial/settings_restored.txt" || failed=1
    [[ "$(value PP_DTSENSITIVE "$trial/settings_restored.txt")" == "$before_dt" ]] || failed=1
    [[ "$(value AUDIO_MGR_OP_R "$trial/settings_restored.txt")" == "$before_r" ]] || failed=1
    [[ "$(value AUDIO_MGR_MIC_GAIN "$trial/settings_restored.txt")" == "$before_mic" ]] || failed=1
    [[ "$(value AUDIO_MGR_REF_GAIN "$trial/settings_restored.txt")" == "$before_ref" ]] || failed=1
    [[ "$(value PP_ECHOONOFF "$trial/settings_restored.txt")" == "$before_echo" ]] || failed=1
    if ((failed)); then
        echo "未能确认双讲档位／右路恢复；检查 $trial" >&2
        exit 1
    fi
    exit "$status"
}
trap restore EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

query AUDIO_MGR_OP_R "${test_route[@]}"
i=0
for spec in "$@"; do
    IFS=: read -r dt mic ref attenuation echo_mode <<< "$spec"
    far="$LAB/far_speech.wav"
    case "$attenuation" in
        m6) far="$LAB/far_speech_minus6.wav" ;;
        m12) far="$LAB/far_speech_minus12.wav" ;;
        m18) far="$LAB/far_speech_minus18.wav" ;;
        "") ;;
        *) echo "Unknown far playback setting: $attenuation" >&2; exit 2 ;;
    esac
    if [[ -n "$mic" ]]; then
        front_changed=1
        query AUDIO_MGR_REF_GAIN "$ref"
        query AUDIO_MGR_MIC_GAIN "$mic"
    elif ((front_changed)); then
        query AUDIO_MGR_REF_GAIN "$before_ref"
        query AUDIO_MGR_MIC_GAIN "$before_mic"
    fi
    i=$((i+1))
    run="$trial/native${dt}_$i"
    mkdir "$run"
    echo_target=$before_echo
    if [[ "$echo_mode" == e0 ]]; then
        echo_target=0
        echo_changed=1
    fi
    if ((echo_changed)); then
        query PP_ECHOONOFF "$echo_target"
    fi
    query PP_DTSENSITIVE "$dt"
    for key in VERSION BLD_MSG SHF_BYPASS AUDIO_MGR_OP_L AUDIO_MGR_OP_R AEC_ASROUTONOFF \
        AUDIO_MGR_MIC_GAIN AUDIO_MGR_REF_GAIN AUDIO_MGR_SYS_DELAY \
        PP_ECHOONOFF PP_DTSENSITIVE PP_GAMMA_E PP_GAMMA_ETAIL PP_GAMMA_ENL PP_AGCONOFF PP_AGCGAIN \
        PP_MIN_NS PP_MIN_NN PP_FMIN_SPEINDEX PP_NLATTENONOFF; do
        query "$key"
    done > "$run/settings.txt"
    [[ "$(value SHF_BYPASS "$run/settings.txt")" == 0 ]]
    [[ "$(value PP_ECHOONOFF "$run/settings.txt")" == "$echo_target" ]]
    [[ "$(value AUDIO_MGR_OP_L "$run/settings.txt")" == "8 0" ]]
    [[ "$(value AUDIO_MGR_OP_R "$run/settings.txt")" == "${test_route[*]}" ]]
    [[ "$(value PP_DTSENSITIVE "$run/settings.txt")" == "$dt" ]]
    [[ "$(value AUDIO_MGR_MIC_GAIN "$run/settings.txt")" == "${mic:-$before_mic}" ]]
    [[ "$(value AUDIO_MGR_REF_GAIN "$run/settings.txt")" == "${ref:-$before_ref}" ]]
    amixer -c Array scontents >> "$run/settings.txt"
    echo "日常左路复测，DTS=$dt：$run"
    "$ROOT/.venv_voice/bin/python" -u "$LAB/record_ab.py" \
        --playback "$far" --output "$run/capture" \
        --device reSpeaker --params "$run/settings.txt" --warmup-seconds 30 --execute
done
