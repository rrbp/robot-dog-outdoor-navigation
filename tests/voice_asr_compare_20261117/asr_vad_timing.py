"""Silero estimated segments as ASR timing references; never filters ASR audio.
Run: python asr_vad_timing.py --model silero_vad.onnx --benchmark result.json --out vad.json
No devices, playback or downloads. VAD estimates are not human ground truth.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.io import wavfile
from benchmark_streaming_asr import pcm_float


def segments(path, channel, model):
    import sherpa_onnx
    rate, raw = wavfile.read(path)
    if rate != 16000 or raw.ndim != 2 or raw.shape[1] != 2:
        raise ValueError('Expected 16k stereo')
    pcm = np.ascontiguousarray(pcm_float(raw)[:, channel])
    config = sherpa_onnx.VadModelConfig()
    config.silero_vad.model = str(model)
    config.sample_rate = rate
    vad = sherpa_onnx.VoiceActivityDetector(config, buffer_size_in_seconds=max(60, len(pcm)/rate+2))
    window = config.silero_vad.window_size
    rows = []
    def drain():
        while not vad.empty():
            segment = vad.front
            rows.append(dict(start_s=segment.start/rate,
                             end_s=(segment.start+len(segment.samples))/rate,
                             start_sample=int(segment.start), samples=len(segment.samples)))
            vad.pop()
    for offset in range(0, len(pcm), window):
        block = pcm[offset:offset+window]
        if len(block) < window:
            block = np.pad(block, (0, window-len(block)))
        vad.accept_waveform(block)
        drain()
    vad.flush()
    drain()
    return rows, dict(window_size=window, sample_rate=rate,
                     threshold=config.silero_vad.threshold,
                     min_silence_duration=config.silero_vad.min_silence_duration,
                     min_speech_duration=config.silero_vad.min_speech_duration)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--benchmark', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    benchmark = json.loads(args.benchmark.read_text(encoding='utf8'))
    cache = {}
    comparisons = []
    for model in benchmark['models']:
        for row in model['replays']:
            key = (row['wav'], row['channel'])
            if key not in cache:
                cache[key] = segments(Path(row['wav']), row['channel'], args.model)
            refs, settings = cache[key]
            first = row['first_nonempty_partial']
            progress = None if first is None else first['audio_progress_s']
            start = refs[0]['start_s'] if refs else None
            comparisons.append(dict(model=model['name'], wav=row['wav'], channel=row['channel'],
                repetition=row['repetition'], first_partial_audio_progress_s=progress,
                first_vad_estimated_start_s=start,
                first_partial_minus_vad_start_s=None if progress is None or start is None else progress-start))
    result = dict(warning='Estimated Silero boundaries only; no manual speech onset ground truth. Timing uses accepted audio progress, not paced wall latency. VAD does not filter, trim, normalize or feed ASR. Negative offsets and first text outside first segment are retained, not silently reassigned.',
        vad_model=str(args.model), segments=[dict(wav=k[0], channel=k[1], settings=v[1], segments=v[0]) for k,v in cache.items()], comparisons=comparisons)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    args.out.with_suffix('.txt').write_text(result['warning']+'\n'+'\n'.join(str(x) for x in comparisons),encoding='utf8')

if __name__ == '__main__': main()
