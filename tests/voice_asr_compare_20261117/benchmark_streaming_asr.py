"""Offline streaming-ASR replay: no devices, normalization, sleeps or installs.
Manifest: {"wavs":["a.wav","b.wav"],"models":[{"name":"zipformer","factory":"from_transducer","kwargs":{"tokens":"/model/tokens.txt","encoder":"/model/encoder.onnx","decoder":"/model/decoder.onnx","joiner":"/model/joiner.onnx","provider":"cuda"}}]}
Optional --paced models recorded chunk arrivals, not live speech endpoints.
Only explicitly supplied kwargs choose decoding method / beam search.
"""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from scipy.io import wavfile


def pcm_float(raw):
    """Standard PCM numeric conversion only; preserve original signal gain."""
    if raw.dtype.kind == 'f':
        return raw.astype(np.float32)
    if raw.dtype.kind == 'i':
        return raw.astype(np.float32) / float(1 << (raw.dtype.itemsize * 8 - 1))
    if raw.dtype == np.uint8:
        return (raw.astype(np.float32) - 128.0) / 128.0
    raise ValueError(f'Unsupported WAV dtype {raw.dtype}')


def replay(recognizer, samples, rate, channel, repetition, wav, paced=False, origin=None):
    stream = recognizer.create_stream()
    chunk_samples = rate // 50
    tail_samples = round(rate * .66)
    rows = []
    computes = []
    first = None
    previous = ''
    utterance = 0
    endpoints = []
    final_texts = []
    fed = 0
    source_duration = len(samples) / rate
    if origin is None:
        origin = time.perf_counter()
    max_backlog = 0.0

    def step(block, phase, finished=False):
        nonlocal fed, previous, first, utterance, max_backlog
        begin = time.perf_counter()
        if len(block):
            stream.accept_waveform(rate, block)
            fed += len(block)
        if finished:
            stream.input_finished()
        endpoint = False
        while recognizer.is_ready(stream):
            recognizer.decode_stream(stream)
            # Exactly production accept: stop at first endpoint, retain queued audio.
            if not finished and recognizer.is_endpoint(stream):
                endpoint = True
                break
        text = recognizer.get_result(stream)
        elapsed = time.perf_counter() - begin
        computes.append(elapsed)
        progress = fed / rate
        wall = time.perf_counter() - origin
        if phase == 'source': max_backlog = max(max_backlog, wall-progress)
        if text and first is None:
            first = dict(audio_progress_s=progress, source_progress_s=min(progress, source_duration), phase=phase, wall_s=wall)
        if text != previous or endpoint or finished:
            rows.append(dict(utterance=utterance, phase=phase, audio_progress_s=progress, wall_s=wall,
                             source_progress_s=min(progress, source_duration), text=text,
                             final=bool(endpoint or finished), endpoint=bool(endpoint),
                             chunk_compute_s=elapsed, cumulative_compute_s=sum(computes)))
        if endpoint:
            endpoints.append(dict(audio_progress_s=progress, text=text, wall_s=wall))
            if text:
                final_texts.append(text)
            recognizer.reset(stream)
            utterance += 1
            previous = ''
        else:
            previous = text
        if finished and text and not endpoint:
            final_texts.append(text)

    for start in range(0, len(samples), chunk_samples):
        block = samples[start:start + chunk_samples]
        if paced:
            # Recorded block becomes available at its END; no artificial speech-end label.
            deadline = origin + (start + len(block)) / rate
            remaining = deadline - time.perf_counter()
            if remaining > 0: time.sleep(remaining)
        step(block, 'source')
    # Exactly production finish: tail accepted once, input_finished, drain without reset.
    step(np.zeros(tail_samples, dtype=np.float32), 'finish', finished=True)
    total = sum(computes)
    return dict(wav=str(wav), channel=channel, production_channel=channel == 0,
                repetition=repetition, state='first_replay' if repetition == 1 else 'warm_replay',
                sample_rate=rate, source_audio_s=source_duration, tail_audio_s=tail_samples / rate,
                accepted_audio_s=fed / rate, first_nonempty_partial=first,
                paced=paced, replay_wall_s=time.perf_counter()-origin, max_source_backlog_s=max_backlog,
                endpoint_policy='production_accept_decode_check_reset_return; finish_single_0.66s_tail_input_finished_drain_no_reset',
                cumulative_compute_s=total, rtf_source=total / source_duration,
                chunk_compute_p95_s=float(np.percentile(computes, 95)),
                chunk_compute_max_s=max(computes), compute_calls=len(computes),
                endpoints=endpoints, final_transcript=''.join(final_texts), events=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--paced', action='store_true')
    args = parser.parse_args()
    if args.repeats < 1 or (not args.paced and args.repeats < 2):
        parser.error('Use >=2 repeats for throughput; paced replay allows >=1')
    config = json.loads(args.manifest.read_text(encoding='utf8'))
    base = args.manifest.resolve().parent
    waves = []
    for name in config['wavs']:
        path = Path(name)
        if not path.is_absolute(): path = base / path
        rate, raw = wavfile.read(path)
        if rate != 16000 or raw.ndim != 2 or raw.shape[1] != 2 or not len(raw):
            raise ValueError(f'Expected nonempty 16kHz stereo WAV: {path}, {rate}, {raw.shape}')
        waves.append((path, rate, pcm_float(raw)))
    import sherpa_onnx
    result = dict(sherpa_onnx_version=getattr(sherpa_onnx, '__version__', 'unknown'),
                  methodology='20ms incremental replay; optional paced chunk arrivals. Default has no sleep. Compute/RTF are throughput metrics, not real end-to-end latency. Amplitude preserved; no normalization. No ground truth: transcription comparison only, no CER.',
                  manifest=config, paced=args.paced, endpoint_policy='production_accept_finish', models=[], results=[])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    for spec in config['models']:
        factory = spec['factory']
        if factory not in ('from_transducer', 'from_paraformer', 'from_zipformer2_ctc'):
            raise ValueError(f'Unsupported recognizer factory {factory}')
        begin = time.perf_counter()
        recognizer = getattr(sherpa_onnx.OnlineRecognizer, factory)(**spec['kwargs'])
        model = dict(name=spec['name'], factory=factory, kwargs=spec['kwargs'],
                     initialization_s=time.perf_counter() - begin, replays=[])
        print('MODEL_READY',spec['name'],round(model['initialization_s'],3),flush=True)
        result['models'].append(model)
        # Repeat outermost: same recognizer instance, new streams, deterministic order.
        for repetition in range(1, args.repeats + 1):
            for path, rate, pcm in waves:
                for channel in config.get('channels', [0, 1]):
                    row = replay(recognizer, np.ascontiguousarray(pcm[:, channel]), rate,
                                 channel, repetition, path, paced=args.paced)
                    model['replays'].append(row)
                    result['results'].append(dict(model=spec['name'], channel=channel,
                        audio=path.name, text=row['final_transcript'], repetition=repetition,
                        cumulative_compute_s=row['cumulative_compute_s'], rtf_source=row['rtf_source']))
                    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf8')
                    print('REPLAY',spec['name'],path.name,'ch',channel,'pass',repetition,
                          'RTF',round(row['rtf_source'],4),'TEXT',row['final_transcript'],flush=True)
        del recognizer
    lines = [result['methodology'], 'Left channel 0 is the primary production comparison; right channel 1 is diagnostic.',
             'Only the earliest replay is completely cold; later files/channels in repetition 1 can already share warmed kernels.']
    for model in result['models']:
        lines.append(f"\n{model['name']} init={model['initialization_s']:.3f}s")
        for row in model['replays']:
            first = row['first_nonempty_partial']
            lines.append(f"{Path(row['wav']).name} ch{row['channel']} rep{row['repetition']} first_audio_progress={None if first is None else first['audio_progress_s']} compute={row['cumulative_compute_s']:.3f}s RTF={row['rtf_source']:.3f} p95={row['chunk_compute_p95_s']:.4f}s max={row['chunk_compute_max_s']:.4f}s text={row['final_transcript']}")
    args.out.with_suffix('.txt').write_text('\n'.join(lines), encoding='utf8')

if __name__ == '__main__':
    main()
