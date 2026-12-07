"""Separate paced ASR + one Qwen request per model. No devices or service changes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time
import urllib.request
import numpy as np
from scipy.io import wavfile
from benchmark_streaming_asr import pcm_float, replay


def qwen_request(url, origin, body):
    sent = time.perf_counter()
    first = None
    chars = 0
    usage = None
    done = False
    request = urllib.request.Request(url, data=json.dumps(body).encode(),
        headers={'Content-Type':'application/json'}, method='POST')
    with urllib.request.urlopen(request, timeout=120) as response:
        for raw in response:
            line = raw.decode('utf8').strip()
            if not line or line.startswith(':'): continue
            if not line.startswith('data:'): continue
            payload = line[5:].strip()
            if payload == '[DONE]':
                done = True
                break
            chunk = json.loads(payload)  # Malformed SSE is fatal, no retries.
            if 'error' in chunk: raise RuntimeError('Qwen SSE error: '+str(chunk['error']))
            if chunk.get('usage') is not None: usage = chunk['usage']
            for choice in chunk.get('choices',[]):
                content = choice.get('delta',{}).get('content') or ''
                if content:
                    if first is None: first = time.perf_counter()-origin
                    chars += len(content)
                # Do not save reasoning_content or generated text.
    ended = time.perf_counter()
    if not done: raise RuntimeError('Qwen SSE ended without [DONE]')
    return dict(request_start_s=sent-origin, first_content_s=first, end_s=ended-origin,
                duration_s=ended-sent, usage=usage, content_characters=chars, completed=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('manifest',type=Path)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--url',default='http://127.0.0.1:8000/v1/chat/completions')
    a=p.parse_args()
    manifest=json.loads(a.manifest.read_text(encoding='utf8'))
    if len(manifest['wavs'])!=1 or manifest.get('channels')!=[0]:
        raise ValueError('This validation requires exactly one recording and channel 0')
    wav=Path(manifest['wavs'][0]);rate,raw=wavfile.read(wav)
    if rate!=16000 or raw.ndim!=2 or raw.shape[1]!=2:raise ValueError('Expected 16k stereo')
    samples=np.ascontiguousarray(pcm_float(raw)[:,0])
    import sherpa_onnx
    body=dict(model='Qwen3.5-4B',messages=[{'role':'user','content':'请用自然中文介绍校园散步时可以观察到的景物，写一段连贯的普通短文。'}],stream=True,max_tokens=256,
              stream_options={'include_usage':True})
    result=dict(manifest=manifest,request=body,models=[],results=[],
        methodology='Separate paced-overlap validation, not the earlier no-request comparison. One ordinary Qwen request per model; no retries or continuous load. Qwen and ASR use the same monotonic origin immediately before request submission. No human speech-end labels. No ground truth/CER.')
    a.out.parent.mkdir(parents=True,exist_ok=True)
    with ThreadPoolExecutor(max_workers=1) as pool:
        for spec in manifest['models']:
            begin=time.perf_counter()
            recognizer=getattr(sherpa_onnx.OnlineRecognizer,spec['factory'])(**spec['kwargs'])
            model=dict(name=spec['name'],factory=spec['factory'],kwargs=spec['kwargs'],initialization_s=time.perf_counter()-begin,replays=[])
            result['models'].append(model)
            print('MODEL_READY',spec['name'],model['initialization_s'],flush=True)
            origin=time.perf_counter()
            future=pool.submit(qwen_request,a.url,origin,body)
            row=replay(recognizer,samples,rate,0,1,wav,paced=True,origin=origin)
            try:
                overlap=future.result()  # Do not start next model while Qwen still computes.
            except Exception as exc:
                result['qwen_error']=dict(model=spec['name'],type=type(exc).__name__,message=str(exc))
                a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
                raise
            first=row['first_nonempty_partial']
            wall=None if first is None else first['wall_s']
            overlap['first_partial_overlaps_request']=None if wall is None else overlap['request_start_s']<=wall<=overlap['end_s']
            overlap['overlap_not_guaranteed']=True
            row['qwen_overlap']=overlap
            model['replays'].append(row)
            result['results'].append(dict(model=spec['name'],channel=0,audio=wav.name,text=row['final_transcript'],repetition=1,
                cumulative_compute_s=row['cumulative_compute_s'],rtf_source=row['rtf_source'],qwen_overlap=overlap))
            a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
            print('REPLAY',spec['name'],'RTF',row['rtf_source'],'backlog',row['max_source_backlog_s'],'QWEN',overlap,flush=True)
            del recognizer
    lines=[result['methodology']]
    for model in result['models']:
        row=model['replays'][0]
        lines.append(json.dumps(dict(model=model['name'],first_partial=row['first_nonempty_partial'],max_backlog_s=row['max_source_backlog_s'],rtf=row['rtf_source'],qwen_overlap=row['qwen_overlap'],text=row['final_transcript']),ensure_ascii=False))
    a.out.with_suffix('.txt').write_text('\n'.join(lines),encoding='utf8')
if __name__=='__main__':main()
