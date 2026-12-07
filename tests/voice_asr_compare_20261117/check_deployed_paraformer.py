"""Replay deployed Paraformer INT8 production class against saved benchmark final text/endpoints.
No devices/normalization; only actual production accept/finish. Use --wavs to require both channels for each supplied existing recording.
"""
import argparse,json,sys
from pathlib import Path
import numpy as np
from scipy.io import wavfile
from benchmark_streaming_asr import pcm_float

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--model-dir',type=Path,required=True)
    p.add_argument('--benchmark',type=Path,nargs='+',required=True)
    p.add_argument('--baseline-name',default='paraformer_streaming_int8')
    p.add_argument('--wavs',type=Path,nargs='+',help='Explicit existing recordings to select; no capture')
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();sys.path.insert(0,str(a.root))
    from application.voice.asr import StreamingASR
    baselines=[]
    for file in a.benchmark:
        data=json.loads(file.read_text(encoding='utf8'))
        baselines.extend(m for m in data['models'] if m['name']==a.baseline_name)
    if not baselines: raise ValueError('No Paraformer INT8 benchmark model found')
    decoder=StreamingASR(a.model_dir)
    rows=[]
    selected={p.name for p in a.wavs} if a.wavs else None
    source_rows=[r for b in baselines for r in b['replays'] if selected is None or Path(r['wav']).name in selected]
    if not source_rows: raise ValueError('No matching saved recordings')
    for old in source_rows:
        # Same recognizer reuse, but fresh stream per recording/channel/pass.
        decoder.stream=decoder.recognizer.create_stream()
        rate,raw=wavfile.read(old['wav']);pcm=pcm_float(raw)[:,old['channel']]
        finals=[];ends=[]
        for start in range(0,len(pcm),320):
            block=np.ascontiguousarray(pcm[start:start+320])
            text,final=decoder.accept(block,rate)
            if final:
                ends.append(dict(audio_progress_s=(start+len(block))/rate,text=text))
                if text:finals.append(text)
        text,_=decoder.finish()
        if text:finals.append(text)
        expected=[dict(audio_progress_s=x['audio_progress_s'],text=x['text']) for x in old['endpoints']]
        transcript=''.join(finals)
        rows.append(dict(wav=old['wav'],channel=old['channel'],repetition=old['repetition'],
                         same_transcript=transcript==old['final_transcript'],same_endpoints=ends==expected,
                         production_text=transcript,benchmark_text=old['final_transcript'],
                         production_endpoints=ends,benchmark_endpoints=expected))
    result=dict(note='Constructor settings may differ: benchmark kwargs vs production defaults; differences are reported, not hidden.',
                benchmark_kwargs=[b['kwargs'] for b in baselines], production_class_file=str(Path(a.root)/'application/voice/asr.py'),all_equal=all(x['same_transcript'] and x['same_endpoints'] for x in rows),results=rows)
    if selected:
        covered={(Path(x['wav']).name,x['channel']) for x in rows}
        missing={(name,ch) for name in selected for ch in (0,1)}-covered
        if missing: raise ValueError('Missing recording/channel benchmark coverage: '+str(missing))
    a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(result,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
