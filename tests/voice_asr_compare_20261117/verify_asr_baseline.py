"""Compare saved benchmark baseline against actual production StreamingASR.
No devices/normalization. Production class uses its own exact constructor defaults.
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
    p.add_argument('--benchmark',type=Path,required=True)
    p.add_argument('--baseline-name',required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();sys.path.insert(0,str(a.root))
    from application.voice.asr import StreamingASR
    data=json.loads(a.benchmark.read_text(encoding='utf8'))
    baseline=next(m for m in data['models'] if m['name']==a.baseline_name)
    decoder=StreamingASR(a.model_dir)
    rows=[]
    for old in baseline['replays']:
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
                benchmark_kwargs=baseline['kwargs'],all_equal=all(x['same_transcript'] and x['same_endpoints'] for x in rows),results=rows)
    a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(result,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
