"""Real-model ASR/navigation worker protocol check. No hardware, Agent or Qwen calls."""
import argparse
import asyncio
import json
from pathlib import Path
import time


async def run(args):
    import aiohttp
    import numpy as np
    from scipy.io import wavfile
    assert args.url=='http://127.0.0.1:8782','Only inference worker 8782 is permitted'
    rate,raw=wavfile.read(args.wav)
    assert rate==16000 and raw.ndim==2 and raw.shape[1]==2,(rate,raw.shape)
    assert raw.dtype==np.int16 or raw.dtype==np.float32,raw.dtype
    pcm=raw.astype(np.float32)/32768 if raw.dtype==np.int16 else raw
    assert np.isfinite(pcm).all()
    frames=[];turns={};finals=[];ready=asyncio.Event();origin=time.monotonic();last_change=origin
    errors=[];cleanup=[];passed=False
    args.out.parent.mkdir(parents=True,exist_ok=True)
    def save():
        args.out.write_text(json.dumps(dict(passed=passed,wav=str(args.wav),rate=rate,source_samples=len(pcm),
            paced=args.paced,zero_tail_s=2.4,frames=frames,asr_finals=finals,turns=turns,
            errors=errors,cleanup_health=cleanup,
            source_check='Each turn must match a preceding ASR final; input_source is not present in wire turn frames.'),ensure_ascii=False,indent=2),encoding='utf8')
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=None)) as client:
        async def health():
            async with client.get(args.url+'/health',timeout=aiohttp.ClientTimeout(total=5)) as response:
                response.raise_for_status();return await response.json()
        state=await health()
        assert state.get('busy') is False,state
        ws=None;receiver=None
        try:
            ws=await client.ws_connect(args.url+'/ws')
            async def receive():
                nonlocal last_change
                async for msg in ws:
                    now=time.monotonic();last_change=now
                    if msg.type==aiohttp.WSMsgType.BINARY:
                        frames.append(dict(s=now-origin,binary_bytes=len(msg.data)))
                        raise AssertionError('Unexpected synthesized binary output')
                    assert msg.type==aiohttp.WSMsgType.TEXT,repr(msg)
                    frame=json.loads(msg.data);frames.append(dict(s=now-origin,frame=frame));save()
                    kind=frame['type']
                    assert kind not in ('error','audio'),frame
                    if kind=='ready':ready.set()
                    if kind=='asr' and frame.get('final') and frame.get('text'):
                        finals.append(frame['text'])
                    if kind=='turn':
                        assert frame['text'] in finals,'Turn without preceding ASR final'
                        assert frame['turn'] not in turns
                        turns[frame['turn']]=dict(text=frame['text'],done=False,source='matched_asr_final')
                        await ws.send_json(dict(type='reply',turn=frame['turn'],text=''))
                    if kind=='done':
                        assert frame['text']=='' and frame['turn'] in turns,frame
                        turns[frame['turn']]['done']=True
            receiver=asyncio.create_task(receive())
            await ws.send_json(dict(type='start',sample_rate=16000,channels=2,asr_channel=0,vad_channel=0,response_mode='navigation'))
            async def scenario():
                await ready.wait()
                payload=np.concatenate((pcm,np.zeros((38400,2),dtype=np.float32)))
                started=time.monotonic()
                for offset in range(0,len(payload),320):
                    if receiver.done():await receiver
                    await ws.send_bytes(np.ascontiguousarray(payload[offset:offset+320],dtype='<f4').tobytes())
                    if args.paced:
                        await asyncio.sleep(max(0,started+min(offset+320,len(payload))/16000-time.monotonic()))
                # No fabricated text-input flush: wait for actual native silence endpoints.
                while True:
                    if receiver.done():await receiver;raise AssertionError('Worker closed before checks complete')
                    if turns and all(t['done'] for t in turns.values()) and time.monotonic()-last_change>=args.settle:
                        return
                    await asyncio.sleep(.1)
            await asyncio.wait_for(scenario(),args.timeout)
            assert finals and turns and all(t['done'] for t in turns.values())
            passed=True
        except BaseException as exc:
            errors.append(dict(type=type(exc).__name__,message=str(exc)))
            raise
        finally:
            if ws is not None:await ws.close()
            if receiver is not None:
                try:await asyncio.wait_for(receiver,5)
                except BaseException as exc:
                    errors.append(dict(receiver_error=repr(exc)));passed=False
            deadline=time.monotonic()+args.cleanup_timeout
            try:
                while True:
                    state=await health();cleanup.append(state)
                    if state.get('busy') is False:break
                    assert time.monotonic()<deadline,'Worker cleanup stayed busy'
                    await asyncio.sleep(.5)
            except BaseException as exc:
                errors.append(dict(cleanup_error=repr(exc)));passed=False
            save()
        assert passed and not errors,errors
    print(json.dumps(dict(passed=passed,turns=len(turns),asr_finals=finals,out=str(args.out)),ensure_ascii=False))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--url',default='http://127.0.0.1:8782')
    p.add_argument('--wav',type=Path,default=Path('/home/zhaolab/outdoor_navigation/runs/voice_asr_recordings/voice_20261117_121055_816203_UTC.wav'))
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--paced',action='store_true')
    p.add_argument('--timeout',type=float,default=180)
    p.add_argument('--settle',type=float,default=5)
    p.add_argument('--cleanup-timeout',type=float,default=45)
    asyncio.run(run(p.parse_args()))


if __name__=='__main__':main()
