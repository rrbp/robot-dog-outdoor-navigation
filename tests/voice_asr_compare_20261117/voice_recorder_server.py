"""User-started loopback recorder, stdlib only. Never starts capture on GET."""
import json
import argparse
import signal
import subprocess
import threading
import time
import wave
from datetime import datetime, timezone
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path('/home/zhaolab/outdoor_navigation/runs/voice_asr_recordings')
LOCK = threading.Lock()
CANCEL = threading.Event()
STATE = {'state': 'ready', 'stderr': '', 'exitcode': None}
PROCESS = None
HTML = '''<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>远距离语音录音</title>
<style>body{font:18px system-ui;max-width:680px;margin:40px auto;padding:20px;background:#f4f6fa;color:#172033}button{padding:14px 25px;margin:8px;border:0;border-radius:8px;background:#245bd7;color:white;font-size:18px}button:disabled{opacity:.4}pre{white-space:pre-wrap;font-size:13px}audio{width:100%}</style>
<h1>远距离语音录音</h1><p>录制机器狗上的麦克风。请站到测试距离，点击开始后有5秒准备时间，最长录制60秒。录完后再做多模型识别对比。</p>
<button id="start">开始录音</button><button id="stop" disabled>停止</button><p id="state">正在连接…</p><p id="file"></p><audio id="audio" controls hidden></audio><details><summary>录音状态详情</summary><pre id="detail"></pre></details>
<script>
const el=id=>document.getElementById(id), labels={ready:'准备就绪',countdown:'准备倒计时',recording:'正在录音',done:'录音已保存',error:'录音失败'};
async function poll(){try{const s=await(await fetch('/status')).json();el('state').textContent=labels[s.state]+(s.remaining_s!=null?' · 剩余 '+s.remaining_s+' 秒':'');el('start').disabled=['countdown','recording'].includes(s.state);el('stop').disabled=!el('start').disabled;el('file').textContent=s.filename||'';el('detail').textContent=JSON.stringify(s,null,2);let a=el('audio');if(s.audio_url&&a.getAttribute('src')!==s.audio_url)a.src=s.audio_url;a.hidden=!s.audio_url}catch(e){el('state').textContent='连接失败：'+e}}
async function action(name){try{let r=await fetch('/'+name,{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});if(!r.ok)alert((await r.json()).error);await poll()}catch(e){alert(e)}}
el('start').onclick=()=>action('start');el('stop').onclick=()=>action('stop');poll();setInterval(poll,1000);
</script>'''


def snapshot():
    with LOCK:
        result = dict(STATE)
        if result['state'] in ('countdown', 'recording'):
            result['remaining_s'] = max(0, round(result['deadline']-time.monotonic()))
        result.pop('deadline', None)
        return result


def completed_state(path, exitcode, stderr, stopped_by_user):
    # A real data/device error always wins over a user-requested interruption.
    if any(marker in stderr.lower() for marker in ('input/output error', 'overrun', 'read error', 'eio')) or '输入/输出错误' in stderr:
        raise RuntimeError('设备读取/溢出错误；未重试或重置设备')
    interrupted = stopped_by_user and 'Aborted by signal Interrupt' in stderr
    if exitcode != 0 and not (interrupted and exitcode in (1, -signal.SIGINT, 128+signal.SIGINT)):
        raise RuntimeError('arecord异常退出；原始stderr见详情')
    with wave.open(str(path), 'rb') as audio:
        info = dict(channels=audio.getnchannels(), sample_rate=audio.getframerate(), sample_width=audio.getsampwidth(), frames=audio.getnframes())
        # Verify payload actually exists; do not trust header frame count alone.
        payload_bytes = len(audio.readframes(info['frames']))
    if not info['frames']: raise RuntimeError('WAV没有音频帧')
    if (info['channels'], info['sample_rate'], info['sample_width']) != (2, 16000, 2):
        raise RuntimeError('WAV元数据与请求格式不一致')
    if payload_bytes != info['frames'] * info['channels'] * info['sample_width']:
        raise RuntimeError('WAV帧数据不完整')
    return dict(state='done', filename=path.name, metadata=info, duration_s=info['frames']/info['sample_rate'],
                audio_url='/audio/'+path.name, stderr=stderr, exitcode=exitcode, stopped_by_user=stopped_by_user)


def restore_state(file):
    data = json.loads(file.read_text(encoding='utf8'))
    name = data['filename']
    if name != Path(name).name or not name.endswith('.wav'):
        raise ValueError('恢复文件名无效')
    restored = completed_state(ROOT/name, data['exitcode'], data['stderr'], data['stopped_by_user'])
    restored['restored_from'] = str(file)
    STATE.clear()
    STATE.update(restored)


def record():
    global PROCESS
    try:
        if CANCEL.wait(5):
            with LOCK: STATE.update(state='ready', cancelled=True)
            return
        ROOT.mkdir(parents=True, exist_ok=True)
        name = datetime.now(timezone.utc).strftime('voice_%Y%m%d_%H%M%S_%f_UTC.wav')
        path = ROOT/name
        with LOCK:
            if CANCEL.is_set():
                STATE.update(state='ready', cancelled=True)
                return
            PROCESS = subprocess.Popen(['arecord', '-D', 'hw:0,0', '-t', 'wav', '-f', 'S16_LE', '-r', '16000', '-c', '2', '-d', '60', str(path)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            STATE.update(state='recording', filename=name, deadline=time.monotonic()+60)
            process = PROCESS
        _, stderr = process.communicate()
        text = stderr.decode('utf8', errors='replace')
        with LOCK:
            PROCESS = None
            STATE.update(stderr=text, exitcode=process.returncode)
        with LOCK:
            stopped = STATE.get('stopped_by_user', False)
        completed = completed_state(path, process.returncode, text, stopped)
        with LOCK: STATE.update(completed)
    except BaseException as exc:
        with LOCK: STATE.update(state='error', error=str(exc))


class Handler(BaseHTTPRequestHandler):
    def response(self, value, status=200, content_type='application/json'):
        data = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def local(self):
        return self.client_address[0] == '127.0.0.1' and self.headers.get('Host') in ('127.0.0.1:8783', 'localhost:8783', '127.0.0.1:17883', 'localhost:17883')

    def do_GET(self):
        if not self.local(): return self.response({'error': '仅允许本机同源访问'}, 403)
        if self.path == '/': return self.response(HTML.encode(), content_type='text/html; charset=utf-8')
        if self.path == '/health': return self.response({'ready': True, 'service': 'voice_recorder'})
        if self.path == '/status': return self.response(snapshot())
        if self.path.startswith('/audio/'):
            name = self.path[len('/audio/'):]
            if name != Path(name).name or not name.endswith('.wav'): return self.response({'error': '文件名无效'}, 400)
            path = ROOT/name
            if not path.is_file(): return self.response({'error': '文件不存在'}, 404)
            return self.response(path.read_bytes(), content_type='audio/wav')
        self.response({'error': '不存在'}, 404)

    def do_POST(self):
        if not self.local() or self.headers.get('Origin') != 'http://'+self.headers.get('Host', '') or self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
            return self.response({'error': '仅允许本机同源JSON请求'}, 403)
        length = int(self.headers.get('Content-Length', '0'))
        if length > 1024: return self.response({'error': '请求过大'}, 400)
        try: json.loads(self.rfile.read(length))
        except (ValueError, UnicodeError): return self.response({'error': 'JSON无效'}, 400)
        if self.path == '/start':
            with LOCK:
                busy = STATE['state'] in ('countdown', 'recording')
                if not busy:
                    CANCEL.clear()
                    STATE.clear()
                    STATE.update(state='countdown', deadline=time.monotonic()+5, stderr='', exitcode=None, stopped_by_user=False)
                    threading.Thread(target=record, daemon=True).start()
            if busy: return self.response({'error': '已有录音任务'}, 409)
        elif self.path == '/stop':
            with LOCK:
                CANCEL.set()
                if PROCESS is not None and PROCESS.poll() is None:
                    STATE['stopped_by_user'] = True
                    PROCESS.send_signal(signal.SIGINT)
        else: return self.response({'error': '不存在'}, 404)
        self.response(snapshot())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--restore-state', type=Path)
    args = parser.parse_args()
    if args.restore_state is not None:
        restore_state(args.restore_state)
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    server = ThreadingHTTPServer(('127.0.0.1', 8783), Handler)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        CANCEL.set()
        with LOCK:
            process = PROCESS
            if process is not None and process.poll() is None: process.send_signal(signal.SIGINT)
        if process is not None: process.wait()
        server.server_close()
