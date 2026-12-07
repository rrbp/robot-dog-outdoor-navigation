"""Switch the shared local model without starting sensors or robot control."""
from pathlib import Path
import json,hashlib,subprocess,shutil,py_compile
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/qwen4b_switch_20261116';out.mkdir(exist_ok=True)
old='Qwen3-30B-A3B-Instruct-2507-FP8';new='Qwen3.5-4B'
files={
 'model_runtime.py':root/'application/web_console/model_runtime.py',
 'outdoor_field_session.py':root/'application/scripts/outdoor_field_session.py',
 'dognav.env':root/'navigation_agent/systemd/dognav.env',
}
expected=json.loads((Path(__file__).parent/'before_hashes.json').read_text())
for name,path in files.items():assert hashlib.sha256(path.read_bytes()).hexdigest()==expected[name],f'Concurrent change: {path}'
files['installed_dognav.env']=Path.home()/'.config/dognav/dognav.env'
edits=[]
for name,path in files.items():
 if not path.exists():continue
 original=path.read_bytes();text=original.decode();assert text.count(old)==1,(path,text.count(old));text=text.replace(old,new)
 if name=='model_runtime.py':
  text=text.replace('"-e", "VLLM_TEST_FORCE_FP8_MARLIN=1", "-e", "HF_HUB_OFFLINE=1",','"-e", "HF_HUB_OFFLINE=1",')
  text=text.replace('"--enable-auto-tool-choice", "--tool-call-parser", "hermes",','"--enable-auto-tool-choice", "--tool-call-parser", "qwen3_coder",\n                    "--reasoning-parser", "qwen3", "--language-model-only",')
  text=text.replace('os.environ.get("GPU_UTIL", "0.60")','os.environ.get("GPU_UTIL", "0.30")')
  assert 'FP8_MARLIN' not in text and '"hermes"' not in text
 edits.append((name,path,original,text))
for name,path,original,text in edits:
 backup=out/('before_'+name);assert not backup.exists(),f'Backup already exists: {backup}'
 backup.write_bytes(original);path.write_bytes(text.encode())
 if path.suffix=='.py':py_compile.compile(str(path),doraise=True)
manifest=[dict(path=str(path),backup=str(out/('before_'+name)),sha256=hashlib.sha256(path.read_bytes()).hexdigest()) for name,path,_,_ in edits]
(out/'deployment.json').write_text(json.dumps(manifest,indent=2));print(json.dumps(manifest,indent=2))
