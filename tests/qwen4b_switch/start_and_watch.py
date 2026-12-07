from pathlib import Path
import json,sys,time,subprocess
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/qwen4b_switch_20261116'
sys.path.insert(0,str(root/'application/web_console'))
from model_runtime import ModelRuntime,available_models
# Only the currently stopped old shared container is renamed; preserve its configuration.
p=subprocess.run(['docker','inspect','dognav-vllm'],capture_output=True,text=True)
if p.returncode==0:
 d=json.loads(p.stdout)[0];assert not d['State']['Running'] and not d['State']['Restarting']
 assert d['Config']['Cmd'][:3]==['vllm','serve','/models/Qwen3-30B-A3B-Instruct-2507-FP8']
 backup='dognav-vllm-30b-before-20261116'
 subprocess.run(['docker','rename',d['Id'],backup],check=True)
 (out/'old_container.json').write_text(json.dumps(dict(id=d['Id'],backup_name=backup,command=d['Config']['Cmd']),indent=2))
model=ModelRuntime();begin=time.monotonic();last=None
try:
 model.require_unloaded();model.start()
 while time.monotonic()-begin<630:
  state=model.snapshot()
  if state!=last or int(time.monotonic()-begin)%15==0:print(round(time.monotonic()-begin,1),state,flush=True);last=state
  if state['phase'] in ('ready','error'):
   result=dict(elapsed_s=time.monotonic()-begin,state=state,models=available_models());(out/'startup.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));assert state['phase']=='ready',state;break
  time.sleep(1)
 else:raise TimeoutError('Model did not become ready')
finally:model.close();model.worker.join(timeout=5)
