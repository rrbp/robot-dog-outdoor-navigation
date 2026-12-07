from pathlib import Path
import json,hashlib,shutil,py_compile
root=Path('/home/zhaolab/outdoor_navigation');base=Path(__file__).parent;out=root/'runs/no_repeat_confirm_20261116';out.mkdir(exist_ok=True)
pkg=root/'navigation_agent/src/dog_nav_agent'
paths={name:pkg/'dog_nav_agent'/name for name in ('prompt.py','guard.py','tools.py','agent.py')}
paths.update({'test_agent.py':pkg/'test/test_agent.py','agent_params.yaml':root/'navigation_agent/src/dog_nav_bringup/config/agent_params.yaml','DECISIONS.md':root/'navigation_agent/DECISIONS.md'})
expected=json.loads((base/'before_hashes.json').read_text());manifest=[]
for name,path in paths.items():assert hashlib.sha256(path.read_bytes()).hexdigest()==expected[name],f'Concurrent edit: {path}'
for name,path in paths.items():
 backup=out/('before_'+name);assert not backup.exists();shutil.copy2(path,backup);shutil.copyfile(base/'after'/name,path)
 if path.suffix=='.py':py_compile.compile(str(path),doraise=True)
 manifest.append(dict(path=str(path),backup=str(backup),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
(out/'deployment.json').write_text(json.dumps(manifest,indent=2));print('Deployed',len(manifest),'files')
