from pathlib import Path
import json,hashlib
records=[]
for d in Path('/proc').iterdir():
    if not d.name.isdigit():continue
    try:
        cmd=(d/'cmdline').read_bytes().replace(b'\0',b' ').decode()
        if '/planner_server ' not in cmd:continue
        env=(d/'environ').read_bytes().split(b'\0')
        if b'ROS_DOMAIN_ID=115' not in env:continue
        paths=sorted({line.split()[-1] for line in (d/'maps').read_text().splitlines() if 'libnav2_smac_planner' in line and '.so' in line})
        records.append(dict(pid=int(d.name),domain=115,libraries=[dict(path=p,sha256=hashlib.sha256(Path(p).read_bytes()).hexdigest()) for p in paths]))
    except (FileNotFoundError,PermissionError):continue
out=Path('/home/zhaolab/outdoor_navigation/runs/nav_ablation_20261114/runtime_library_evidence.json')
assert records,'No isolated planner process found'
out.write_text(json.dumps(records,indent=2));print(out.read_text())
