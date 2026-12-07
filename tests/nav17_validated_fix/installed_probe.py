from pathlib import Path
import json,hashlib,os
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nav17_validated_fix_20261117'
report={'native_processes':[],'source_hashes':{},'installed_hashes':{}}
for p in Path('/proc').glob('[0-9]*'):
 try:
  cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode()
  if not any('/'+n+' ' in cmd for n in ['controller_server','planner_server']):continue
  if b'ROS_DOMAIN_ID=188' not in (p/'environ').read_bytes():continue
  libs=sorted(set(line.split()[-1] for line in (p/'maps').read_text().splitlines() if any(x in line for x in ['libforward_segment_controller.so','libnav2_smac_planner'])))
  report['native_processes'].append({'pid':int(p.name),'command':cmd,'libraries':libs})
 except (PermissionError,FileNotFoundError,ProcessLookupError):continue
assert len(report['native_processes'])==2,report
for p in report['native_processes']:
 for lib in p['libraries']:
  assert '/runs/' not in lib,lib
  report['installed_hashes'][lib]=hashlib.sha256(Path(lib).read_bytes()).hexdigest()
assert any('libforward_segment_controller.so' in p for p in report['installed_hashes'])
assert any('libnav2_smac_planner' in p for p in report['installed_hashes'])
for rel,expected in json.loads((A/'applied_manifest.json').read_text()).items():
 got=hashlib.sha256((R/rel).read_bytes()).hexdigest();assert got==expected['after_sha256'],rel
 report['source_hashes'][rel]=got
report['all_applied_source_hashes_match']=True
q=A/'installed_runtime_probe.json'
with q.open('w') as f:json.dump(report,f,indent=2);f.flush();os.fsync(f.fileno())
print(json.dumps(report['native_processes'],indent=2))
