"""Apply only frozen, accepted candidates, after full native integration passes."""
from pathlib import Path
import hashlib,json,os,shutil,ast
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nav17_validated_fix_20261117'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,data):
 p.parent.mkdir(parents=True,exist_ok=True)
 q=p.with_name(p.name+'.nav17_pending')
 with q.open('wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
 q.replace(p)
for name in ('final_first','final_second'):
 d=json.loads((A/'integration'/name/'report.json').read_text())
 b=json.loads((A/'integration'/name/'independent_body_check.json').read_text())
 assert d['action_status']==4 and not d['timed_out'] and d['goal_distance']<.25,(name,d)
 assert d['lateral_command_max']==0 and d['min_forward_command']>=0,(name,d)
 assert max(abs(v) for v in d['final_command'])<1e-6 and b['static_body_collision_samples']==0
d=json.loads((A/'integration/final_first/report.json').read_text());assert all(d['map_terrain_hits'][k]>0 for k in ('global','local'))
assert (A/'planner_review/FINAL_REVIEW.json').stat().st_size>0
assert json.loads((A/'candidate_controller/transition_verification.json').read_text())['all_passed']
assert not (A/'applied_manifest.json').exists(),'already applied'
binary_backup={}
for rel in ['install/outdoor_nav2_field_plugins/lib/libforward_segment_controller.so']+[str(p.relative_to(R)) for p in (R/'install/nav2_smac_planner/lib').glob('libnav2_smac_planner*.so')]:
 p=R/rel;q=A/'baseline_binaries'/rel
 if q.exists():assert sha(q)==sha(p),('backup mismatch',q)
 else:q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 binary_backup[rel]={'sha256':sha(q),'source_resolved':str(p.resolve())}
write(A/'baseline_binaries/manifest.json',json.dumps(binary_backup,indent=2).encode())
baseline=json.loads((A/'baseline_manifest.json').read_text());changes={}
def prepare(rel,data,expected=None):
 p=R/rel
 if expected is None:expected=baseline.get(rel)
 if expected is not None:assert sha(p)==expected,('concurrent source change',rel,sha(p),expected)
 backup=A/'baseline'/rel
 if p.exists() and not backup.exists():backup.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,backup)
 changes[rel]={'before_sha256':sha(p) if p.exists() else None,'after_sha256':hashlib.sha256(data).hexdigest(),'data':data}
c=A/'candidate_controller/forward_segment_controller_transition.cpp'
assert sha(c)=='27da05ea881d7b2fa52b502f912cc835e384ac62a493e80dd7cd8ab878f53759'
prepare('application/nav2_field_plugins/forward_segment_controller.cpp',c.read_bytes())
m=json.loads((A/'candidate_planner/smac_forward_direct_manifest.json').read_text())
for f in m['files']:
 c=Path(m['candidate_source'])/f['path'];assert sha(c)==f['candidate_sha256']
 prepare('third_party/navigation2_1_3_13/nav2_smac_planner/'+f['path'],c.read_bytes(),f['baseline_sha256'])
rel='application/outdoor_navigation/field_profile.py';s=(R/rel).read_text()
old='        "analytic_expansion_max_length": 0.0,\n';assert s.count(old)==1
s=s.replace(old,'        "analytic_expansion_max_length": 120.0,\n        "analytic_expansion_start_only": True,\n')
ast.parse(s);prepare(rel,s.encode())
for rel,quote in [('application/scripts/outdoor_field_session.py',"'"),('application/web_console/workflow.py','"')]:
 s=(R/rel).read_text();needle=quote+'/navigation/controller_diagnostics'+quote+','
 assert s.count(needle)==1
 s=s.replace(needle,needle+'\n    '+quote+'/navigation/controller_reference'+quote+', '+quote+'/navigation/map_correction'+quote+',')
 ast.parse(s);prepare(rel,s.encode())
patch='smac_forward_direct.patch';prepare('patches/'+patch,(A/'candidate_planner/smac_forward_direct_delta.patch').read_bytes())
rel='patches/smac_source.json';p=R/rel;expected=next(v['sha256'] for v in m['existing_patches'] if v['path']==str(p))
d=json.loads(p.read_text());assert patch not in d['patches_in_order'];d['patches_in_order'].append(patch)
prepare(rel,(json.dumps(d,indent=2)+'\n').encode(),expected)
rel='application/nav2_field_plugins/README.md'
note='''

Navigation revision, 2026-11-17: field tracking uses ForwardSegmentController
with native Regulated Pure Pursuit. A transit pivot brakes once, checks its
remaining full-body rotation at the actual position, and continues through
small measured translation. Terminal pivots retain the original goal check.
Stale first pivots stop before requesting a new route from the stopped pose.

A lateral map-to-local correction over 0.10 m creates one body-checked,
tangent-continuous forward connector to the route approximately 2 m ahead.
The connector stays active; it is not rebuilt every control cycle. Blocked or
infeasible connectors enter the existing stop/replan path. The original goal,
forward-only command constraint and ordinary collision projection remain.
Actual controller references and correction events are recorded on
/navigation/controller_reference and /navigation/map_correction by both field
entry points.

The field Smac Lattice profile tries a complete start-turn / straight-forward /
goal-turn connection up to 120 m. Its entire body sweep is checked at 25 mm
translation and 0.02 rad rotation intervals with continuous heading. A blocked
connection falls back to the existing lattice A* search; no later partial
analytic shortcut is forced. The patch series is in patches/smac_source.json.
Regression evidence: runs/nav17_validated_fix_20261117/REPORT.zh.md.
'''
prepare(rel,( (R/rel).read_text()+note).encode())
for rel,v in changes.items():write(R/rel,v['data'])
audit={rel:{k:v for k,v in d.items() if k!='data'} for rel,d in changes.items()}
write(A/'applied_manifest.json',(json.dumps(audit,indent=2)+'\n').encode());os.sync()
print(json.dumps({'applied_files':len(changes),'manifest':str(A/'applied_manifest.json')},indent=2))
