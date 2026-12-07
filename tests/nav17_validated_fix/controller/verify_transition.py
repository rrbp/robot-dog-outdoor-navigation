"""Verify native outputs and actually published references; never run a robot."""
import hashlib,json,math,os
from pathlib import Path
import numpy as np
O=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_controller')
EXPECTED='27da05ea881d7b2fa52b502f912cc835e384ac62a493e80dd7cd8ab878f53759'
checks=[]
def check(name, passed, **details):
    checks.append(dict(name=name,passed=bool(passed),**details))
def read(tag):
    f=O/(tag+'.json');a=O/(tag+'.npy')
    assert f.stat().st_size and a.stat().st_size
    r=json.loads(f.read_text());v=np.load(a)
    assert len(v)>0 and np.isfinite(v).all()
    return r,v
def audit(tag):
    f=O/(tag+'_reference.jsonl');assert f.stat().st_size
    rows=[json.loads(l) for l in f.read_text().splitlines() if l]
    return [np.array(r['points']) for r in rows if r['topic'].endswith('controller_reference')],[r['data'] for r in rows if r['topic'].endswith('map_correction')]
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
sha=hashlib.sha256((O/'forward_segment_controller_transition.cpp').read_bytes()).hexdigest()
check('frozen_source_sha',sha==EXPECTED,sha256=sha)
scenarios=['shift_left','shift_right','shift_corridor_left','shift_corridor_right','shift_goal_left','shift_goal_right','pivot_shift_left','pivot_shift_right','continuous_tf_real']
metrics={}
for s in scenarios:
    r,a=read('transition_'+s);refs,events=audit('transition_'+s);metrics[s]=r
    check(s+'_arrival',r['done'] and not r['collision'] and r['position_error_m']<=.25 and r['yaw_error_rad']<=.25,position_error_m=r['position_error_m'],yaw_error_rad=r['yaw_error_rad'],duration_s=r['duration_s'])
    check(s+'_single_new_reference',len(events)==1 and len(refs)>=2,event_count=len(events),reference_count=len(refs))
    if len(events)!=1 or len(refs)<2:continue
    e=events[0];old,new=refs[-2:];n=e['connector_samples'];j=e['join_index'];tx,ty,th=e['new_map_to_local'];px,py,h=e['body_pose'];c,si=math.cos(th),math.sin(th)
    body_map=np.array([c*(px-tx)+si*(py-ty),-si*(px-tx)+c*(py-ty),wrap(h-th)])
    first_error=float(np.max(abs(new[0]-body_map)));join_error=float(np.max(abs(new[n-1]-old[j])))
    tail=old[j+1:];same_tail=new[n:].shape==tail.shape and np.allclose(new[n:],tail,rtol=0,atol=1e-9)
    spacing=float(np.linalg.norm(np.diff(new[:n,:2],axis=0),axis=1).max())
    check(s+'_reference_geometry',first_error<1e-9 and join_error<1e-9 and spacing<=.025+1e-9 and same_tail and np.allclose(new[-1],old[-1],atol=1e-9,rtol=0),initial_body_pose_error=first_error,join_error=join_error,max_connector_spacing_m=spacing,unchanged_tail=bool(same_tail),unchanged_goal=new[-1].tolist())
    check(s+'_forward_only',r['vy_command_max']==0 and np.min(a[:,7])>=0)
    if s.startswith('shift_corridor'):check(s+'_body_clearance',r['minimum_body_clearance_m']>0,clearance_m=r['minimum_body_clearance_m'])
for s in ['shift_blocked_left','shift_blocked_right']:
    r,a=read('transition_'+s);refs,events=audit('transition_'+s);grid=np.fromfile(O/('transition_'+s+'_grid.bin'),np.uint8)
    check(s+'_occupied_fixture',np.count_nonzero(grid==254)>0,occupied_cells=int(np.count_nonzero(grid==254)))
    check(s+'_persistent_real_collision_rejection',not r['done'] and not r['collision'] and r['minimum_body_clearance_m']>0 and len(r['errors'])==61 and all('connector body footprint overlaps obstacle' in x['text'] for x in r['errors']) and len(events)==0 and len(refs)==1,error_count=len(r['errors']),minimum_body_clearance_m=r['minimum_body_clearance_m'],new_reference_count=len(refs)-1)
for s in ['curve_open','curve_obstacle','curve_sharp_obstacle']:
    b,ba=read('combined_'+s);r,a=read('transition_'+s)
    same=a.shape==ba.shape and np.allclose(a,ba,atol=1e-11,rtol=0)
    log=(O/('transition_'+s+'.log')).read_text()
    check(s+'_unchanged_native_tracking',same and 'Map correction connection:' not in log,max_abs_difference=float(abs(a-ba).max()) if a.shape==ba.shape else None,baseline_collision=b['collision'],candidate_collision=r['collision'])
seq=np.array(json.loads((O/'transition_continuous_tf_real_tf.json').read_text()))
check('continuous_tf_no_per_frame_reset',len(seq)==409 and len(audit('transition_continuous_tf_real')[1])==1,tf_samples=len(seq),distinct_tf_values=int(len(np.unique(seq[:,1:],axis=0))),accepted_connectors=len(audit('transition_continuous_tf_real')[1]))
comparison={}
for s in ['shift_left','shift_right','continuous_tf_real','curve_open','curve_obstacle','curve_sharp_obstacle']:
    b,_=read('combined_'+s);r,_=read('transition_'+s)
    keys=['duration_s','done','collision','wz_peak','max_delta_wz_command','heading_error_while_forward_max_deg','wz_reversals_gt08','original_path_rms_m','map_shift']
    comparison[s]={'pivot_only':{k:b.get(k) for k in keys},'pivot_plus_tf_transition':{k:r.get(k) for k in keys}}
out=dict(source_sha256=sha,all_passed=all(x['passed'] for x in checks),checks=checks,comparison=comparison,scope='Actual native controller and RPP with synthetic base; actual recorded continuous TF is used in one scenario. No physical robot motion. Curve obstacle cases retain identical existing controller-only overlap and require full collision-monitor test separately.')
f=O/'transition_verification.json'
with f.open('w') as stream:json.dump(out,stream,indent=2);stream.flush();os.fsync(stream.fileno())
os.sync()
print(json.dumps({'all_passed':out['all_passed'],'check_count':len(checks),'failed':[x for x in checks if not x['passed']],'output':str(f)},indent=2))
raise SystemExit(0 if out['all_passed'] else 1)
