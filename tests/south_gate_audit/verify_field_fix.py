import json,math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
root=Path('runs/field_navigation_fix');audit=Path('runs/south_gate_audit')
names=['clear','first_obstacle','second_obstacle','dynamic_obstacle','blocked_then_clear','goal_change','controller_recovery','cancel_goal']
summary={}
for name in names:
 d=json.load(open(root/name/'result.json'));tr=np.array(d['trace']);goal=d['goal']
 yaw=Rotation.from_quat(goal[3:]).as_euler('xyz')[2]
 reasons=[{'t':round(t,3),**e} for t,e in d['decisions'] if e['decision']=='replan']
 m={'status':d['action_status'],'duration_s':tr[-1,0],'candidate_paths':len(d['plans']),
    'goal_xy_error_m':math.dist(d['endpoint'][:2],goal[:2]),
    'goal_yaw_error_rad':abs(math.atan2(math.sin(d['endpoint'][2]-yaw),math.cos(d['endpoint'][2]-yaw))),
    'settled_velocity':d.get('settled_velocity'),'replan_events':reasons,
    'local_costmap_max_nonzero':max([v for _,topic,v in d['costmaps'] if 'local' in topic],default=0)}
 assert d['action_status']==(5 if name=='cancel_goal' else 4),(name,d['action_status'])
 if name!='cancel_goal':
  assert m['goal_xy_error_m']<.25 and m['goal_yaw_error_rad']<.25,(name,m)
 assert 'settled_velocity' in d,(name,'post-result capture missing')
 assert max(abs(v) for v in d['settled_velocity'])<1e-6,(name,'nonzero after result')
 if 'runtime_parameters' in d:
  for target in ['/local_costmap/local_costmap','/global_costmap/global_costmap']:
   assert d['runtime_parameters'][target]['obstacle_layer.min_obstacle_height']==-10.
  assert d['runtime_parameters']['/bt_navigator']['default_cancel_timeout']==1000
  assert d['runtime_parameters']['/collision_monitor']['polygons']==['FootprintApproach']
 if name in ['clear','first_obstacle','second_obstacle']:
  assert len(d['plans'])==1,(name,'unneeded replacement')
 if name=='clear':
  path=np.array(d['plans'][0][1])
  # Exact distance to piecewise-linear segments, not nearest sampled vertices.
  delta=path[1:]-path[:-1];norm=(delta*delta).sum(1);errors=[]
  for x,y in tr[:,1:3]:
   off=np.array([x,y])-path[:-1]
   a=np.clip((off*delta).sum(1)/np.maximum(norm,1e-15),0,1)
   errors.append(np.linalg.norm(off-a[:,None]*delta,axis=1).min())
  m['reference_error_max_m']=max(errors);m['reference_error_p95_m']=float(np.quantile(errors,.95))
  assert m['reference_error_max_m']<.3
 if name in ['first_obstacle','second_obstacle','dynamic_obstacle']:
  second=name=='second_obstacle';key='48.6' if second else '69.74';stem='second' if second else 'first'
  original=json.load(open(audit/(stem+'.json')));meta=next(c for c in original['cloud_meta'] if str(c[0])==key)
  cloud=np.load(audit/(stem+'.npz'))['cloud_'+key]
  world=Rotation.from_quat(meta[6:10]).apply(cloud)+np.array(meta[3:6])
  tree=cKDTree(world[:,:2]);clearances=[];inside_counts=[]
  for row in tr:
   if name=='dynamic_obstacle' and row[0]<2:continue
   xy=row[1:3];ang=row[3];ids=tree.query_ball_point(xy,1.)
   if not ids:continue
   diff=world[ids,:2]-xy;c,s=math.cos(ang),math.sin(ang)
   body=diff@np.array([[c,-s],[s,c]])
   residual=np.abs(body)-np.array([.41,.27])
   inside_counts.append(int(np.all(residual<=0,axis=1).sum()))
   clearances.append(float(np.linalg.norm(np.maximum(residual,0),axis=1).min()))
  m['min_recorded_point_to_padded_footprint_m']=min(clearances,default=None)
  m['max_points_inside_padded_footprint']=max(inside_counts,default=0)
  assert m['max_points_inside_padded_footprint']==0,(name,m)
  assert m['local_costmap_max_nonzero']>0
 if name=='dynamic_obstacle':
  assert any(e['reason']=='path_blocked' for e in reasons)
  assert len(d['plans'])==2
 if name=='goal_change':
  assert len([e for e in reasons if e['reason']=='goal_changed'])==2
  assert d['previous_goal_status'] in [5,6]
 if name=='controller_recovery':
  assert any(e['reason']=='controller_or_planning_recovery' for e in reasons)
  assert 'Failed to make progress' in (root/name/'stack.log').read_text()
 if name=='blocked_then_clear':
  stopped=tr[(tr[:,0]>8)&(tr[:,0]<11),4:7]
  assert len(stopped) and abs(stopped).max()<1e-6
  wall_y=d['start'][1]-4
  # Body projection toward the wall must remain clear until removal.
  before=tr[(tr[:,0]>2)&(tr[:,0]<12)]
  gap=before[:,2]-(.41*np.abs(np.sin(before[:,3]))+.27*np.abs(np.cos(before[:,3])))-wall_y
  m['minimum_body_gap_before_wall_removed_m']=float(gap.min())
  assert gap.min()>0,(name,'crossed wall',gap.min())
  cm=np.array([[t,v] for t,topic,v in d['costmaps'] if 'local' in topic])
  m['costmap_nonzero_peak_before_removal']=float(cm[cm[:,0]<12,1].max())
  m['costmap_nonzero_min_after_clearing']=float(cm[(cm[:,0]>14)&(cm[:,0]<20),1].min())
  assert m['costmap_nonzero_peak_before_removal']>0 and m['costmap_nonzero_min_after_clearing']==0
  log=(root/name/'stack.log').read_text()
  assert 'Failed to get result' not in log and 'Failed to cancel action' not in log
 if name=='cancel_goal':
  assert d['cancel_accepted']
  m['cancel_result_delay_s']=d['result_time']-d['cancel_time']
 summary[name]=m
(root/'verification.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
print('PASS: all navigation scenario assertions')
