import json,math,numpy as np,datetime,collections
from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation/runs/nav_review_20261117_11');O=R/'stalls'
D=json.loads((R/'start_bias/paths_tf.json').read_text());S=json.loads((O/'small_topics.json').read_text())
def yaw(q):x,y,z,w=q;return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def angle(a):return math.atan2(math.sin(a),math.cos(a))
def at(rows,t):return rows[max(0,np.searchsorted([r[0] for r in rows],t,side='right')-1)]
def wall(t):return datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).strftime('%H:%M:%S.%f')[:-3]
TF={}
for v in D['/tf']:TF.setdefault((v[2],v[3]),[]).append(v)
def pose(t):
 a=at(TF['map','nav_odom'],t);b=at(TF['nav_odom','nav_base'],t);th=yaw(a[7:11]);c,s=math.cos(th),math.sin(th)
 return np.array([a[4]+c*b[4]-s*b[5],a[5]+s*b[4]+c*b[5],angle(th+yaw(b[7:11]))])
ph=S['/navigation/execution'];out=[]
for row in D['/plan_smoothed']:
 t,stamp,frame,pp=row;P=np.array(pp)
 if len(P)<2:continue
 firstpivot=np.linalg.norm(P[1,:2]-P[0,:2])<1e-5 and abs(angle(P[1,3]-P[0,3]))>1e-5
 if not firstpivot:continue
 p=pose(t);pl=[r for r in ph if r[0]<t and r[1]['phase']=='PLANNING'];planning=pl[-1][0] if pl else t;ps=pose(planning)
 diag=[(tt,v) for tt,v in S['/navigation/controller_diagnostics'] if t<=tt<t+.25]
 err=dict(time=wall(t),t=t,path_frame=frame,path_stamp=stamp,planning_start=wall(planning),duration_s=t-planning,first_pivot=P[0].tolist(),map_pose_at_planning=ps.tolist(),map_pose_at_delivery=p.tolist(),distance_to_pivot_at_planning_m=float(np.linalg.norm(ps[:2]-P[0,:2])),distance_to_pivot_at_delivery_m=float(np.linalg.norm(p[:2]-P[0,:2])),planning_robot_displacement_m=float(np.linalg.norm(p[:2]-ps[:2])),command_at_delivery=at(S['/grid_nav/cmd_vel'],t)[1],navodom_at_delivery=at(S['/navigation/odom'],t)[1],diagnostics_next_250ms=diag)
 out.append(err)
(O/'transition_audit.json').write_text(json.dumps(out,indent=2))
for x in out:print(json.dumps({k:v for k,v in x.items() if k not in ['navodom_at_delivery','diagnostics_next_250ms']}))
for a,b,label in [(1794885245,1794885453,'task1'),(1794885491,1794885574,'task2')]:
 rows=[v for t,v in S['/dog/base_state'] if a<=t<=b]
 print(label, 'BASE',len(rows), 'faults',dict(collections.Counter(v['fault'] for v in rows)), 'connected',dict(collections.Counter(v['connected'] for v in rows)),'armed',dict(collections.Counter(v['armed'] for v in rows)),'ready',dict(collections.Counter(v['ready'] for v in rows)),'incontrol',dict(collections.Counter(v['in_control'] for v in rows)))
 print(label,'MODES',dict(collections.Counter(v['phase'] for t,v in S['/dog/control_mode'] if a<=t<=b)))
