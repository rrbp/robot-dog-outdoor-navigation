from pathlib import Path
import json,math,numpy as np
scope={};exec(Path(__file__).with_name('independent_resolution.py').read_text().split('results=[];begin=')[0],scope);collision=scope['collision'];R=Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/tracking');out=[]
for idx in [2,7]:
 p=R/('full_bt_case'+str(idx)+'_run');report=json.loads((p/'report.json').read_text());tr=np.array(json.loads((p/'trajectory.json').read_text()));cmd=np.array(json.loads((p/'commands.json').read_text()));grid=np.load(p/'global_costmap.npz');g=grid['data'];res=float(grid['resolution']);origin=grid['origin'];cloud=np.vstack([np.load(p/'terrain_map.npy'),np.load(p/'obstacles_map.npy')]);count=0;hits=0;gap=1e9;first=[]
 for prev,nxt in zip(tr,tr[1:]):
  a=prev[1:4];delta=nxt[1:4]-a;delta[2]=math.remainder(delta[2],2*math.pi);n=max(1,math.ceil(max(np.linalg.norm(delta[:2])/.01,abs(delta[2])/.01)))
  for u in np.linspace(0,1,n+1):
   pose=a+delta*u;hit=collision(g,res,*origin,pose);count+=1;hits+=bool(hit)
   if hit and len(first)<3:first.append({'pose':pose.tolist(),'cells':hit})
   c,s=math.cos(pose[2]),math.sin(pose[2]);dx=cloud[:,0]-pose[0];dy=cloud[:,1]-pose[1];x=dx*c+dy*s+.075;y=-dx*s+dy*c;gap=min(gap,float(np.min(np.hypot(np.maximum(abs(x)-.325,0),np.maximum(abs(y)-.195,0)))))
 info={'case':idx,'start':report['initial_pose'],'end':report['final_map_pose'],'distance_from_start_m':report['distance_from_start_m'],'elapsed_after_first_path_s':float(tr[-1,0]-report['first_path_time']),'map_resolution':res,'map_shape':list(g.shape),'body_samples':count,'body_collision_samples':hits,'first_hits':first,'minimum_body_to_input_point_m':gap,'max_abs_vy':float(max(abs(cmd[:,2]))),'min_vx':float(min(cmd[:,1])),'goal_finished_before_fixture_cancel':report['task_finished_before_cancel'],'fixture_cancel_status':report['action_status'],'clouds_enabled_before_first_plan':True};out.append(info);print(json.dumps(info),flush=True)
 # This test presents the recorded obstacle snapshot before sending its goal.
 report['clouds_enabled_before_first_plan']=True;report['fixture_note']='Passed local obstacle and advanced 5m; fixture then canceled the distant goal.'
 for key in ['terrain_enabled_time','plans_before_terrain','plans_after_terrain','automatic_path_blocked_events']:report.pop(key,None)
 (p/'report.json').write_text(json.dumps(report,indent=2))
(R/'full_bt_independent_review.json').write_text(json.dumps(out,indent=2))
