import json,math,os
from pathlib import Path
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/tight_curve_cm');reports={}
for label in ['baseline','candidate']:
 d=json.loads((R/label/'samples.json').read_text());r=json.loads((R/label/'report.json').read_text());a=np.array(d['states']);cells=np.load(R/label/'obstacle_cells.npy');depth=[];pointinside=[]
 for row in a:
  t,x,y,h=row[:4];c,s=math.cos(h),math.sin(h);u=np.array([c,s]);v=np.array([-s,c]);q=cells-([x,y]-.075*u)
  margins=np.column_stack([.325+.025*(abs(c)+abs(s))-abs(q@u),.195+.025*(abs(c)+abs(s))-abs(q@v),.325*abs(c)+.195*abs(s)+.025-abs(q[:,0]),.325*abs(s)+.195*abs(c)+.025-abs(q[:,1])]);penetration=np.min(margins,axis=1);depth.append(max(0.,float(penetration.max())))
  pointinside.append(int(np.sum((abs(q@u)<=.325)&(abs(q@v)<=.195))))
 depth=np.array(depth);hit=depth>1e-10;moving=np.hypot(a[:,4],a[:,5])>.02;final=np.array(d['commands']['/grid_nav/cmd_vel']);raw=np.array(d['commands']['/cmd_vel_nav']);active=final[np.hypot(final[:,1],final[:,2])+abs(final[:,3])>1e-7]
 firstidx=np.flatnonzero(hit)[0]if np.any(hit)else None
 prediction={}
 if firstidx is not None:
  p=a[firstidx,1:4].copy();cmd=a[firstidx,7:10];cnt=[]
  for i in range(25):
   c,s=math.cos(p[2]),math.sin(p[2]);u=np.array([c,s]);v=np.array([-s,c]);q=cells-(p[:2]-.075*u);cnt.append(int(np.sum((abs(q@u)<=.325)&(abs(q@v)<=.195))))
   p[:2]+=.05*np.array([c*cmd[0]-s*cmd[1],s*cmd[0]+c*cmd[1]]);p[2]+=.05*cmd[2]
  prediction={'at_first_cell_overlap_max_raw_cloud_points_predicted_in_body_1p2s':max(cnt),'first_current_cloud_points':cnt[0],'sent':cmd.tolist(),'measured':a[firstidx,4:7].tolist(),'sent_turn_radius_m':float(cmd[0]/cmd[2]),'measured_turn_radius_m':float(a[firstidx,4]/a[firstidx,6])}
 modes={}
 for t,z in d['diagnostics']:modes[z.get('mode')]=modes.get(z.get('mode'),0)+1
 report={'max_grid_penetration_m':float(depth.max()),'moving_grid_overlap_frames':int(np.sum(hit&moving)),'stopped_grid_overlap_frames':int(np.sum(hit&~moving)),'all_grid_overlap_frames':int(np.sum(hit)),'physical_circle_min_clearance_m':float(a[:,11].min()),'maximum_cloud_points_inside_current_body':max(pointinside),'last_nonzero_output_after_goal_s':float(active[-1,0]-r['action_start_s']),'last_moving_after_goal_s':float(a[np.flatnonzero(moving)[-1],0]-r['action_start_s']),'final_output':final[-1].tolist(),'first_overlap_after_goal_s':float(a[firstidx,0]-r['action_start_s'])if firstidx is not None else None,'mode_counts':modes,'prediction':prediction,'raw_first15':(raw[:15]-[r['action_start_s'],0,0,0]).tolist()}
 reports[label]=report
np.set_printoptions(precision=6)
(R/'comparison.json').write_text(json.dumps(reports,indent=2));os.sync();print(json.dumps(reports,indent=2))
