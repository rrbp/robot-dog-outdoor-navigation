from pathlib import Path
import json,math,os,subprocess,sys
import numpy as np,yaml,cv2
from scipy.spatial.transform import Rotation
assert os.environ['ROS_DOMAIN_ID']=='196' and os.environ['ROS_LOCALHOST_ONLY']=='1'
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes';N=O/'resolution_ab';N.mkdir(exist_ok=True)
frames=json.loads((S/'frames.json').read_text());params=yaml.safe_load((R/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c/nav2_runtime_parameters.yaml').read_text());pcfg=next(v['ros__parameters']for k,v in params.items()if k.endswith('planner_server'));pcfg={k:v for k,v in pcfg.items()if k.startswith('GridBased.')}
goalnp=np.load(S/'03_plan.npy')[-1];goal=[*goalnp[:2],2*math.atan2(goalnp[2],goalnp[3])]
staticpath=next((R/'maps').glob('1511*/nav_grid.yaml'));staticmeta=yaml.safe_load(staticpath.read_text());im=np.flipud(cv2.imread(str(staticpath.parent/staticmeta['image']),0));occ=(255-im)/255.;static=np.where(occ>staticmeta['occupied_thresh'],254,np.where(occ<staticmeta['free_thresh'],0,255)).astype(np.uint8)
def M(row):
 a=np.eye(4);a[:3,:3]=Rotation.from_quat(row[7:11]).as_matrix();a[:3,3]=row[4:7];return a
def tf(r,a,b,t):return M(min([x for x in r['transforms']if x[2:4]==[a,b]],key=lambda x:abs(x[1]-t)))
results=[]
for factor in [1,3,6]:
 res=.3/factor;lat=json.loads(Path(pcfg['GridBased.lattice_filepath']).read_text());lat['lattice_metadata']['grid_resolution']=res;latpath=N/f'lattice_{factor}.json';latpath.write_text(json.dumps(lat));pp=dict(pcfg);pp['GridBased.lattice_filepath']=str(latpath)
 for r in frames:
  if r['index'] not in [2,4,6,7,8]:continue
  grid=static.repeat(factor,0).repeat(factor,1);ox,oy=staticmeta['origin'][:2];lidar=tf(r,'map','nav_lidar',r['target_time'])[:3,3];cloudmeta=[]
  for tp in ['/navigation/planar_terrain','/navigation/planar_obstacles']:
   m=r['topics'][tp];p=np.load(S/m['file']);tr=tf(r,'map','nav_odom',m['stamp']);p=p@tr[:3,:3].T+tr[:3,3]
   if tp.endswith('obstacles'):
    dist=np.linalg.norm(p-lidar,axis=1);p=p[(dist>=.4)&(dist<=6.)]
   cells=np.floor((p[:,:2]-[ox,oy])/res).astype(int);mask=(cells[:,0]>=0)&(cells[:,0]<grid.shape[1])&(cells[:,1]>=0)&(cells[:,1]<grid.shape[0]);cells=cells[mask];grid[cells[:,1],cells[:,0]]=254;cloudmeta.append({'topic':tp,'points':len(p),'stamp':m['stamp'],'receive':m['receive']})
  prefix=N/f'{r["index"]}_{factor}';rawfile=prefix.with_suffix('.raw');grid.tofile(rawfile)
  cm=dict(global_frame='map',robot_base_frame='nav_base',rolling_window=False,plugins=['inflation_layer'],footprint='[[0.20,0.145],[0.20,-0.145],[-0.35,-0.145],[-0.35,0.145]]',footprint_padding=.05,resolution=float(res),width=int(math.ceil(grid.shape[1]*res)),height=int(math.ceil(grid.shape[0]*res)))
  cm.update({'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','inflation_layer.inflation_radius':.1,'inflation_layer.cost_scaling_factor':3.})
  param=prefix.with_suffix('.yaml');param.write_text(yaml.safe_dump({'nav17_planner':{'ros__parameters':pp},'/planner_audit_costmap/planner_audit_costmap':{'ros__parameters':cm}}));start=r['map_pose'];inp=f'{grid.shape[1]} {grid.shape[0]} {res} {ox} {oy} {rawfile} {prefix}\n'+' '.join(map(str,start+goal))+'\n'
  proc=subprocess.run([str(R/'runs/nov16_current_recheck_20261117/planner/build/planner_native'),'--ros-args','--params-file',str(param)],input=inp,text=True,capture_output=True,timeout=45);prefix.with_suffix('.log').write_text(proc.stdout+proc.stderr)
  item={'index':r['index'],'res':res,'factor':factor,'start':start,'goal':goal,'outcome':[x for x in proc.stdout.splitlines()if x.startswith(('RESULT','FAILED','CHECK'))],'returncode':proc.returncode,'clouds':cloudmeta,'shape':list(grid.shape),'origin':[ox,oy]};results.append(item);print(json.dumps(item),flush=True);(N/'results.json').write_text(json.dumps(results,indent=2))
