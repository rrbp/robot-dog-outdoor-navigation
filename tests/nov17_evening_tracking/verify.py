from pathlib import Path
import os,json,math,copy,subprocess,sys
import numpy as np,yaml
assert os.environ.get('ROS_DOMAIN_ID')=='197' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
ROOT=Path('/home/zhaolab/outdoor_navigation');O=ROOT/'runs/nov17_evening_review_20261117/tracking';S=ROOT/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c'
PARAM=yaml.safe_load((S/'nav2_runtime_parameters.yaml').read_text())['/controller_server']['ros__parameters']
def config(tag):
 p=copy.deepcopy(PARAM);p.update({'goal_checker.xy_goal_tolerance':.25,'goal_checker.yaw_goal_tolerance':.25,'goal_checker.stateful':False})
 cm={'plugins':['inflation_layer'],'inflation_layer.plugin':'nav2_costmap_2d::InflationLayer','rolling_window':False,'global_frame':'nav_odom','robot_base_frame':'nav_base','resolution':.05,'footprint':'[[.20,.145],[.20,-.145],[-.35,-.145],[-.35,.145]]','footprint_padding':.05}
 f=O/(tag+'.yaml');f.write_text(yaml.safe_dump({'native_nav17':{'ros__parameters':p},'/audit_costmap/audit_costmap':{'ros__parameters':cm}}));return f
class Native:
 def __init__(self,variant,tag):
  self.tag=tag;self.log=(O/(tag+'.log')).open('w');self.p=subprocess.Popen([str(O/'build'/variant),'--ros-args','--params-file',str(config(tag))],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1,env=dict(os.environ,REFERENCE_AUDIT=str(O/(tag+'_reference.jsonl'))))
 def call(self,t,pose,vel,grid,path,shift=(0,0,0)):
  self.p.stdin.write(' '.join(map(str,[t,*pose,*vel,*[grid[k] for k in ['nx','ny','res','ox','oy','file']],len(path),*shift]))+'\n')
  for r in path:self.p.stdin.write(' '.join(map(str,r))+'\n')
  self.p.stdin.flush()
  while True:
   line=self.p.stdout.readline()
   if not line:raise RuntimeError('exited '+str(self.p.poll()))
   if line.startswith(('OUTPUT','ERROR','DONE')):break
  if line.startswith('OUTPUT'):return np.array(list(map(float,line.split()[2:5]))),None,False
  return np.zeros(3),line.strip() if line.startswith('ERROR') else None,line.startswith('DONE')
 def close(self):self.p.stdin.close();self.p.wait(timeout=15);self.log.close()
def at(rows,t):return rows[max(0,np.searchsorted([r[0] for r in rows],t,side='right')-1)][1]
def inv(p):
 c,s=math.cos(p[2]),math.sin(p[2]);return [-c*p[0]-s*p[1],s*p[0]-c*p[1],-p[2]]
def recorded(label):
 d=json.loads((O/(label+'.json')).read_text());plans=d['/plan_smoothed'];result=[]
 for idx,(t,plan) in enumerate(plans):
  if idx==0:continue
  pp=plan['points'];rot=math.hypot(pp[1][0]-pp[0][0],pp[1][1]-pp[0][1])<1e-5 and abs(pp[1][2]-pp[0][2])>1e-5
  if not rot:continue
  for variant in ['baseline','candidate']:
   tag=variant+'_'+label+'_'+str(idx);native=Native(variant,tag);rows=[];errors=[]
   try:
    for k,ts in enumerate(np.arange(t-.10,min(t+2.,plans[idx+1][0] if idx+1<len(plans) else t+2.),.05)):
     od=at(d['/navigation/odom'],ts);grid=at(d['/local_costmap/costmap_raw'],ts);tf=inv(at(d['/tf'],ts)[0]);path=plans[idx-1][1]['points'] if k==0 else (pp if k==2 else [])
     cmd,err,done=native.call(ts-t+1,od[:3],od[3:],grid,path,tf);rows.append([ts,*od,*cmd])
     if err:errors.append([ts,err])
   finally:native.close()
   a=np.array(rows);np.save(O/(tag+'.npy'),a);post=a[a[:,0]>=t-.001];info={'tag':tag,'t':t,'frames':len(post),'zero_vx':int(sum(abs(post[:,7])<1e-8)),'errors':errors,'initial_speed':float(post[0,7]),'mean_cmd_vx':float(np.mean(post[:,7])),'connected':'joined continuously' in (O/(tag+'.log')).read_text()};result.append(info);print(json.dumps(info),flush=True)
 (O/(label+'_native_replay.json')).write_text(json.dumps(result,indent=2));return result
def route(start,goal):
 x,y,yaw=start;gx,gy,gh=goal;h=math.atan2(gy-y,gx-x);ang=lambda a:math.atan2(math.sin(a),math.cos(a));p=[]
 for u in np.linspace(0,1,max(2,int(abs(ang(h-yaw))/.025)+1)):p.append([x,y,yaw+u*ang(h-yaw)])
 for u in np.linspace(0,1,max(2,int(math.hypot(gx-x,gy-y)/.025)+1))[1:]:p.append([x+(gx-x)*u,y+(gy-y)*u,h])
 for u in np.linspace(0,1,max(2,int(abs(ang(gh-h))/.025)+1))[1:]:p.append([gx,gy,h+u*ang(gh-h)])
 return p
def synthetic(variant,case):
 tag=variant+'_'+case;native=Native(variant,tag);g=np.zeros((400,400),np.uint8);goal=np.array([8.,0.,0.]);pose=np.zeros(3);vel=np.zeros(3);sent=np.zeros(3);queue=[];rows=[];errors=[];done=False;replans=0;pending=None;path=route(pose,goal);switched=False
 if case=='blocked':g[157:164,186:190]=254
 if case=='terminal':goal=np.array([4.,0.,math.pi/2]);path=route(pose,goal)
 if case=='opposite':goal=np.array([-3.,0.,math.pi]);path=route(pose,goal)
 gridfile=O/(tag+'_grid.bin');g.tofile(gridfile);grid={'file':str(gridfile),'nx':400,'ny':400,'res':.05,'ox':-8.,'oy':-8.}
 try:
  for k in range(1200):
   t=k*.05
   if t>=3 and not switched and case not in ['terminal','opposite','unchanged']:
    old=pose.copy();old[0]-=.11;goal=np.array([7.,2. if case!='right' else -2.,.35 if case!='right' else -.35]);path=route(old,goal);switched=True
   if pending is not None and t>=pending:path=route(pose,goal);pending=None;replans+=1
   if pending is None:cmd,err,done=native.call(t,pose,vel,grid,path);path=[]
   else:cmd=np.zeros(3);err=None
   if err:
    errors.append([t,err]);cmd=np.zeros(3)
    if 'Replacement pivot' in err and replans<3:pending=t+2.
   sent+=np.clip(cmd-sent,[-.8*.05,-.8*.05,-1.*.05],[.5*.05,.5*.05,1.*.05]);queue.append(sent.copy());applied=queue[max(0,len(queue)-3)];vel+=(applied*np.array([.56,1.,1.])-vel)*(1-np.exp(-.05/np.array([.15,.15,.10])));c,s=math.cos(pose[2]),math.sin(pose[2]);pose[:2]+=.05*np.array([c*vel[0]-s*vel[1],s*vel[0]+c*vel[1]]);pose[2]+=.05*vel[2];rows.append([t,*pose,*vel,*cmd,*sent])
   if done or len(errors)>40:break
 finally:native.close()
 a=np.array(rows);np.save(O/(tag+'.npy'),a);post=a[(a[:,0]>=3)&(a[:,0]<10)];info={'tag':tag,'done':done,'errors':errors,'replans':replans,'time':float(a[-1,0]),'position_error':float(np.linalg.norm(pose[:2]-goal[:2])),'zero_vx_seconds_3_10':float(sum(abs(post[:,7])<1e-8)*.05),'reverse':float(np.min(a[:,7])),'sideways':float(np.max(abs(a[:,8]))),'max_wz':float(np.max(abs(a[:,9]))),'connected':'joined continuously' in (O/(tag+'.log')).read_text()};(O/(tag+'.json')).write_text(json.dumps(info,indent=2));print(json.dumps(info),flush=True);return info
if __name__=='__main__':
 if sys.argv[1]=='recorded':
  for label in ['1726','1731','1736']:recorded(label)
 if sys.argv[1]=='synthetic':
  result=[synthetic(v,c) for c in ['left','right','blocked','terminal','opposite','unchanged'] for v in ['baseline','candidate']];(O/'synthetic.json').write_text(json.dumps(result,indent=2))
