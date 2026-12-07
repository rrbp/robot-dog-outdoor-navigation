from verify import *
def collision(pose,grid):
 g=np.fromfile(grid['file'],np.uint8).reshape(grid['ny'],grid['nx']);iy,ix=np.where((g==254)|(g==255));res=grid['res'];cells=np.column_stack([grid['ox']+(ix+.5)*res,grid['oy']+(iy+.5)*res]);x,y,h=pose;c,s=math.cos(h),math.sin(h);cx=x-.075*c;cy=y-.075*s;d=cells-[cx,cy];hx,hy,r=.325,.195,res*.5;ac,ass=abs(c),abs(s);u=d[:,0]*c+d[:,1]*s;v=-d[:,0]*s+d[:,1]*c
 return bool(np.any((abs(d[:,0])<=hx*ac+hy*ass+r)&(abs(d[:,1])<=hx*ass+hy*ac+r)&(abs(u)<=hx+r*(ac+ass))&(abs(v)<=hy+r*(ac+ass))))
result=[]
for label,indexes in [('1731',[1,4,6,11]),('1736',[1])]:
 d=json.loads((O/(label+'.json')).read_text())
 for idx in indexes:
  ts,plan=d['/plan_smoothed'][idx];od=at(d['/navigation/odom'],ts);grid=at(d['/local_costmap/costmap_raw'],ts);tf=inv(at(d['/tf'],ts)[0]);old=d['/plan_smoothed'][idx-1][1]['points'];path=plan['points']
  for variant in ['baseline','candidate']:
   tag=variant+'_closed_'+label+'_'+str(idx);native=Native(variant,tag);pose=np.array(od[:3]);vel=np.array(od[3:]);sent=np.array(at(d['/cmd_vel_smoothed'],ts));queue=[sent.copy()]*3;errors=[];rows=[];hits=0
   try:
    native.call(0,pose,vel,grid,old,tf)
    for k in range(60):
     t=k*.05;cmd,err,done=native.call(t+.05,pose,vel,grid,path if k==0 else [],tf)
     if err:errors.append([t,err]);cmd=np.zeros(3)
     sent+=np.clip(cmd-sent,[-.8*.05,-.8*.05,-1.*.05],[.5*.05,.5*.05,1.*.05]);queue.append(sent.copy());applied=queue[-3];vel+=(applied*np.array([.56,1.,1.])-vel)*(1-np.exp(-.05/np.array([.15,.15,.10])));c,s=math.cos(pose[2]),math.sin(pose[2]);pose[:2]+=.05*np.array([c*vel[0]-s*vel[1],s*vel[0]+c*vel[1]]);pose[2]+=.05*vel[2];hits+=collision(pose,grid);rows.append([t,*pose,*vel,*cmd,*sent])
   finally:native.close()
   a=np.array(rows);np.save(O/(tag+'.npy'),a);info={'tag':tag,'recorded_time':ts,'zero_vx_s':float(sum(abs(a[:,7])<1e-8)*.05),'errors':errors,'collision_poses':hits,'connected':'joined continuously' in (O/(tag+'.log')).read_text(),'progress_m':float(np.linalg.norm(pose[:2]-od[:2]))};result.append(info);print(json.dumps(info),flush=True)
(O/'closed_recorded.json').write_text(json.dumps(result,indent=2))
