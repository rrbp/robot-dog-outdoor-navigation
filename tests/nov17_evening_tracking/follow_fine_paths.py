from verify import *
scope={};exec(Path(__file__).with_name('independent_resolution.py').read_text().split('results=[];begin=')[0],scope);collision=scope['collision'];R=ROOT/'runs/nov17_evening_review_20261117/obstacles/resolution_ab';out=[]
for item in json.loads((R/'results.json').read_text()):
 if item['factor']!=3:continue
 idx=item['index'];tag='candidate_finepath_'+str(idx);path=np.loadtxt(R/(str(idx)+'_3.path'))[:,:3].tolist();pose=np.array(item['start']);vel=np.zeros(3);sent=np.zeros(3);queue=[np.zeros(3)]*3;rows=[];errors=[];done=False;hits=0;count=0;g=np.fromfile(R/(str(idx)+'_3.costmap'),np.uint8).reshape(item['shape']);grid={'file':str(R/(str(idx)+'_3.costmap')),'nx':item['shape'][1],'ny':item['shape'][0],'res':item['res'],'ox':item['origin'][0],'oy':item['origin'][1]};native=Native('candidate',tag)
 try:
  for k in range(10000):
   t=k*.05;cmd,err,done=native.call(t,pose,vel,grid,path if k==0 else [])
   if err:errors.append([t,err]);cmd=np.zeros(3)
   prev=pose.copy();sent+=np.clip(cmd-sent,[-.8*.05,-.8*.05,-1.*.05],[.5*.05,.5*.05,1.*.05]);queue.append(sent.copy());applied=queue[-3];vel+=(applied*np.array([.56,1.,1.])-vel)*(1-np.exp(-.05/np.array([.15,.15,.10])));c,s=math.cos(pose[2]),math.sin(pose[2]);pose[:2]+=.05*np.array([c*vel[0]-s*vel[1],s*vel[0]+c*vel[1]]);pose[2]+=.05*vel[2];step=pose-prev;n=max(1,math.ceil(max(np.linalg.norm(step[:2])/.01,abs(step[2])/.01)))
   for u in np.linspace(0,1,n+1):count+=1;hits+=bool(collision(g,grid['res'],grid['ox'],grid['oy'],prev+u*step))
   rows.append([t,*pose,*vel,*cmd,*sent])
   if done or len(errors)>40:break
 finally:native.close()
 a=np.array(rows);np.save(O/(tag+'.npy'),a);result={'index':idx,'done':done,'seconds':float(a[-1,0]),'errors':errors,'body_samples':count,'body_collisions':hits,'final_error':float(np.linalg.norm(pose[:2]-item['goal'][:2])),'max_wz':float(max(abs(a[:,9]))),'max_vy':float(max(abs(a[:,8]))),'min_vx':float(min(a[:,7]))};out.append(result);print(json.dumps(result),flush=True)
(O/'follow_fine_paths.json').write_text(json.dumps(out,indent=2))
