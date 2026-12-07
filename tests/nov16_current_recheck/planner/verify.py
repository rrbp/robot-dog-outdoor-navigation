from pathlib import Path
import json,math,hashlib,struct,datetime
import numpy as np
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov16_current_recheck_20261117/planner'
def sat(p,g,m,front=.25,rear=-.40,hy=.195):
 x,y,yaw=p[:3];c,s=math.cos(yaw),math.sin(yaw);hx=(front-rear)/2;cx=(front+rear)/2;x+=cx*c;y+=cx*s;r=m['resolution'];ox,oy=m['origin'];ex=hx*abs(c)+hy*abs(s);ey=hx*abs(s)+hy*abs(c)
 lo=np.floor([(x-ex-ox)/r,(y-ey-oy)/r]).astype(int);hi=np.floor([(x+ex-ox)/r,(y+ey-oy)/r]).astype(int)
 if min(lo)<0 or hi[0]>=g.shape[1] or hi[1]>=g.shape[0]:return ['outside']
 yy,xx=np.where(g[lo[1]:hi[1]+1,lo[0]:hi[0]+1]>=254);xx+=lo[0];yy+=lo[1];dx=ox+(xx+.5)*r-x;dy=oy+(yy+.5)*r-y
 hit=(abs(dx)<=ex+r/2)&(abs(dy)<=ey+r/2)&(abs(dx*c+dy*s)<=hx+r/2*(abs(c)+abs(s)))&(abs(-dx*s+dy*c)<=hy+r/2*(abs(c)+abs(s)))
 return [[int(a),int(b),int(g[b,a])]for a,b in zip(xx[hit],yy[hit])]
results=json.loads((O/'native_results.json').read_text());checks=[]
for item in results:
 if item['variant']!='current':continue
 name=item['case'];folder,plan=name.split('_');m=json.loads((O/folder/(plan+'_map.json')).read_text());g=np.load(O/folder/(plan+'_grid.npy'));p=np.loadtxt(O/(name+'_current.path'));n=0;hits=[]
 for a,b in zip(p[:-1],p[1:]):
  delta=np.r_[b[:2]-a[:2],math.remainder(b[2]-a[2],2*math.pi)];samples=max(1,math.ceil(max(np.linalg.norm(delta[:2])/.01,abs(delta[2])/.01)))
  for u in np.linspace(0,1,samples+1):
   hit=sat(a[:3]+u*delta,g,m);n+=1
   if hit:hits.append({'pose':(a[:3]+u*delta).tolist(),'cells':hit})
 checks.append(dict(case=name,samples=n,collisions=len(hits),examples=hits[:2]))
 print(checks[-1],flush=True)
p=results[-1]['start'];m=json.loads((O/'morning_occupied/occupied_map.json').read_text());g=np.load(O/'morning_occupied/occupied_grid.npy')
morning={'time_beijing':'2026-11-16 11:21:54.931','source':'recorded nearest map/nav_odom/nav_base TF and global costmap','pose':p,'old_body_collisions':sat(p,g,m,.41,-.41,.27),'current_body_collisions':sat(p,g,m),'historical_goal_not_recorded':True,'conclusion':'Both measured footprints overlap the same lethal cell. This is start validity, not a navigation-to-goal success test.'}
(O/'independent_checks.json').write_text(json.dumps({'dense_current_paths':checks,'morning_start':morning},indent=2))
for item in results:
 if item['case']=='morning_occupied':item.update(historical_goal_known=False,diagnostic_goal_source='current semantic file; excluded from navigation comparison',not_used_for_effectiveness=True)
(O/'native_results.json').write_text(json.dumps(results,indent=2))
# Recording footer statistics are enough for the unfinalized 21:00 session.
bag=R/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4/field_c59447c65f6c4c718a65fd40315f0ff0/bag';stats=[]
for path in sorted(bag.glob('bag_*.mcap'),key=lambda p:int(p.stem.split('_')[-1])):
 if path.stat().st_size<37:continue
 with path.open('rb') as f:
  f.seek(-37,2);footer=f.read(37)
  if footer[-8:]!=b'\x89MCAP0\r\n' or footer[0]!=2:continue
  start=struct.unpack_from('<Q',footer,9)[0]
  if not start:continue
  f.seek(start)
  while True:
   h=f.read(9)
   if len(h)!=9:break
   op,n=struct.unpack('<BQ',h);body=f.read(n)
   if op==11:
    count,schemas,channels,attachments,metadata,chunks,first,last=struct.unpack_from('<QHIIIIQQ',body)
    stats.append(dict(file=path.name,count=count,start=first/1e9,end=last/1e9));break
   if op in [2,14]:break
if stats:
 fmt=lambda t:datetime.datetime.fromtimestamp(t,datetime.timezone(datetime.timedelta(hours=8))).isoformat()
 output={'session':str(bag.parents[1]),'bag':str(bag),'metadata_yaml_present':False,'start':fmt(min(x['start']for x in stats)),'end':fmt(max(x['end']for x in stats)),'files_with_footer':len(stats),'file_count':len(list(bag.glob('bag_*.mcap'))),'messages':sum(x['count']for x in stats),'footer_stats':stats}
 (O/'session21_footer_inventory.json').write_text(json.dumps(output,indent=2));print({k:v for k,v in output.items()if k!='footer_stats'})
