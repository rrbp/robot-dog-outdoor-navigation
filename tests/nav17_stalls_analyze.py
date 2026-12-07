from pathlib import Path
import json, numpy as np, collections,datetime,math,re
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_review_20261117_11/stalls';d=json.loads((out/'small_topics.json').read_text())
tz=datetime.timezone(datetime.timedelta(hours=8))
def wall(t):return datetime.datetime.fromtimestamp(t,tz).strftime('%H:%M:%S.%f')[:-3]
print('base_sample',d['/dog/base_state'][500]);print('control_mode',d['/dog/control_mode'][500]);print('collision_states',d['/collision_monitor_state'])
for name in ['/navigation/execution','/nav_executive/events']:
 print(name)
 for t,v in d[name]: print(wall(t),json.dumps(v))
def arr(topic,keys):return np.array([[t,*[v[k] for k in keys]] for t,v in d[topic]])
nav=arr('/cmd_vel_nav',['vx','vy','wz']);fin=arr('/grid_nav/cmd_vel',['vx','vy','wz']);sm=arr('/cmd_vel_smoothed',['vx','vy','wz']);od=arr('/navigation/odom',['x','y','yaw','vx','vy','wz'])
diag=d['/navigation/controller_diagnostics'];print('modes',collections.Counter(v['mode'] for t,v in diag))
def segment_stats(a,b):
 oo=od[(od[:,0]>=a)&(od[:,0]<=b)];ff=fin[(fin[:,0]>=a)&(fin[:,0]<=b)];nn=nav[(nav[:,0]>=a)&(nav[:,0]<=b)]
 vv=[v for t,v in diag if a<=t<=b]; counts=collections.Counter(v['mode'] for v in vv)
 def span(v):return [float(np.min(v)),float(np.max(v))] if len(v) else None
 return dict(start=wall(a),end=wall(b),a=a,b=b,duration=b-a,net_m=float(np.linalg.norm(oo[-1,1:3]-oo[0,1:3])) if len(oo) else None,dyaw_deg=float(np.rad2deg(np.unwrap(oo[:,3])[-1]-np.unwrap(oo[:,3])[0])) if len(oo) else None,final_vx=span(ff[:,1]),final_wz=span(ff[:,3]),nav_vx=span(nn[:,1]),nav_wz=span(nn[:,3]),modes=dict(counts),diag_first=vv[0] if vv else None,diag_last=vv[-1] if vv else None)
segments=[];first=last=diag[0][0];mode=diag[0][1]['mode']
for t,v in diag[1:]:
 if v['mode']!=mode or t-last>.3:
  if last-first>.5:segments.append(segment_stats(first,last))
  first=t;mode=v['mode']
 last=t
if last-first>.5:segments.append(segment_stats(first,last))
print('SPECIAL_PHASES')
for s in segments:
 if 'track' not in s['modes'] or (s['duration']>2 and s['net_m']<.5):print(json.dumps(s))
(out/'phase_segments.json').write_text(json.dumps(segments,indent=2))
# Position-progress windows: 2s displacement <0.15m while action ranges active.
times=np.arange(1794885247.45,1794885575,.1)
xy=np.c_[np.interp(times,od[:,0],od[:,1]),np.interp(times,od[:,0],od[:,2])]
v=np.linalg.norm(xy[20:]-xy[:-20],axis=1)/2
low=v<.075
chunks=[];start=None
for i,x in enumerate(low):
 if x and start is None:start=i
 if (not x or i==len(low)-1) and start is not None:
  end=i if not x else i+1
  if end-start>=10:
   a=times[start];b=times[min(end+20,len(times)-1)]
   if not (a>1794885453 and b<1794885491):chunks.append(segment_stats(a,b))
  start=None
print('LOW_PROGRESS')
for x in chunks:print(json.dumps(x))
(out/'low_progress.json').write_text(json.dumps(chunks,indent=2))
# Error windows preserve diagnostic boundaries and actual final commands.
logs=(root/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec/ros/controller_server_25772_1794885213147.log').read_text()
events=[]
for line in logs.splitlines():
 if 'Robot left validated' in line or 'Controller patience exceeded' in line:
  t=float(re.search(r'\[(179\d+\.\d+)\]',line)[1]);x=segment_stats(t-2,t+3);x['error']=line;events.append(x)
print('ERROR_WINDOWS')
for x in events:print(json.dumps(x))
(out/'error_windows.json').write_text(json.dumps(events,indent=2))
