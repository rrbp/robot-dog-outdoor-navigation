exec(open('/home/zhaolab/outdoor_navigation/tests/nav17_stalls_analyze.py').read().split("print('base_sample'")[0])
def wall(t):return datetime.datetime.fromtimestamp(t,tz).strftime('%H:%M:%S.%f')[:-3]
def near(topic,t):
 rows=d[topic];ts=np.array([x[0] for x in rows]);i=max(0,np.searchsorted(ts,t,side='right')-1);return rows[i]
windows=[(1794885336.94,1794885338.994),(1794885491.395,1794885494.096),(1794885496.261,1794885500.212),(1794885502.382,1794885507.134),(1794885509.28,1794885513.0),(1794885571.481,1794885573.833)]
reports=[]
for a,b in windows:
 rows=[]
 for t,g in d['/navigation/controller_diagnostics']:
  if a<=t<=b:
   ot,o=near('/navigation/odom',t);bt,base=near('/dog/base_state',t);ct,c=near('/grid_nav/cmd_vel',t)
   rows.append(dict(t=t,wall=wall(t),diag=g,odom=o,base=base,final=c,odom_age=t-ot))
 modecounts=collections.Counter(x['diag']['mode'] for x in rows);switches=sum(x['diag']['mode']!=y['diag']['mode'] for x,y in zip(rows[:-1],rows[1:]));pivot=[x for x in rows if x['diag']['mode']=='pivot'];brake=[x for x in rows if x['diag']['mode']=='braking_for_pivot']
 def stats(rr):
  if not rr:return None
  return dict(samples=len(rr),nav_speed_med=float(np.median([np.hypot(x['odom']['vx'],x['odom']['vy']) for x in rr])),nav_speed_max=float(max(np.hypot(x['odom']['vx'],x['odom']['vy']) for x in rr)),base_speed_med=float(np.median([np.hypot(x['base']['vx'],x['base']['vy']) for x in rr])),base_speed_max=float(max(np.hypot(x['base']['vx'],x['base']['vy']) for x in rr)),heading_first=rr[0]['diag']['heading_error'],heading_last=rr[-1]['diag']['heading_error'])
 first=rows[0];last=rows[-1];yawchange=math.degrees(math.atan2(math.sin(last['odom']['yaw']-first['odom']['yaw']),math.cos(last['odom']['yaw']-first['odom']['yaw'])))
 rep=dict(start=wall(a),end=wall(b),a=a,b=b,modes=dict(modecounts),mode_switches=switches,pivot=stats(pivot),braking=stats(brake),pivot_distance_first=first['diag']['distance_to_stage_end'],pivot_distance_last=last['diag']['distance_to_stage_end'],odom_displacement=float(np.hypot(last['odom']['x']-first['odom']['x'],last['odom']['y']-first['odom']['y'])),yaw_change_deg=yawchange,rows=rows)
 reports.append(rep);print(json.dumps({k:v for k,v in rep.items() if k!='rows'}))
 print('TRACE')
 for rr in rows[::4]:
  o,g,base=rr['odom'],rr['diag'],rr['base'];print(rr['wall'],g['mode'],'dist',round(g['distance_to_stage_end'],3),'yaw_err',round(g['heading_error'],3),'navspeed',round(np.hypot(o['vx'],o['vy']),3),'vxy',round(o['vx'],3),round(o['vy'],3),'navw',round(o['wz'],3),'basevxy',round(base['vx'],3),round(base['vy'],3),'basew',round(base['wz'],3),'cmd',round(rr['final']['vx'],3),round(rr['final']['wz'],3))
(out/'pivot_windows.json').write_text(json.dumps(reports,indent=2))
