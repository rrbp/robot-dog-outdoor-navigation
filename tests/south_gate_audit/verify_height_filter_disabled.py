import json,math
from pathlib import Path
import numpy as np,yaml
r=Path('runs/height_filter_disabled')
d=json.load(open(r/'dynamic_obstacle/result.json'))
assert d['action_status']==4 and d['settled_velocity']==[0.,0.,0.]
assert len(d['plans'])==2
events=[{'time_s':t,**e} for t,e in d['decisions'] if e['decision']=='replan']
assert len(events)==2 and events[-1]['reason']=='path_blocked'
for target in ['/local_costmap/local_costmap','/global_costmap/global_costmap']:
 p=d['runtime_parameters'][target]
 for prefix in ['obstacle_layer','obstacle_layer.classified_obstacles']:
  assert p[prefix+'.min_obstacle_height']==-math.inf
  assert p[prefix+'.max_obstacle_height']==math.inf
p=d['runtime_parameters']['/collision_monitor']
assert p['classified_obstacles.min_height']==-math.inf and p['classified_obstacles.max_height']==math.inf
cases=[]
for case in ['shifted_down','shifted_up']:
 a=json.load(open(r/case/'result.json'))
 assert a['action_status']=='diagnostic_duration' and not a.get('exception')
 n=max(e[2] for e in a['costmaps'] if 'local' in e[1])
 assert n>100
 cases.append({'case':case,'height_offset_m':a['height_offset_m'],'local_nonzero_max':n})
a=json.load(open(r/'shifted_down/result.json'));b=json.load(open(r/'shifted_up/result.json'))
delta=float(np.max(np.abs(np.array(a['plans'][0][1])-np.array(b['plans'][0][1]))))
assert delta<1e-6
c=json.load(open(r/'classifier/results.json'))
assert c['before']['high_obstacle_points']==0 and c['unbounded']['high_obstacle_points']>100
assert c['unbounded']['ground_points']>100
source=Path('navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml')
installed=Path('navigation_agent/install/dog_nav_bringup/share/dog_nav_bringup/config/lidar_obstacles.yaml')
assert source.read_bytes()==installed.read_bytes()
params=yaml.safe_load(source.read_text())
assert params['navigation_obstacles']['ros__parameters']['Grid/MaxObstacleHeight']=='0'
for costmap in ['local_costmap','global_costmap']:
 layer=params[costmap][costmap]['ros__parameters']['obstacle_layer']
 for block in [layer,layer['classified_obstacles'],layer['raw_clearing']]:
  assert block['min_obstacle_height']==-math.inf and block['max_obstacle_height']==math.inf
result={'pass':True,'source_installed_equal':True,'translated_height_tests':cases,
 'translated_path_difference_m':delta,'dynamic_replan_events':events,'arrival_status':4,
 'arrival_output':d['settled_velocity'],'classification':c,'height_policy':'unbounded downstream; classifier MaxObstacleHeight=0 (disabled); normal-based ground classification retained'}
(r/'verification.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
