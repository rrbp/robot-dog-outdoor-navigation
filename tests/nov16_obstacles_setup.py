from pathlib import Path
import json,hashlib
import numpy as np
from scipy.spatial.transform import Rotation
R=Path('/home/zhaolab/outdoor_navigation');T=R/'tests/nov16_current_recheck/obstacles';A=R/'runs/nov16_current_recheck_20261117/obstacles'
T.mkdir(parents=True,exist_ok=True);A.mkdir(parents=True,exist_ok=True);(A/'inputs').mkdir(exist_ok=True)
rotation=Rotation.from_quat([0.,0.,-.6977654294308098,.7163263261190653]);offset=np.array([-3.7981166894345098,2.095867143307267,0.])
curb=np.load(R/'runs/nav_fix_20261117/terrain_maps_planner_final/curb_map.npy')
np.save(A/'inputs/curb_rgb_odom.npy',rotation.inv().apply(curb-offset))
s=(R/'tests/nav_fix_20261117/replay_rgbd_terrain.py').read_text()
s=s.replace("out=base/'runs/nav_fix_20261117/rgbd_replay'","out=base/'runs/nov16_current_recheck_20261117/obstacles/rgbd_replay'")
s=s.replace('/tmp/recheck_curb/',str(A/'inputs')+'/')
s=s.replace("report=dict(events=len(events)","report=dict(production_module=__import__('outdoor_navigation.terrain_fusion',fromlist=['x']).__file__,events=len(events)")
(T/'replay_rgbd_terrain.py').write_text(s)
s=(R/'tests/nav_fix_20261117/terrain_bt_closedloop.py').read_text().replace("=='145'","=='194'")
s=s.replace("out=root/'runs/nav_fix_20261117'/args.output;out.mkdir(parents=True,exist_ok=True)","out=root/'runs/nov16_current_recheck_20261117/obstacles'/args.output;out.mkdir(parents=True,exist_ok=False)")
s=s.replace("motion=json.load(open('/tmp/recheck_motion.json'));recorded=np.array(motion['/plan_smoothed'][-1][1]['points'])\nodom=min(motion['/navigation/odom'],key=lambda row:abs(row[0]-1794835655))[1]\nstate=np.array([odom[0],odom[1],odom[3]],float)","recorded=np.load(root/'runs/nav_fix_20261117/terrain_maps_planner_final/old_path.npy')\nprior=json.loads((root/'runs/nav_fix_20261117/terrain_bt_final_15/trajectory.json').read_text())[0]\nstate=np.array([prior[1]+3.7981166894345098,prior[2]-2.095867143307267,prior[3]],float)")
s=s.replace("root/'runs/nav_fix_20261117/rgbd_replay/final_terrain.npy'","root/'runs/nov16_current_recheck_20261117/obstacles/rgbd_replay/final_terrain.npy'")
s=s.replace("'/tmp/recheck_curb/curb_rgb_odom.npy'",repr(str(A/'inputs/curb_rgb_odom.npy')))
s=s.replace("assert len(maps)==2;time.sleep(2)","assert len(maps)==2;time.sleep(2)\n    assert not any('bridge' in name for name in node.get_node_names())\n    report['initial_pose']=trajectory[0][1:4]\n    report['goal_pose']=recorded[-1].tolist()")
s=s.replace("report['task_finished_before_cancel']=completion.done()","report['task_finished_before_cancel']=completion.done()\n    report['map_terrain_hits']={}\n    for name,m in maps.items():\n        xy=cloud[:,:2].copy()\n        if name=='local':xy-=mapoffset\n        q=m.metadata;cells=np.floor((xy-[q.origin.position.x,q.origin.position.y])/q.resolution).astype(int)\n        valid=(cells[:,0]>=0)&(cells[:,1]>=0)&(cells[:,0]<q.size_x)&(cells[:,1]<q.size_y)\n        cells=cells[valid];grid=np.array(m.data).reshape(q.size_y,q.size_x)\n        report['map_terrain_hits'][name]=int(np.sum(grid[cells[:,1],cells[:,0]]==254))")
s=s.replace("report['max_abs_lateral_command']", "report['max_abs_lateral_command']",1)
s=s.replace("(out/f'{name}.json').write_text(json.dumps(data,indent=2))","with (out/f'{name}.json').open('w') as saved:\n            json.dump(data,saved,indent=2);saved.flush();os.fsync(saved.fileno())")
(T/'terrain_bt_closedloop.py').write_text(s)
sources=['terrain_detection.py','terrain_fusion.py','terrain_obstacles.py','field_profile.py']
manifest={}
for name in sources:
 p=R/'application/outdoor_navigation'/name;q=R/'install/outdoor_navigation/lib/python3.12/site-packages/outdoor_navigation'/name
 manifest[name]={'source_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'installed_sha256':hashlib.sha256(q.read_bytes()).hexdigest()}
 assert manifest[name]['source_sha256']==manifest[name]['installed_sha256']
(A/'current_source_manifest.json').write_text(json.dumps(manifest,indent=2))
from outdoor_navigation.field_profile import write_field_profile
profile=A/'current_profile';profile.mkdir(exist_ok=True)
args,limits,sources=write_field_profile(profile)
(A/'profile_manifest.json').write_text(json.dumps({'args':args,'limits':limits,'sources':list(map(str,sources))},indent=2))
print(args)
