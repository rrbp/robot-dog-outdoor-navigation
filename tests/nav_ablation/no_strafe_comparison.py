"""Generate paired Omni / differential-navigation simulations; never starts a bridge."""
from pathlib import Path
import json,numpy as np
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
d=json.loads((out/'forward_complete_lattice.json').read_text());keep=[]
for p in d['primitives']:
    xy=np.array(p['poses'][-1][:2]);dist=np.linalg.norm(xy);angle=d['lattice_metadata']['heading_angles'][p['start_angle_index']]
    lateral=abs(-np.sin(angle)*xy[0]+np.cos(angle)*xy[1])
    if dist<1e-8 or p['arc_length']>.001 or lateral<1e-6:keep.append(p)
d['primitives']=keep
for i,p in enumerate(keep):p['trajectory_id']=i
d['lattice_metadata'].update(motion_model='diff',number_of_trajectories=len(keep),no_body_lateral_translation=True)
lattice=out/'no_strafe_lattice.json';lattice.write_text(json.dumps(d));print('no-strafe primitives',len(keep))
source=(root/'tests/nav_ablation/full_production.py').read_text()
for slow in (False,True):
    for mode in ('omni','diff'):
        name=f'paired_{mode}_{"slow" if slow else "normal"}'
        code=source.replace("scene=out/'full_production'",f"scene=out/'full_{name}'")
        insertion="\ncfgpath=Path(profiles['robot_params_file']);cfg=yaml.safe_load(cfgpath.read_text());cfg['controller_server']['ros__parameters']['FollowPath']['regenerate_noises']=False\n"
        if mode=='diff':
            insertion+="cfg['planner_server']['ros__parameters']['GridBased']['lattice_filepath']="+repr(str(lattice))+"\n"
            insertion+="cfg['controller_server']['ros__parameters']['FollowPath'].update(motion_model='DiffDrive',vy_max=0.,vy_std=0.)\ncfg['velocity_smoother']['ros__parameters']['max_velocity'][1]=0.\ncfg['velocity_smoother']['ros__parameters']['min_velocity'][1]=0.\n"
        insertion+="cfgpath.write_text(yaml.safe_dump(cfg))\n"
        code=code.replace('rclpy.init();node=',insertion+'rclpy.init();node=')
        code=code.replace('diagnostics=[];maps=[];plan_msgs=[]','diagnostics=[];maps=[];plan_msgs=[];raw_commands=[];smoothed_commands=[]\nnode.create_subscription(Twist,"/cmd_vel_nav",lambda m:raw_commands.append([time.monotonic()-start_time,m.linear.x,m.linear.y,m.angular.z]),20)\nnode.create_subscription(Twist,"/cmd_vel_smoothed",lambda m:smoothed_commands.append([time.monotonic()-start_time,m.linear.x,m.linear.y,m.angular.z]),20)')
        code=code.replace("    print(report,flush=True)","    report['raw_vy_max']=float(np.max(np.abs(np.array(raw_commands)[:,2]))) if raw_commands else None\n    report['smoothed_vy_max']=float(np.max(np.abs(np.array(smoothed_commands)[:,2]))) if smoothed_commands else None\n    report['final_vy_max']=float(np.max(np.abs(np.array(rows)[:,8])))\n    print(report,flush=True)")
        if mode=='diff':code=code.replace("    assert wrapped.status==4", "    assert report['raw_vy_max']==0. and report['smoothed_vy_max']==0. and report['final_vy_max']==0.\n    assert wrapped.status==4")
        code=code.replace("    (scene/'diagnostics.json').write_text", "    np.save(scene/'raw_commands.npy',raw_commands);np.save(scene/'smoothed_commands.npy',smoothed_commands)\n    (scene/'diagnostics.json').write_text")
        if slow:code=code.replace('np.array([.2,.35,.2])','np.array([.3,.6,.3])')
        (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
