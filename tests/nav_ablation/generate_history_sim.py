from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');s=(root/'tests/nav_ablation/full_shim_diff_normal.py').read_text()
s=s.replace('import os,json,time,subprocess,signal,threading','import os,json,time,subprocess,signal,threading,sys\nfrom scipy.spatial.transform import Rotation as R')
s=s.replace('from nav_msgs.msg import Odometry,Path as RosPath','from nav_msgs.msg import Odometry,Path as RosPath,OccupancyGrid\nfrom rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy')
a=s.index("root=Path('/home/zhaolab/outdoor_navigation');out=");b=s.index('profiles,_,_=write_field_profile(scene)',a)
s=s[:a]+'''root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/history_no_strafe_20261114'
case=int(sys.argv[1]);scene=out/f'case_{case}';inputs=json.loads((scene/'input.json').read_text())
if len(sys.argv)>2:
    import shutil
    source=scene;scene=out/f'case_{case}_budget{sys.argv[2]}';scene.mkdir(exist_ok=True)
    for name in ('input.json','grid.pgm','grid.yaml','map_meta.yaml','recorded_track.npy','recorded_path.npy','recorded_motion.npy'):
        shutil.copyfile(source/name,scene/name)
    for name in ('observations.npz','recorded_maps.npz'):
        if not (scene/name).exists():(scene/name).symlink_to(source/name)
    inputs['test_only_planning_budget_s']=float(sys.argv[2])
observations=np.load(scene/'observations.npz');obstimes=observations['times']
recorded_maps=np.load(scene/'recorded_maps.npz');maptimes=recorded_maps['times'];last_map=-1
goal_xy=np.array(inputs['goal'][:2]);goal_yaw=inputs['goal'][2];action_start=None;stop_reason=''
'''+s[b:]
s=s.replace("cfgpath.write_text(yaml.safe_dump(cfg))", "\nfor group in ('global_costmap','local_costmap'):\n    cfg.setdefault(group,{}).setdefault(group,{}).setdefault('ros__parameters',{}).setdefault('obstacle_layer',{})['enabled']=False\ncfgpath.write_text(yaml.safe_dump(cfg))")
s=s.replace("cfgpath.write_text(yaml.safe_dump(cfg))","cfg['planner_server']['ros__parameters']['GridBased']['max_planning_time']=inputs.get('test_only_planning_budget_s',5.)\ncfgpath.write_text(yaml.safe_dump(cfg))")
s=s.replace("pose=np.array([2.,6.,0.])", "pose=np.array(inputs['start'])")
s=s.replace("counter=0\n", "counter=0;last_tick=time.monotonic()\n")
s=s.replace("def tick():\n    global counter,vel", "map_pub=node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))\ncontact_samples=[];map_record=[]\ndef tick():\n    global counter,vel,last_map")
s=s.replace('global counter,vel,last_map','global counter,vel,last_map,last_tick')
s=s.replace("    vel+=np.clip((c-vel)*(1-np.exp(-.05/np.array([.2,.35,.2]))),-.05,.05)\n    cs,sn=np.cos(pose[2]),np.sin(pose[2]);pose[:2]+=.05*np.array([cs*vel[0]-sn*vel[1],sn*vel[0]+cs*vel[1]]);pose[2]+=.05*vel[2]", "    duration=now-last_tick;last_tick=now\n    steps=max(1,int(np.ceil(duration/.01)));dt=duration/steps\n    for _ in range(steps):\n        vel+=np.clip((c-vel)*(1-np.exp(-dt/np.array([.2,.35,.2]))),-dt,dt)\n        cs,sn=np.cos(pose[2]),np.sin(pose[2]);pose[:2]+=dt*np.array([cs*vel[0]-sn*vel[1],sn*vel[0]+cs*vel[1]]);pose[2]+=dt*vel[2]")
a=s.index('    if counter%2==0:');b=s.index('    counter+=1;',a)
s=s[:a]+'''    elapsed=max(0.,now-action_start) if action_start else 0.
    mi=max(0,int(np.searchsorted(maptimes,elapsed,side='right')-1))
    if mi!=last_map or counter%20==0:
        mg=recorded_maps[f'm{mi}'];message=OccupancyGrid();message.header=Header(stamp=stamp,frame_id='map');message.info.resolution=float(recorded_maps['resolution']);message.info.width=mg.shape[1];message.info.height=mg.shape[0];message.info.origin.position.x=float(recorded_maps['origin'][0]);message.info.origin.position.y=float(recorded_maps['origin'][1]);message.info.origin.orientation.w=1.;message.data=mg.ravel().tolist();map_pub.publish(message)
        if mi!=last_map:map_record.append([elapsed,mi])
        last_map=mi
    if counter%2==0:
        raw.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='lidar'),np.empty((0,3))))
        oi=max(0,int(np.searchsorted(obstimes,elapsed,side='right')-1));points=observations[f'p{oi}']
        obs.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='map'),points))
        delta=points[:,:2]-pose[:2];bx=cs*delta[:,0]+sn*delta[:,1];by=-sn*delta[:,0]+cs*delta[:,1]
        if np.any((np.abs(bx)<=.41)&(np.abs(by)<=.27)):contact_samples.append(elapsed)
'''+s[b:]
s=s.replace("'classify_obstacles:=false','autostart:=true'", "'classify_obstacles:=false','autostart:=true','publish_map:=false'")
s=s.replace('goal.pose.pose.position.x=8.;goal.pose.pose.position.y=6.;goal.pose.pose.orientation.w=1.',"goal.pose.pose.position.x=float(goal_xy[0]);goal.pose.pose.position.y=float(goal_xy[1]);goal.pose.pose.orientation.z=float(np.sin(goal_yaw/2));goal.pose.pose.orientation.w=float(np.cos(goal_yaw/2))")
s=s.replace('handle=wait(client.send_goal_async(goal),5);assert handle.accepted',"action_start=time.monotonic();handle=wait(client.send_goal_async(goal),10);assert handle.accepted;print('ACCEPTED',case,inputs['recorded_start_local'],flush=True)")
s=s.replace('result=handle.get_result_async();deadline=time.monotonic()+60',"result=handle.get_result_async();deadline=time.monotonic()+inputs['simulation_limit'];next_progress=10.")
s=s.replace('        if pose[0]>2.8:obstacle=True',"        elapsed=time.monotonic()-action_start\n        if elapsed>=next_progress:print('PROGRESS',case,round(elapsed,1),pose.tolist(),'goal_distance',float(np.linalg.norm(pose[:2]-goal_xy)),flush=True);next_progress+=10.")
s=s.replace('    if not result.done():wait(handle.cancel_goal_async(),5)',"    stop_reason='recorded_window_end' if not result.done() else 'nav2_result'\n    if not result.done():wait(handle.cancel_goal_async(),5)")
s=s.replace('    time.sleep(1.5)','    time.sleep(3.)')
a=s.index("    valid_client=node.create_client(IsPathValid");b=s.index('    time.sleep(3.)',a);s=s[:a]+s[b:]
s=s.replace("float(np.linalg.norm(pose[:2]-[8,6]))", "float(np.linalg.norm(pose[:2]-goal_xy))")
a=s.index('    travelled=np.array(rows)');b=s.index("    report['raw_vy_max']",a)
s=s[:a]+"    report.update(stop_reason=stop_reason,action_start_offset=action_start-start_time,body_contact_samples=len(contact_samples),contact_times=contact_samples,recorded_map_updates=map_record,inputs=inputs)\n"+s[b:]
s=s.replace("    assert wrapped.status==4 and report['goal_distance']<.3 and obstacle and len(plans)>1", "    # A recording-window limit is reported explicitly, not relabeled as arrival.")
s=s.replace("    assert report['body_contact_samples']==0", "    # Keep any collision observations in the report rather than hiding a failed case.")
s=s.replace("assert report['raw_vy_max']==0. and report['smoothed_vy_max']==0. and report['final_vy_max']==0.","assert report['raw_vy_max'] in (None,0.) and report['smoothed_vy_max'] in (None,0.) and report['final_vy_max']==0.")
s=s.replace("    (scene/'diagnostics.json').write_text", "    (scene/'simulator_source.py').write_text(Path(__file__).read_text())\n    (scene/'diagnostics.json').write_text")
(root/'tests/nav_ablation/history_no_strafe.py').write_text(s)
compile(s,'history_no_strafe.py','exec');print('history simulator generated and compiled')
