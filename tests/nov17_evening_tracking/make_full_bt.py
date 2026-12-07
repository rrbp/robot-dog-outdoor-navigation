from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation');p=R/'tests/nov16_current_recheck/obstacles/terrain_bt_closedloop.py';s=p.read_text().replace("=='194'","=='197'")
s=s.replace("arguments.add_argument('--lidar-only',action='store_true');", "arguments.add_argument('--lidar-only',action='store_true');arguments.add_argument('--case',type=int,required=True);")
s=s.replace("root/'runs/nov16_current_recheck_20261117/obstacles'/args.output", "root/'runs/nov17_evening_review_20261117/tracking'/args.output")
a=s.index("recorded=np.load");b=s.index("rclpy.init();",a)
s=s[:a]+'''scenes=root/'runs/nov17_evening_review_20261117/obstacles/scenes'
frame=next(x for x in json.loads((scenes/'frames.json').read_text()) if x['index']==args.case)
case=next(x for x in json.loads((scenes.parent/'resolution_ab/results.json').read_text()) if x['index']==args.case and x['factor']==3)
recorded=np.array([case['goal']]);state=np.array(case['start'],float);initial_state=state.copy();mapoffset=np.zeros(2)
def map_cloud(topic):
    info=frame['topics'][topic];a=np.load(scenes/info['file']).copy()
    tf=[v for v in frame['transforms'] if v[2]=='map' and v[3]==info['frame'] and v[0]<=frame['target_time']][-1]
    return Rotation.from_quat(tf[7:11]).apply(a)+np.array(tf[4:7])
cloud=map_cloud('/navigation/planar_terrain');obstacles=map_cloud('/navigation/planar_obstacles');curb=cloud.copy()
''' +s[b:]
s=s.replace('maps={};enabled=False;', 'maps={};enabled=True;')
s=s.replace("obstacle_pub.publish(create_cloud_xyz32(header,np.empty((0,3),np.float32)))", "obstacle_pub.publish(create_cloud_xyz32(header,obstacles))")
s=s.replace("report['first_path_time']=plans[0]['t'];time.sleep(1.2)","report['first_path_time']=plans[0]['t']")
s=s.replace("if state[1]+mapoffset[1]>2.:break", "if np.linalg.norm(state[:2]-initial_state[:2])>5.:break")
s=s.replace("report['passed_curb']=report['final_map_pose'][1]>2.", "report['passed_curb']=bool(np.linalg.norm(state[:2]-initial_state[:2])>5.)\n    report['case']=args.case;report['distance_from_start_m']=float(np.linalg.norm(state[:2]-initial_state[:2]))")
s=s.replace("        assert report['automatic_path_blocked_events'],report\n        assert report['plans_after_terrain']>=1 and report['passed_curb'],report", "        assert report['passed_curb'],report")
s=s.replace("'terrain_source']='lidar_only' if args.lidar_only else 'lidar_and_rgbd'", "'terrain_source']='recorded_lidar_and_rgbd_fixed_snapshot'")
s=s.replace("    np.save(out/'curb_map.npy',curb);", "    np.save(out/'obstacles_map.npy',obstacles);np.save(out/'curb_map.npy',curb);")
s=s.replace('All ROS endpoints are localhost/domain 145.', 'All ROS endpoints are localhost/domain 197.')
(R/'tests/nov17_evening_tracking/full_bt.py').write_text(s)
