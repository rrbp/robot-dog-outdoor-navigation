import os,json,time,signal,subprocess,threading,math,argparse
from pathlib import Path
import numpy as np,yaml,cv2
from scipy.spatial.transform import Rotation
assert os.environ['ROS_DOMAIN_ID']=='196' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.msg import Costmap
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes'
p=argparse.ArgumentParser();p.add_argument('--fine',action='store_true');args=p.parse_args();out=O/('layer_fine_installed'if args.fine else'layer_baseline_installed');out.mkdir(exist_ok=True)
frames=json.loads((S/'frames.json').read_text());original=yaml.safe_load((R/'runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c/nav2_runtime_parameters.yaml').read_text());cfg={k:v for k,v in original.items()if k in ['/planner_server','/global_costmap/global_costmap']};cm=cfg['/global_costmap/global_costmap']['ros__parameters'];cm['static_layer.map_topic']='/map';cm['static_layer.plugin']='outdoor_navigation::ResolutionStaticLayer'if args.fine else'nav2_costmap_2d::StaticLayer';cm['resolution']=.1 if args.fine else .3;cm['always_send_full_costmap']=True;cm['static_layer.subscribe_to_updates']=bool(args.fine)
for v in cfg.values():v['ros__parameters']={k:x for k,x in v['ros__parameters'].items()if x!=[]}
cm=cfg['/global_costmap/global_costmap']['ros__parameters']
cfg['/planner_server']['ros__parameters']['GridBased.lattice_filepath']=str(O/'resolution_ab'/('lattice_3.json'if args.fine else'lattice_1.json'))
cfg['/lifecycle_manager']={'ros__parameters':dict(autostart=True,node_names=['planner_server'],bond_timeout=10.)};(out/'params.yaml').write_text(yaml.safe_dump(cfg))
meta=yaml.safe_load(next((R/'maps').glob('1511*/nav_grid.yaml')).read_text());pgm=next((R/'maps').glob('1511*/nav_grid.pgm'));im=np.flipud(cv2.imread(str(pgm),0));occ=(255-im)/255.;a=np.where(occ>meta['occupied_thresh'],100,np.where(occ<meta['free_thresh'],0,-1)).astype(np.int8)
rclpy.init();node=Node('recorded_obstacle_layer_test');ex=MultiThreadedExecutor(num_threads=3);ex.add_node(node);thread=threading.Thread(target=ex.spin);thread.start();tf=TransformBroadcaster(node)
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE);mp=node.create_publisher(OccupancyGrid,'/map',q)
mapmsg=OccupancyGrid();mapmsg.header.frame_id='map';mapmsg.header.stamp=node.get_clock().now().to_msg();mapmsg.info.resolution=.3;mapmsg.info.width=a.shape[1];mapmsg.info.height=a.shape[0];mapmsg.info.origin.position.x=meta['origin'][0];mapmsg.info.origin.position.y=meta['origin'][1];mapmsg.info.origin.orientation.w=1.;mapmsg.data=a.ravel().tolist();mp.publish(mapmsg)
pubs={tp:node.create_publisher(PointCloud2,tp,10)for tp in ['/navigation/planar_terrain','/navigation/planar_obstacles','/navigation/planar_clearing']};maps=[];node.create_subscription(Costmap,'/global_costmap/costmap_raw',lambda m:maps.append(m),10)
state=frames[0]['map_pose'];lidar=[state[0],state[1],0];clouds={tp:np.empty((0,3),np.float32)for tp in pubs}
def tick():
 stamp=node.get_clock().now().to_msg();tr=[]
 for child,pos,yaw in [('nav_base',[state[0],state[1],0.],state[2]),('nav_lidar',lidar,0.)]:
  m=TransformStamped();m.header.frame_id='map';m.header.stamp=stamp;m.child_frame_id=child;m.transform.translation.x=float(pos[0]);m.transform.translation.y=float(pos[1]);m.transform.translation.z=float(pos[2]);m.transform.rotation.z=math.sin(yaw/2);m.transform.rotation.w=math.cos(yaw/2);tr.append(m)
 tf.sendTransform(tr)
 for tp,pub in pubs.items():pub.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='map'),clouds[tp]))
node.create_timer(.05,tick)
procs=[];handles=[]
for pkg,n in [('nav2_planner','planner_server'),('nav2_lifecycle_manager','lifecycle_manager')]:
 h=(out/(n+'.log')).open('w');handles.append(h);procs.append(subprocess.Popen(['ros2','run',pkg,n,'--ros-args','-r','__node:='+n,'--params-file',str(out/'params.yaml')],stdout=h,stderr=subprocess.STDOUT,start_new_session=True))
def wait(f,sec=20):
 deadline=time.monotonic()+sec
 while not f.done()and time.monotonic()<deadline:
  assert all(p.poll()is None for p in procs),'node exited';time.sleep(.03)
 assert f.done(),'timeout';return f.result()
def mtx(row):
 M=np.eye(4);M[:3,:3]=Rotation.from_quat(row[7:11]).as_matrix();M[:3,3]=row[4:7];return M
def tfm(r,b,t):return mtx(min([x for x in r['transforms']if x[2:4]==['map',b]],key=lambda x:abs(x[1]-t)))
def savegrid(m,p):
 np.save(p,np.array(m.data,np.uint8).reshape(m.metadata.size_y,m.metadata.size_x));return dict(resolution=m.metadata.resolution,origin=[m.metadata.origin.position.x,m.metadata.origin.position.y],shape=[m.metadata.size_y,m.metadata.size_x])
results=[]
try:
 client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose');assert client.wait_for_server(timeout_sec=45);deadline=time.monotonic()+20
 while not maps and time.monotonic()<deadline:time.sleep(.1)
 assert maps;time.sleep(1.5);staticinfo=savegrid(maps[-1],out/'static.npy');(out/'static.json').write_text(json.dumps(staticinfo));assert not any('bridge'in n for n in node.get_node_names())
 if args.fine:
  u=node.create_publisher(OccupancyGridUpdate,'/map_updates',10);time.sleep(.5);oy,ox=np.argwhere(a==0)[len(np.argwhere(a==0))//2];patch=OccupancyGridUpdate();patch.header.frame_id='map';patch.header.stamp=node.get_clock().now().to_msg();patch.x=int(ox);patch.y=int(oy);patch.width=1;patch.height=1;patch.data=[100];u.publish(patch);time.sleep(2.0)
  marked=np.array(maps[-1].data,np.uint8).reshape(maps[-1].metadata.size_y,maps[-1].metadata.size_x);assert np.all(marked[oy*3:oy*3+3,ox*3:ox*3+3]==254),'original-grid update not refined to nine cells';patch.data=[0];u.publish(patch);time.sleep(2.0);restored=np.array(maps[-1].data,np.uint8).reshape(marked.shape);staticg=np.load(out/'static.npy');assert np.array_equal(restored>=254,staticg>=254),'source-grid clearing not restored';(out/'map_update_check.json').write_text(json.dumps(dict(source_cell=[int(ox),int(oy)],marked_fine_cells=9,restored=True)))
 clear=node.create_client(ClearEntireCostmap,'/global_costmap/clear_entirely_global_costmap');assert clear.wait_for_service(timeout_sec=5)
 for r in frames:
  if r['index']not in [2,4,6,7,8]:continue
  state=r['map_pose'];lidar=tfm(r,'nav_lidar',r['target_time'])[:3,3]
  clouds={tp:np.empty((0,3),np.float32)for tp in pubs};time.sleep(.3);wait(clear.call_async(ClearEntireCostmap.Request()))
  for tp in pubs:
   if tp not in r['topics']:continue
   m=r['topics'][tp];pc=np.load(S/m['file']);M=tfm(r,'nav_odom',m['stamp']);clouds[tp]=(pc@M[:3,:3].T+M[:3,3]).astype(np.float32)
  time.sleep(2.8);gridinfo=savegrid(maps[-1],out/f'{r["index"]}_grid.npy');goal=ComputePathToPose.Goal();goal.use_start=True;goal.start.header.frame_id='map';goal.goal.header.frame_id='map'
  gp=np.load(S/'03_plan.npy')[-1];goal.goal.pose.position.x=float(gp[0]);goal.goal.pose.position.y=float(gp[1]);goal.goal.pose.orientation.z=float(gp[2]);goal.goal.pose.orientation.w=float(gp[3]);goal.start.pose.position.x=state[0];goal.start.pose.position.y=state[1];goal.start.pose.orientation.z=math.sin(state[2]/2);goal.start.pose.orientation.w=math.cos(state[2]/2)
  started=time.monotonic();handle=wait(client.send_goal_async(goal));result=wait(handle.get_result_async()).result;elapsed=time.monotonic()-started;path=np.array([[p.pose.position.x,p.pose.position.y,2*math.atan2(p.pose.orientation.z,p.pose.orientation.w)]for p in result.path.poses]);np.save(out/f'{r["index"]}_path.npy',path)
  item=dict(index=r['index'],error_code=result.error_code,error_msg=result.error_msg,poses=len(path),elapsed_s=elapsed,map=gridinfo);results.append(item);(out/'results.json').write_text(json.dumps(results,indent=2));print(item,flush=True)
finally:
 for p in reversed(procs):
  if p.poll()is None:os.killpg(p.pid,signal.SIGINT)
 for p in procs:
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 ex.shutdown();node.destroy_node();rclpy.shutdown();thread.join();[h.close()for h in handles]
