import time,json,subprocess,signal,math,os
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from rclpy.duration import Duration
ROOT=Path('/home/zhaolab/outdoor_navigation');OUT=ROOT/'tests/output/grid_navigation/standing_fixed';OUT.mkdir(parents=True,exist_ok=True)
existing=subprocess.run(['pgrep','-af','nonmotion_imu_bridge|nonmotion_lidar_bridge|fastlivo_mapping|point_goal_test.launch.py'],capture_output=True,text=True).stdout;assert not existing,existing
rclpy.init();n=rclpy.create_node('live_static_planning_probe');group=ReentrantCallbackGroup();shutdown=n.create_client(ManageLifecycleNodes,'/point_goal_test_lifecycle/manage_nodes',callback_group=group);ac=ActionClient(n,ComputePathToPose,'/compute_path_to_pose',callback_group=group)
tfbuffer=Buffer();listener=TransformListener(tfbuffer,n)
stateclients={name:n.create_client(GetState,'/'+name+'/get_state',callback_group=group) for name in ['planner_server','controller_server','bt_navigator','velocity_smoother','collision_monitor']}
latest={};counts={};cmd=[]
def callback(t,m):latest[t]=m;counts[t]=counts.get(t,0)+1
q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE)
for t,typ in [('/navigation/obstacles',PointCloud2),('/sensors/lidar/points',PointCloud2),('/lio/odom',Odometry),('/global_costmap/costmap_raw',Costmap),('/local_costmap/costmap_raw',Costmap)]:n.create_subscription(typ,t,lambda m,t=t:callback(t,m),q)
n.create_subscription(Twist,'/point_goal_test/cmd_vel',lambda m:cmd.append(time.time()),q)
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def wait(f,seconds=5):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 return f.result() if f.done() else None
result={'scope':'Real floor sensor obstacle costmaps and ComputePathToPose only; robot remains stationary; no navigation goals/arm/bridge/43893'};processes=[]
try:
 for launch,log in [('point_goal_inputs.launch.py','inputs.log'),('point_goal_test.launch.py','nav2.log')]:processes.append(subprocess.Popen(['ros2','launch',str(ROOT/'application/launch'/launch)],stdout=open(OUT/log,'w'),stderr=subprocess.STDOUT,start_new_session=True))
 spin(25);result['lifecycle']={}
 for name,c in stateclients.items():
  if c.wait_for_service(timeout_sec=.5):
   response=wait(c.call_async(GetState.Request()));result['lifecycle'][name]=response.current_state.label if response else 'timeout'
 result['costmaps']={}
 for t in ['/global_costmap/costmap_raw','/local_costmap/costmap_raw']:
  if t in latest:
   m=latest[t];data=list(m.data);result['costmaps'][t]=dict(count=counts[t],frame=m.header.frame_id,width=m.metadata.size_x,height=m.metadata.size_y,resolution=m.metadata.resolution,unknown=data.count(255),free=data.count(0),lethal=data.count(254),minimum=min(data),maximum=max(data),stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
 if '/lio/odom' in latest and ac.wait_for_server(timeout_sec=1):
  pose=latest['/lio/odom'].pose.pose;o=pose.orientation;yaw=math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z));goal=ComputePathToPose.Goal();goal.use_start=False;goal.goal.header.frame_id='odom';goal.goal.header.stamp=n.get_clock().now().to_msg();goal.goal.pose.position.x=pose.position.x+2.*math.cos(yaw);goal.goal.pose.position.y=pose.position.y+2.*math.sin(yaw);goal.goal.pose.orientation=o;goal.planner_id='GridBased'
  result['goal']=[goal.goal.pose.position.x,goal.goal.pose.position.y,yaw];h=wait(ac.send_goal_async(goal));result['planning_accepted']=h.accepted if h else False
  if h and h.accepted:
   r=wait(h.get_result_async(),8)
   if r:result['planning_result']=dict(status=r.status,error_code=r.result.error_code,error_msg=r.result.error_msg,poses=len(r.result.path.poses),frame=r.result.path.header.frame_id)

 result['analysis']={}
 if '/global_costmap/costmap_raw' in latest and '/lio/odom' in latest:
  m=latest['/global_costmap/costmap_raw'];a=np.array(m.data,dtype=np.uint8).reshape(m.metadata.size_y,m.metadata.size_x);origin=m.metadata.origin.position;res=m.metadata.resolution
  pose=latest['/lio/odom'].pose.pose;px,py=pose.position.x,pose.position.y
  yy,xx=np.indices(a.shape);xx=origin.x+(xx+.5)*res;yy=origin.y+(yy+.5)*res
  forward=(xx-px)*math.cos(yaw)+(yy-py)*math.sin(yaw);lateral=-(xx-px)*math.sin(yaw)+(yy-py)*math.cos(yaw);roi=(forward>.4)&(forward<2)&(abs(lateral)<1)
  result['analysis']['front_roi_costs']={str(int(k)):int(v) for k,v in zip(*np.unique(a[roi],return_counts=True))}
  np.savez_compressed(OUT/'costmaps.npz',global_costmap=a,origin=[origin.x,origin.y],resolution=res,robot=[px,py,yaw],local_costmap=np.array(latest['/local_costmap/costmap_raw'].data).reshape(latest['/local_costmap/costmap_raw'].metadata.size_y,latest['/local_costmap/costmap_raw'].metadata.size_x))
  def cost(x,y):
   ix=int(math.floor((x-origin.x)/res));iy=int(math.floor((y-origin.y)/res));return int(a[iy,ix]) if 0<=ix<a.shape[1] and 0<=iy<a.shape[0] else None
  result['analysis']['start_cost']=cost(px,py);result['analysis']['goal_cost']=cost(*result['goal'][:2]);path=[]
  if 'r' in locals() and hasattr(r,'result') and hasattr(r.result,'path'):
   path=[[p.pose.position.x,p.pose.position.y] for p in r.result.path.poses]
  (OUT/'path.json').write_text(json.dumps(path))
  if path:
   result['analysis']['path_length_m']=sum(math.dist(p,q) for p,q in zip(path,path[1:]));result['analysis']['path_costs']=[cost(*p) for p in path];result['analysis']['path_max_lateral_m']=max(abs(-(p[0]-px)*math.sin(yaw)+(p[1]-py)*math.cos(yaw)) for p in path)
  fig,ax=plt.subplots(figsize=(8,7));show=np.where(a==255,-20,a);ax.imshow(show,origin='lower',extent=[origin.x,origin.x+a.shape[1]*res,origin.y,origin.y+a.shape[0]*res],cmap='magma',vmin=-20,vmax=254)
  if path:ax.plot(*np.array(path).T,'c-',label='Computed path')
  ax.plot(px,py,'go',label='Real robot pose');ax.arrow(px,py,.4*math.cos(yaw),.4*math.sin(yaw),color='lime',width=.02);ax.plot(*result['goal'][:2],'bx',label='2m forward goal');ax.set_xlim(px-2,px+3);ax.set_ylim(py-2.5,py+2.5);ax.set_aspect('equal');ax.set_xlabel('odom x (m)');ax.set_ylabel('odom y (m)');ax.set_title('Measured live costmap and static plan; board identity unconfirmed');ax.legend();fig.savefig(OUT/'topdown.png',dpi=150);plt.close(fig)
 if '/sensors/lidar/points' in latest:
  cloud=latest['/sensors/lidar/points'];spin(.3)
  try:
   transform=tfbuffer.lookup_transform('odom',cloud.header.frame_id,Time.from_msg(cloud.header.stamp),timeout=Duration(seconds=.1))
   body=tfbuffer.lookup_transform('odom','base_link',Time.from_msg(cloud.header.stamp),timeout=Duration(seconds=.1));px=body.transform.translation.x;py=body.transform.translation.y;oq=body.transform.rotation;yaw=math.atan2(2*(oq.w*oq.z+oq.x*oq.y),1-2*(oq.y*oq.y+oq.z*oq.z))
   from scipy.spatial.transform import Rotation
   pts=point_cloud2.read_points_numpy(cloud,field_names=('x','y','z'),skip_nans=True);rot=transform.transform.rotation;tr=transform.transform.translation;pts=Rotation.from_quat([rot.x,rot.y,rot.z,rot.w]).apply(pts)+[tr.x,tr.y,tr.z]
   f=(pts[:,0]-px)*math.cos(yaw)+(pts[:,1]-py)*math.sin(yaw);l=-(pts[:,0]-px)*math.sin(yaw)+(pts[:,1]-py)*math.cos(yaw);front=pts[(f>.4)&(f<2)&(abs(l)<1)]
   result['analysis']['lidar_front_roi']=dict(count=len(front),z_quantiles=np.quantile(front[:,2],[0,.1,.5,.9,1]).tolist() if len(front) else [],height_pass_count=int(np.sum((front[:,2]>=.15)&(front[:,2]<=1.2))),frame='odom',source_stamp=cloud.header.stamp.sec+cloud.header.stamp.nanosec*1e-9,body_pose_same_stamp=[px,py,yaw],height_filter_odom_m=[.15,1.2])
   np.save(OUT/'lidar_front_roi.npy',front)
  except Exception as e:result['analysis']['lidar_transform_error']=str(e)
 if '/navigation/obstacles' in latest:
  obs=latest['/navigation/obstacles'];aa=point_cloud2.read_points_numpy(obs,field_names=('x','y','z'),skip_nans=True);np.save(OUT/'classified_obstacles.npy',aa);mask=(aa[:,0]>1.3)&(aa[:,0]<1.6)&(abs(aa[:,1])<.3)&(aa[:,2]<.2);result['classified_obstacles']=dict(count=counts['/navigation/obstacles'],frame=obs.header.frame_id,age_s=time.time()-(obs.header.stamp.sec+obs.header.stamp.nanosec*1e-9),total=len(aa),candidate_count=int(mask.sum()),candidate_bounds=[aa[mask].min(axis=0).tolist(),aa[mask].max(axis=0).tolist()] if mask.any() else [])
 result['nodes']=n.get_node_names();result['cmd_vel_publishers']=n.count_publishers('/cmd_vel');result['command_message_count']=len(cmd);assert result['cmd_vel_publishers']==0;assert len(cmd)==0
except Exception as e:result['error']=repr(e)
finally:
 if shutdown.wait_for_service(timeout_sec=1):
  request=ManageLifecycleNodes.Request();request.command=4;r=wait(shutdown.call_async(request),8);result['lifecycle_shutdown_success']=r.success if r else False
 for p in reversed(processes):
  p.send_signal(signal.SIGINT)
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait();result['cleanup_timeout']=True
 result['launch_returncodes']=[p.returncode for p in processes];n.destroy_node();rclpy.shutdown();(OUT/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
