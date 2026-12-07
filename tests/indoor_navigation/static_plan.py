import time,json,subprocess,signal,math,yaml,numpy as np
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/indoor_mapping/static_planning';O.mkdir(parents=True,exist_ok=True)
params={}
def merge(a,b):
 for k,v in b.items():
  if isinstance(v,dict):merge(a.setdefault(k,{}),v)
  else:a[k]=v
for f in ['nav2_params.yaml','nav2_params_lite3.yaml']:merge(params,yaml.safe_load((R/'navigation_agent/src/dog_nav_bringup/config'/f).read_text()))
g=params['global_costmap']['global_costmap']['ros__parameters'];g.update(global_frame='map',robot_base_frame='indoor_preview_base',plugins=['static_layer','inflation_layer'],rolling_window=False);params['planner_server']['ros__parameters']['GridBased']['allow_unknown']=False
params['map_server']={'ros__parameters':{'yaml_filename':str(R/'maps/indoor_192s_v1/nav_grid.yaml')}};params['indoor_preview_manager']={'ros__parameters':{'autostart':True,'node_names':['map_server','planner_server']}}
(O/'params.yaml').write_text(yaml.safe_dump(params));request={'start_recorded_node':8,'start':[.737797,-.018175],'goal_recorded_node':128,'goal':[1.962504,7.603601],'use_start':True,'allow_unknown':False,'scope':'Offline recorded-pose static planning only; named preview frame, no robot pose or hardware'};(O/'request.json').write_text(json.dumps(request,indent=2))
rclpy.init();n=rclpy.create_node('indoor_static_probe');tf=StaticTransformBroadcaster(n);t=TransformStamped();t.header.frame_id='map';t.child_frame_id='indoor_preview_base';t.header.stamp=n.get_clock().now().to_msg();t.transform.translation.x=.737797;t.transform.translation.y=-.018175;t.transform.rotation.w=1.;tf.sendTransform(t)
ac=ActionClient(n,ComputePathToPose,'compute_path_to_pose');cleanup=n.create_client(ManageLifecycleNodes,'/indoor_preview_manager/manage_nodes');latest=[]
n.create_subscription(Costmap,'/global_costmap/costmap_raw',lambda m:latest.append(m),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
processes=[];result={}
def spin(s):
 end=time.monotonic()+s
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def wait(f,s=10):
 end=time.monotonic()+s
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 return f.result() if f.done() else None
try:
 for pkg,exe,name in [('nav2_map_server','map_server','map_server'),('nav2_planner','planner_server','planner_server'),('nav2_lifecycle_manager','lifecycle_manager','indoor_preview_manager')]:processes.append(subprocess.Popen(['/opt/ros/jazzy/lib/'+pkg+'/'+exe,'--ros-args','-r','__node:='+name,'--params-file',str(O/'params.yaml')],stdout=open(O/(name+'.log'),'w'),stderr=subprocess.STDOUT,start_new_session=True))
 spin(8);goal=ComputePathToPose.Goal();goal.use_start=True;goal.planner_id='GridBased'
 for pose,xy in [(goal.start,request['start']),(goal.goal,request['goal'])]:pose.header.frame_id='map';pose.header.stamp=n.get_clock().now().to_msg();pose.pose.position.x,pose.pose.position.y=xy;pose.pose.orientation.w=1.
 assert ac.wait_for_server(timeout_sec=5);h=wait(ac.send_goal_async(goal));r=wait(h.get_result_async());path=np.array([[p.pose.position.x,p.pose.position.y] for p in r.result.path.poses]);result.update(status=r.status,error_code=r.result.error_code,error_msg=r.result.error_msg,poses=len(path),length_m=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()) if len(path)>1 else 0);(O/'path.json').write_text(json.dumps(path.tolist()));spin(2)
 if latest:
  m=latest[-1];a=np.array(m.data).reshape(m.metadata.size_y,m.metadata.size_x);res=m.metadata.resolution;ox=m.metadata.origin.position.x;oy=m.metadata.origin.position.y;np.savez_compressed(O/'costmap.npz',data=a,origin=[ox,oy],resolution=res)
  samples=[]
  for p,q in zip(path,path[1:]):
   for t in np.linspace(0,1,max(2,int(np.linalg.norm(q-p)/.01)+1)):samples.append(p+(q-p)*t)
  costs=[];sweep=[]
  for i,p in enumerate(samples):
   v=np.array(samples[min(i+1,len(samples)-1)])-samples[max(0,i-1)];theta=math.atan2(v[1],v[0]);rot=np.array([[math.cos(theta),-math.sin(theta)],[math.sin(theta),math.cos(theta)]]);xy=np.array([[x,y] for x in np.arange(-.41,.411,.025) for y in np.arange(-.27,.271,.025)])@rot.T+p
   for dest,pts in [(costs,[p]),(sweep,xy)]:
    for q in pts:
     ix=int((q[0]-ox)/res);iy=int((q[1]-oy)/res);dest.append(int(a[iy,ix]) if 0<=ix<a.shape[1] and 0<=iy<a.shape[0] else 255)
  result['center_cost_counts']={str(k):costs.count(k) for k in set(costs)};result['rectangle_sample_counts']={str(k):sweep.count(k) for k in [253,254,255]}
  import matplotlib;matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  fig,ax=plt.subplots(figsize=(9,9));ax.imshow(a,origin='lower',extent=[ox,ox+a.shape[1]*res,oy,oy+a.shape[0]*res],cmap='gray_r');
  if len(path):ax.plot(*path.T,'r-')
  ax.set_aspect('equal');fig.savefig(O/'preview.png',dpi=160)
 result['nodes']=n.get_node_names()
except Exception as e:result['error']=repr(e)
finally:
 if cleanup.wait_for_service(timeout_sec=1):
  q=ManageLifecycleNodes.Request();q.command=4;r=wait(cleanup.call_async(q));result['shutdown_success']=r.success if r else False
 for p in reversed(processes):
  p.send_signal(signal.SIGINT)
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:p.kill();p.wait()
 result['returncodes']=[p.returncode for p in processes];n.destroy_node();rclpy.shutdown();(O/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
