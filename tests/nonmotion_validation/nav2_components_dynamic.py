import os,time,json,subprocess,pathlib,struct,math
os.environ.update(ROS_DOMAIN_ID='94',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOCALHOST_ONLY='1')
import rclpy,yaml
from geometry_msgs.msg import Twist,TransformStamped,PoseStamped
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import OccupancyGrid,Odometry,Path
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from rclpy.action import ActionClient
from nav2_msgs.action import FollowPath
ROOT=pathlib.Path('/home/zhaolab/outdoor_navigation');OUT=ROOT/'tests/output/nonmotion_validation/nav2_components';OUT.mkdir(parents=True,exist_ok=True)
CFG=ROOT/'navigation_agent/src/dog_nav_bringup/config'
rclpy.init();n=rclpy.create_node('nonmotion_components_probe');tf=TransformBroadcaster(n);stf=StaticTransformBroadcaster(n)
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
mp=n.create_publisher(OccupancyGrid,'/nonmotion_test/map',q);cp=n.create_publisher(PointCloud2,'/nonmotion_test/cloud',10);op=n.create_publisher(Odometry,'/nonmotion_test/odom',10);vp=n.create_publisher(Twist,'/nonmotion_test/collision/input',10)
maps={};vel=[];foot=[];procs=[];logs=[];phase='clear';result={'domain':94,'synthetic':True,'discovery':'LOCALHOST'}
for key in ['local_costmap','global_costmap']:
 n.create_subscription(OccupancyGrid,'/'+key+'/costmap',lambda m,k=key:maps.__setitem__(k,m),q)
n.create_subscription(Twist,'/nonmotion_test/collision/output',lambda m:vel.append([phase,m.linear.x,m.angular.z]),100)
n.create_subscription(Twist,'/nonmotion_test/controller/output',lambda m:result.setdefault('controller_samples',[]).append([m.linear.x,m.linear.y,m.angular.z]),100)
from geometry_msgs.msg import PolygonStamped
n.create_subscription(PolygonStamped,'/local_costmap/published_footprint',lambda m:foot.append([[p.x,p.y] for p in m.polygon.points]),10)
def tick(duration,obstacle=None,command=False):
 end=time.monotonic()+duration
 while time.monotonic()<end:
  stamp=n.get_clock().now().to_msg(); t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='map';t.child_frame_id='odom';t.transform.rotation.w=1.;stf.sendTransform(t)
  t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='odom';t.child_frame_id='base_link';t.transform.rotation.w=1.;tf.sendTransform(t)
  od=Odometry();od.header.stamp=stamp;od.header.frame_id='odom';od.child_frame_id='base_link';od.pose.pose.orientation.w=1.;op.publish(od)
  cloud=PointCloud2();cloud.header.stamp=stamp;cloud.header.frame_id='base_link';cloud.height=1;cloud.fields=[PointField(name=a,offset=i*4,datatype=7,count=1) for i,a in enumerate('xyz')];cloud.point_step=12
  # Clear rays to 5 m; target points clustered to satisfy collision min_points=6.
  x=5. if obstacle is None else obstacle
  pts=[(x,y*x/1.5,.4) for y in [-.10,-.07,-.04,0.,.04,.07,.10,.12]]
  if obstacle is None:pts=[(5.,i*.005,.4) for i in range(-200,201)]
  cloud.width=len(pts);cloud.row_step=12*len(pts);cloud.data=b''.join(struct.pack('fff',*p) for p in pts);cloud.is_dense=True;cp.publish(cloud)
  if command:
   v=Twist();v.linear.x=.3;vp.publish(v)
  rclpy.spin_once(n,timeout_sec=.04)
def start(pkg,exe,name):
 log=open(OUT/(name+'.log'),'w');logs.append(log)
 args=['/opt/ros/jazzy/lib/'+pkg+'/'+exe,'--ros-args','--params-file',str(CFG/'nav2_params.yaml'),'--params-file',str(CFG/'nav2_params_lite3.yaml'),'-r','__node:='+name,'-r','/sensors/lidar/points:=/nonmotion_test/cloud','-r','map:=/nonmotion_test/map','-r','/map:=/nonmotion_test/map','-r','odom:=/nonmotion_test/odom','-r','/odom:=/nonmotion_test/odom','-r','cmd_vel:=/nonmotion_test/controller/output','-r','cmd_vel_smoothed:=/nonmotion_test/collision/input']
 if name=='collision_monitor':args+=['-p','cmd_vel_in_topic:=/nonmotion_test/collision/input','-p','cmd_vel_out_topic:=/nonmotion_test/collision/output','-r','/nonmotion_test/controller/output:=/nonmotion_test/collision/output']
 p=subprocess.Popen(args,stdout=log,stderr=log);procs.append(p)
def transition(name,ident):
 c=n.create_client(ChangeState,'/'+name+'/change_state');assert c.wait_for_service(timeout_sec=15),name
 req=ChangeState.Request();req.transition.id=ident;f=c.call_async(req)
 end=time.monotonic()+20
 while not f.done() and time.monotonic()<end:tick(.1)
 assert f.done() and f.result().success,(name,ident)
def summary(key):
 m=maps[key];return {'width':m.info.width,'height':m.info.height,'lethal':sum(v==100 for v in m.data),'inflated':sum(0<v<100 for v in m.data),'max':max(m.data),'target_lethal':sum(m.data[j*m.info.width+i]==100 for j in range(m.info.height) for i in range(m.info.width) if 1.3<m.info.origin.position.x+(i+.5)*m.info.resolution<1.7 and abs(m.info.origin.position.y+(j+.5)*m.info.resolution)<.2)}
try:
 grid=OccupancyGrid();grid.header.frame_id='map';grid.info.resolution=.05;grid.info.width=200;grid.info.height=200;grid.info.origin.position.x=-5.;grid.info.origin.position.y=-5.;grid.info.origin.orientation.w=1.;grid.data=[0]*40000;mp.publish(grid)
 start('nav2_controller','controller_server','controller_server');start('nav2_planner','planner_server','planner_server');tick(2)
 for name in ['controller_server','planner_server']:transition(name,1);transition(name,3)
 tick(3)
 for node in ['controller_server','local_costmap/local_costmap','global_costmap/global_costmap','planner_server']:
  dump=subprocess.run(['ros2','param','dump','/'+node],capture_output=True,text=True,timeout=10);(OUT/(node.replace('/','_')+'_effective.yaml')).write_text(dump.stdout)
 result['clear_maps']={k:summary(k) for k in maps}
 phase='obstacle';tick(3,1.5);result['marked_maps']={k:summary(k) for k in maps};result['footprint']=foot[-1] if foot else None
 phase='clear';tick(3);result['cleared_maps']={k:summary(k) for k in maps}
 start('nav2_collision_monitor','collision_monitor','collision_monitor');tick(1);transition('collision_monitor',1);transition('collision_monitor',3)
 phase='free';tick(2,None,True);phase='near';tick(2,.45,True);phase='free_after';tick(2,None,True)
 result['collision_samples']=vel
 result['collision_summary']={p:{'count':len([v for v in vel if v[0]==p]),'min_vx':min([v[1] for v in vel if v[0]==p],default=None),'max_vx':max([v[1] for v in vel if v[0]==p],default=None)} for p in ['free','near','free_after']}
 action=ActionClient(n,FollowPath,'/follow_path');assert action.wait_for_server(timeout_sec=5)
 goal=FollowPath.Goal();goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker';goal.path.header.frame_id='odom'
 for i in range(41):
  pose=PoseStamped();pose.header.frame_id='odom';pose.pose.position.x=i*.05;pose.pose.orientation.w=1.;goal.path.poses.append(pose)
 f=action.send_goal_async(goal);tick(2)
 result['controller_goal_accepted']=f.done() and f.result().accepted
 if f.done() and f.result().accepted:f.result().cancel_goal_async();tick(.5)
 result['controller_finite']=bool(result.get('controller_samples')) and all(math.isfinite(v) for s in result['controller_samples'] for v in s)
except Exception as e:result['error']=repr(e)
finally:
 for p in procs:p.terminate()
 for p in procs:
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:p.kill();p.wait()
 for log in logs:log.close()
 n.destroy_node();rclpy.shutdown();(OUT/'components_result.json').write_text(json.dumps(result,indent=2))
print(json.dumps({k:v for k,v in result.items() if k not in ['collision_samples','controller_samples']}))


