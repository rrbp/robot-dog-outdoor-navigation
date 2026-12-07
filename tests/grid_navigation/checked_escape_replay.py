"""Exercise the installed recovery + smoother + collision monitor on two recorded maps.
Uses an isolated loopback ROS domain, a synthetic odometry integrator and private velocity topics.
Run after the matching extract script in the black box workspace.
"""
from pathlib import Path
import array, json, math, os, subprocess, time, threading
import numpy as np, yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import DriveOnHeading
from nav2_msgs.srv import GetCostmap
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist,TransformStamped,Point32,PolygonStamped
from lifecycle_msgs.srv import ChangeState
from tf2_ros import TransformBroadcaster
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterValue

if os.environ.get('ROS_DOMAIN_ID')!='217' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
 raise RuntimeError('Use private loopback ROS domain 217')
root=Path.cwd()
directory=root/'runs/escape_recovery_1118'
base=root/'navigation_agent/src/dog_nav_bringup/config'
p=yaml.safe_load((base/'nav2_params.yaml').read_text())
def opts(name):return p[name]['ros__parameters'].copy()
params={k:{'ros__parameters':opts(k)} for k in ['behavior_server','velocity_smoother','collision_monitor']}
bs=params['behavior_server']['ros__parameters'];bs.update(behavior_plugins=['checked_escape'],local_frame='nav_odom',global_frame='map',robot_base_frame='nav_base')
vs=params['velocity_smoother']['ros__parameters']
vs.update(min_velocity=[-.1,0.,-.4],max_velocity=[1.,0.,.4],max_accel=[.5,.5,1.],max_decel=[-.8,-.8,-1.],odom_topic='/navigation/odom')
cm=params['collision_monitor']['ros__parameters'];cm.update(yaml.safe_load((base/'lidar_obstacles.yaml').read_text())['collision_monitor']['ros__parameters'])
cm.update(base_frame_id='nav_base',odom_frame_id='nav_odom',cmd_vel_in_topic='/escape_test/smoothed',cmd_vel_out_topic='/escape_test/output')
params_file=directory/'sim_params.yaml';params_file.write_text(yaml.safe_dump(params))

def quat(o,a):o.z=math.sin(a/2);o.w=math.cos(a/2)
def wait(f,t=10):
 end=time.monotonic()+t
 while not f.done() and time.monotonic()<end:time.sleep(.01)
 if not f.done():raise TimeoutError()
 return f.result()

class Scene(Node):
 def __init__(self):
  super().__init__('recorded_escape_scene')
  self.test=None
  self.grids={};self.poses={};self.clouds={};self.cmd=0.;self.drive=False
  self.tf=TransformBroadcaster(self);self.odom=self.create_publisher(Odometry,'/navigation/odom',10)
  self.source={n:self.create_publisher(PointCloud2,'/navigation/'+n,qos_profile_sensor_data) for n in ('planar_obstacles','planar_terrain')}
  self.scan=self.create_publisher(PointCloud2,'/sensors/lidar/points',qos_profile_sensor_data)
  self.foot=self.create_publisher(PolygonStamped,'/local_costmap/published_footprint',10)
  self.server=[]
  for name in ('local_costmap','global_costmap'):
   self.server.append(self.create_service(GetCostmap,'/'+name+'/get_costmap',self.make_grid_cb(name)))
  self.server.append(self.create_service(GetParameters,'/local_costmap/local_costmap/get_parameters',self.dims))
  for topic in ['raw','smoothed','output']:
   self.create_subscription(Twist,'/escape_test/'+topic,lambda msg,t=topic:self.velocity(t,msg),10)
  self.t0=time.monotonic();self.ticknum=0;self.create_timer(.025,self.step)
 def velocity(self,t,msg):
  if self.test is None:return
  self.log.append([round(time.monotonic()-self.t0,4),t,msg.linear.x])
  if t=='output':self.cmd=msg.linear.x
 def load(self,key,case):
  self.test=None;self.cmd=0.;self.distance=0.;self.drive=False
  for scope in ('local_costmap','global_costmap'):
   f=directory/(key+'-'+scope+'.grid')
   vals=[float(x) for x in f.open().readline().split()];nx,ny,r,ox,oy,x,y,a=vals
   m=Costmap();m.header.frame_id='nav_odom' if scope=='local_costmap' else 'map'
   m.metadata.size_x=int(nx);m.metadata.size_y=int(ny);m.metadata.resolution=r
   m.metadata.origin.position.x=ox;m.metadata.origin.position.y=oy;m.metadata.origin.orientation.w=1.
   m.data=np.loadtxt(f,skiprows=1,dtype=np.uint8).reshape(-1).tobytes()
   self.grids[scope]=m;self.poses[scope]=(x,y,a)
  for n in self.source:
   self.clouds[n]=np.load(directory/(key+'-'+n+'.npy')).tolist()
  self.key=float(key)
  self.visibility=json.loads((directory/(key+'-visibility.json')).read_text())
  self.raw_rows=self.visibility['scans'];self.trail=self.visibility['poses']
  self.log=[];self.t0=time.monotonic();self.test=case;self.inject_hazard=False
 def dims(self,req,res):
  res.values=[ParameterValue(type=4,string_value='[[0.2,0.19],[0.2,-0.19],[-0.35,-0.19],[-0.35,0.19]]'),ParameterValue(type=3,double_value=.05)];return res
 def make_grid_cb(self,n):
  def cb(req,res):
   res.map=self.grids[n];res.map.header.stamp=self.get_clock().now().to_msg();return res
  return cb
 def step(self):
  if self.test is None:return
  self.ticknum+=1
  if self.drive:self.distance+=self.cmd*.025
  lx,ly,la=self.poses['local_costmap'];gx,gy,ga=self.poses['global_costmap']
  s=self.get_clock().now().to_msg()
  def tf(parent,child,x,y,a):
   v=TransformStamped();v.header.frame_id=parent;v.child_frame_id=child;v.header.stamp=s
   v.transform.translation.x=x;v.transform.translation.y=y;quat(v.transform.rotation,a);return v
  ang=ga-la;c=math.cos(ang);ss=math.sin(ang)
  x=lx+self.distance*math.cos(la);y=ly+self.distance*math.sin(la)
  # Play the real previous second of poses and rays leading up to the
  # stopped snapshot, then integrate final collision-monitor output.
  hist=self.key+time.monotonic()-self.t0-1.05
  v=self.cmd;w=0.
  if hist<self.key and self.trail:
   rr=min(self.trail,key=lambda r:abs(r[0]-hist))
   x,y,la,v,w=rr[1:]
  scan=min(self.raw_rows,key=lambda r:abs(r['t']-min(self.key,hist)))
  ox,oy=scan['origin'];rays=scan['endpoints']
  if self.test.startswith('injected-'):
   # Known visible rear, for separate motion/cancel/dynamic-obstacle controls.
   rays=[[1.5*math.cos(a),1.5*math.sin(a),-.01] for a in np.linspace(-math.pi,math.pi,720)]
  self.tf.sendTransform([tf('map','nav_odom',gx-c*lx+ss*ly,gy-ss*lx-c*ly,ang),
    tf('nav_odom','nav_base',x,y,la),tf('nav_odom','replay_lidar',ox,oy,0)])
  od=Odometry();od.header.frame_id='nav_odom';od.header.stamp=s;od.child_frame_id='nav_base'
  od.pose.pose.position.x=x;od.pose.pose.position.y=y;quat(od.pose.pose.orientation,la)
  od.twist.twist.linear.x=v;od.twist.twist.angular.z=w;self.odom.publish(od)
  if self.ticknum%4==0:
   h=Header(stamp=s,frame_id='nav_odom')
   self.scan.publish(create_cloud_xyz32(Header(stamp=s,frame_id='replay_lidar'),rays))
   for n,pub in self.source.items():pub.publish(create_cloud_xyz32(h,self.clouds[n]))
   foot=PolygonStamped();foot.header=h
   for dx,dy in ((.25,.24),(.25,-.24),(-.4,-.24),(-.4,.24)):
    foot.polygon.points.append(Point32(x=x+math.cos(la)*dx-math.sin(la)*dy,y=y+math.sin(la)*dx+math.cos(la)*dy))
   self.foot.publish(foot)
 def block(self):
  # Introduce a new obstacle row across the robot's rear, on its remaining swept path.
  for k,m in self.grids.items():
   x,y,a=self.poses[k];r=m.metadata.resolution
   for side in np.arange(-.35,.36,.02):
    xx=x+math.cos(a)*(-.55)-math.sin(a)*side;yy=y+math.sin(a)*(-.55)+math.cos(a)*side
    i=math.floor((xx-m.metadata.origin.position.x)/r);j=math.floor((yy-m.metadata.origin.position.y)/r)
    m.data[j*m.metadata.size_x+i]=254

def main():
 rclpy.init();s=Scene();s.load('1794986065.731','init')
 ex=SingleThreadedExecutor();ex.add_node(s);thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
 procs=[];out=[]
 try:
  def spawn(pkg,exe,name,remaps):
   args=['ros2','run',pkg,exe,'--ros-args','-r','__node:='+name,'--params-file',str(params_file)]
   for remap in remaps:args+=['-r',remap]
   log=(directory/(name+'.log')).open('w')
   # exec the node directly so cleanup targets the actual process.
   args=['/opt/ros/jazzy/lib/'+pkg+'/'+exe]+args[4:]
   procs.append(subprocess.Popen(args,stdout=log,stderr=log))
  spawn('nav2_behaviors','behavior_server','behavior_server',['cmd_vel:=/escape_test/raw'])
  spawn('nav2_velocity_smoother','velocity_smoother','velocity_smoother',['cmd_vel:=/escape_test/raw','cmd_vel_smoothed:=/escape_test/smoothed'])
  spawn('nav2_collision_monitor','collision_monitor','collision_monitor',[])
  for name in params:
   cl=s.create_client(ChangeState,'/'+name+'/change_state');assert cl.wait_for_service(timeout_sec=10),name
   for t in (1,3):
    req=ChangeState.Request();req.transition.id=t;assert wait(cl.call_async(req)).success,(name,t)
  ac=ActionClient(s,DriveOnHeading,'checked_escape');assert ac.wait_for_server(timeout_sec=5)
  for key,case in [('1794986051.075','historical-braked'),('1794986065.731','historical-blind'),('1794986065.731','injected-visible'),('1794985818.822','padding-exit'),('1794985866.770','solid-contact'),('1794986065.731','injected-cancel'),('1794986065.731','injected-obstacle')]:
   s.load(key,case);time.sleep(1.05)
   goal=DriveOnHeading.Goal();goal.target.x=.30;goal.speed=.10;goal.time_allowance.sec=12
   gh=wait(ac.send_goal_async(goal));assert gh.accepted;s.drive=True;future=gh.get_result_async()
   if case in ('injected-cancel','injected-obstacle'):
    end=time.monotonic()+3
    while abs(s.distance)<.04 and time.monotonic()<end:time.sleep(.01)
    if case=='injected-cancel':wait(gh.cancel_goal_async())
    else:s.block()
   result=wait(future,15);time.sleep(.25);s.drive=False
   stats={k:[min([0]+[x for _,t,x in s.log if t==k]),max([0]+[x for _,t,x in s.log if t==k])] for k in ('raw','smoothed','output')}
   row=dict(case=case,source=key,result=result.status,error=result.result.error_code,distance=s.distance,velocity_range=stats,last=s.cmd)
   print(json.dumps(row),flush=True);out.append(row)
   (directory/(case+'.json')).write_text(json.dumps(s.log))
  (directory/'native_results.json').write_text(json.dumps(out,indent=2))
  for row in out:
   assert abs(row["last"])<1e-8, row
   lo,hi=row["velocity_range"]["output"]
   assert lo>=-.100001 and hi<=.100001,row
   case=row["case"];d=row["distance"];status=row["result"]
   if case=="historical-braked":assert -.30<d<0 and status==6,row
   elif case=="historical-blind" or case=="solid-contact":assert d==0 and status==6,row
   elif case=="injected-visible":assert -.32<=d<=-.28 and status==4,row
   elif case=="padding-exit":assert .38<d<.43 and status==4,row
   elif case=="injected-cancel":assert -.12<d<0 and status==5,row
   elif case=="injected-obstacle":assert -.12<d<0 and status==6,row

 finally:
  for p in procs:p.terminate()
  for p in procs:
   try:p.wait(timeout=4)
   except subprocess.TimeoutExpired:p.kill();p.wait()
  ex.shutdown();thread.join(2);s.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
