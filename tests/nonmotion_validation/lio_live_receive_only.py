"""Bounded receive-only LIO test. Starts no robot-control node."""
import os,subprocess,time,signal,json,struct
from pathlib import Path
import rclpy
from sensor_msgs.msg import PointCloud2,Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
root=Path("/home/zhaolab/outdoor_navigation")
out=root/"runs/lio_live_check"/os.environ.get("LIO_CHECK_NAME","baseline")
out.mkdir(parents=True,exist_ok=True)
os.chdir(out)
rclpy.init(); node=rclpy.create_node("lio_live_evidence")
rows={k:[] for k in ["raw","imu","odom","cloud","tf"]}
inject=os.environ.get("LIO_CHECK_INJECT")=="1"
injected=False; first_raw=None
injected_at=None
raw_pub=node.create_publisher(PointCloud2,"/sensors/lidar/points",10)
def stamp(m):return m.header.stamp.sec*1000000000+m.header.stamp.nanosec
def raw(m):
 global first_raw,injected,injected_at
 if first_raw is None:first_raw=m
 if inject and not injected and len(rows["raw"])==100:
  injected=True
  injected_at=stamp(m)
  raw_pub.publish(m)
  raw_pub.publish(first_raw)
 ts=[struct.unpack_from("<d",m.data,i*m.point_step+16)[0] for i in range(m.width*m.height)]
 rows["raw"].append([stamp(m),min(ts),max(ts),len(ts)])
def odom(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation
 rows["odom"].append([stamp(m),p.x,p.y,p.z,q.x,q.y,q.z,q.w])
def tf(m):
 rows["tf"].extend([[stamp(t),t.header.frame_id,t.child_frame_id] for t in m.transforms])
subs=[node.create_subscription(PointCloud2,"/sensors/lidar/points",raw,100),node.create_subscription(Imu,"/sensors/imu/data",lambda m:rows["imu"].append([stamp(m)]),1000),node.create_subscription(Odometry,"/lio/odom",odom,1000),node.create_subscription(PointCloud2,"/lio/cloud_deskewed",lambda m:rows["cloud"].append([stamp(m),m.width*m.height]),100),node.create_subscription(TFMessage,"/tf",tf,1000)]
cmds=[["/usr/bin/python3","-u",str(root/"application/live/nonmotion_imu_bridge.py")],[str(root/"build/native_sensors/nonmotion_lidar_bridge")],[str(root/"install/fast_livo/lib/fast_livo/fastlivo_mapping"),"--ros-args","--params-file",str(root/"third_party/fast_livo/config/jt128_lio.yaml"),"-p","use_sim_time:=false","-p","imu.imu_int_frame:=400"]]
children=[];files=[]
try:
 for i,cmd in enumerate(cmds):
  f=open(out/("process%d.log"%i),"w");files.append(f);children.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True))
 (out/"pids.json").write_text(json.dumps([p.pid for p in children]))
 end=time.monotonic()+40
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
finally:
 for p in children:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in children:
  try:p.wait(timeout=15)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
 for f in files:f.close()
 node.destroy_node();rclpy.shutdown()
 (out/"messages.json").write_text(json.dumps(rows))
 summary={"counts":{k:len(v) for k,v in rows.items()},"exit_codes":[p.returncode for p in children],"nonincreasing":{k:sum(b[0]<=a[0] for a,b in zip(v,v[1:])) for k,v in rows.items()},"owned_processes_exited":all(p.poll() is not None for p in children),"duplicate_and_old_scan_injected":injected}
 if rows["raw"]:summary["header_minus_point_minmax_s"]=[[r[0]/1e9-r[1],r[0]/1e9-r[2]] for r in rows["raw"][:3]]
 if rows["odom"]:
  summary["xyz_span_m"]=[max(r[i] for r in rows["odom"])-min(r[i] for r in rows["odom"]) for i in range(1,4)]
  summary["tf_stamps_match_odom"]=set(r[0] for r in rows["odom"])==set(r[0] for r in rows["tf"])
  summary["cloud_stamps_match_odom"]=set(r[0] for r in rows["odom"])==set(r[0] for r in rows["cloud"])
 (out/"summary.json").write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))

if os.environ.get("LIO_CHECK_NAME") != "baseline":
 assert summary["counts"]["odom"]>200,summary
 assert all(summary["nonincreasing"][k]==0 for k in ("odom","cloud","tf")),summary
 assert summary["tf_stamps_match_odom"] and summary["cloud_stamps_match_odom"],summary
 assert max(abs(r[0]/1e9-r[1]) for r in rows["raw"])<0.000001,summary
 assert max((b[0]-a[0])/1e9 for a,b in zip(rows["odom"],rows["odom"][1:]))<0.3,summary
 if inject:
  assert injected and rows["odom"][-1][0]>injected_at+20000000000,summary
  assert (out/"process2.log").read_text().count("discard non-increasing lidar stamp")==2
