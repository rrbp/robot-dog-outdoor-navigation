"""Domain81 synthetic large-sample transport check. No sensors/control/model."""
import os,sys,time,json,struct,subprocess,signal
from pathlib import Path
ROOT=Path("/home/zhaolab/outdoor_navigation")
OUT=ROOT/"runs/lio_live_check/fastdds_transport"
OUT.mkdir(parents=True,exist_ok=True)
if len(sys.argv)>1:
 import rclpy
 from sensor_msgs.msg import PointCloud2
 mode,tag=sys.argv[1:3]
 rclpy.init();n=rclpy.create_node("synthetic_large_"+mode)
 rows=[]
 if mode=="subscriber":
  def cb(data):
   sec,ns=struct.unpack_from("<iI",data,4);rows.append([time.time_ns()-(sec*10**9+ns),len(data)])
  sub=n.create_subscription(PointCloud2,"/transport_candidate/synthetic",cb,10,raw=True)
  end=time.monotonic()+15
  while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
  result={"count":len(rows),"receive_source_age_s":[min(x[0] for x in rows)/1e9,sorted(x[0] for x in rows)[len(rows)//2]/1e9,max(x[0] for x in rows)/1e9] if rows else [],"serialized_sizes":sorted(set(x[1] for x in rows))}
 else:
  pub=n.create_publisher(PointCloud2,"/transport_candidate/synthetic",10)
  end=time.monotonic()+4
  while time.monotonic()<end and pub.get_subscription_count()==0:rclpy.spin_once(n,timeout_sec=.1)
  assert pub.get_subscription_count()>0
  for size in [3*1024*1024,6*1024*1024]:
   m=PointCloud2();m.header.frame_id="synthetic";m.height=1;m.width=size;m.point_step=1;m.row_step=size;m.data=bytes(size)
   for i in range(50):
    now=time.time_ns();m.header.stamp.sec=now//10**9;m.header.stamp.nanosec=now%10**9
    started=time.monotonic();pub.publish(m);rows.append(time.monotonic()-started)
    time.sleep(max(0,.1-(time.monotonic()-started)))
  result={"published":len(rows),"publish_duration_s":[min(rows),sorted(rows)[len(rows)//2],max(rows)]}
 n.destroy_node();rclpy.shutdown();(OUT/(tag+"_"+mode+".json")).write_text(json.dumps(result,indent=2));raise SystemExit()
def env(profile):
 e=dict(os.environ,ROS_DOMAIN_ID="81",ROS_LOCALHOST_ONLY="1",RMW_IMPLEMENTATION="rmw_fastrtps_cpp",RMW_FASTRTPS_USE_QOS_FROM_XML="0")
 e.pop("FASTRTPS_DEFAULT_PROFILES_FILE",None);e.pop("FASTDDS_DEFAULT_PROFILES_FILE",None)
 if profile:e["FASTRTPS_DEFAULT_PROFILES_FILE"]=str(ROOT/"tests/field_readiness/fixtures/field_fastdds_candidate.xml")
 return e
results={}
for tag,pubprofile,subprofile in [("default",False,False),("candidate",True,True),("mixed",True,False)]:
 children=[];files=[]
 try:
  for mode,profile in [("subscriber",subprofile),("publisher",pubprofile)]:
   f=open(OUT/(tag+"_"+mode+".log"),"w");files.append(f)
   children.append(subprocess.Popen([sys.executable,__file__,mode,tag],env=env(profile),stdout=f,stderr=subprocess.STDOUT,start_new_session=True))
   if mode=="subscriber":time.sleep(1)
  # Verify parser really applied the default participant profile from XML.
  if pubprofile:
   time.sleep(3)
   maps=Path("/proc")/str(children[1].pid)/"maps"
   paths=sorted({line.split()[-1] for line in maps.read_text().splitlines() if "/dev/shm/fastrtps_" in line and not line.endswith("_el")})
   results[tag]={"mapped_segment_sizes":[Path(p).stat().st_size for p in paths if Path(p).exists()]}
  for child in children:child.wait(timeout=22)
  results.setdefault(tag,{}).update({"returncodes":[p.returncode for p in children],"publisher":json.loads((OUT/(tag+"_publisher.json")).read_text()),"subscriber":json.loads((OUT/(tag+"_subscriber.json")).read_text())})
  assert all(p.returncode==0 for p in children),results[tag]
  assert results[tag]["subscriber"]["count"]>=95,results[tag]
  if pubprofile:assert max(results[tag]["mapped_segment_sizes"])>=64*1024*1024,results[tag]
 finally:
  for child in children:
   if child.poll() is None:
    os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=5)
  for f in files:f.close()
 (OUT/"result.json").write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
