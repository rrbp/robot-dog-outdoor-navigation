"""Read closed MCAP source/send/receive timestamps without ROS nodes or payload decode."""
from pathlib import Path
import struct,json
ROOT=Path("/home/zhaolab/outdoor_navigation")
RUN=ROOT/"runs/outdoor_field/20261110_212047_150017"
OUTPUT=ROOT/"runs/lio_live_check/current_delay_audit/monitor_fixed_closed_segments.json"
TOPICS={"/sensors/lidar/points","/sensors/imu/data","/lio/odom","/camera/color/image_raw","/camera/aligned_depth_to_color/image_raw","/camera/color/camera_info","/rtabmap/info"}
def stats(values):
 a=sorted(values)
 return {"min":a[0],"median":a[len(a)//2],"p95":a[int(.95*(len(a)-1))],"max":a[-1]}
def summary(rows):
 return {"count":len(rows),"receive_utc_range_s":[rows[0][0]/1e9,rows[-1][0]/1e9],
         "send_minus_source_s":stats([(x[1]-x[2])/1e9 for x in rows]),
         "receive_minus_send_s":stats([(x[0]-x[1])/1e9 for x in rows]),
         "receive_minus_source_s":stats([(x[0]-x[2])/1e9 for x in rows]),
         "source_nonincreasing":sum(b[2]<=a[2] for a,b in zip(rows,rows[1:])),
         "source_interval_max_s":max([(b[2]-a[2])/1e9 for a,b in zip(rows,rows[1:])] or [0]),
         "send_interval_max_s":max([(b[1]-a[1])/1e9 for a,b in zip(rows,rows[1:])] or [0]),
         "receive_interval_max_s":max([(b[0]-a[0])/1e9 for a,b in zip(rows,rows[1:])] or [0])}
result={"run":str(RUN),"segments":{},"skipped_active":[]};combined={}
for path in sorted((RUN/"bag").glob("*.mcap"),key=lambda p:int(p.stem.split("_")[-1])):
 with path.open("rb") as f:
  f.seek(-8,2)
  if f.read(8)!=b"\x89MCAP0\r\n":
   result["skipped_active"].append(path.name);continue
  f.seek(8);channels={};rows={}
  while True:
   b=f.read(9)
   if len(b)!=9:break
   op=b[0];length=struct.unpack_from("<Q",b,1)[0]
   if op==4:
    data=f.read(length);cid=struct.unpack_from("<H",data)[0];n=struct.unpack_from("<I",data,4)[0];channels[cid]=data[8:8+n].decode()
   elif op==5:
    data=f.read(min(34,length));cid,seq,recv,pub=struct.unpack_from("<HIQQ",data);topic=channels.get(cid,"")
    if topic in TOPICS:
     sec,ns=struct.unpack_from("<iI",data,26);rows.setdefault(topic,[]).append([recv,pub,sec*10**9+ns])
    f.seek(length-len(data),1)
   else:f.seek(length,1)
  result["segments"][path.name]={topic:summary(data) for topic,data in rows.items()}
  for topic,data in rows.items():combined.setdefault(topic,[]).extend(data)
result["combined"]={topic:summary(data) for topic,data in combined.items()}
OUTPUT.write_text(json.dumps(result,indent=2))
print(json.dumps({"segments":len(result["segments"]),"skipped_active":result["skipped_active"],"last_segments":list(result["segments"])[-2:],"combined":result["combined"]},indent=2))
