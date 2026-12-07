import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav2_msgs.msg import Costmap
root=Path('/home/zhaolab/outdoor_navigation');bag=root/'runs/web_console/8fe50d74ff4843e5b1e85a616811abc4/field_c59447c65f6c4c718a65fd40315f0ff0/bag';out=root/'runs/nav_fix_20261117/tracking_maps';out.mkdir(exist_ok=True)
rows=[]
for i in range(34,44):
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(bag/f'bag_{i}.mcap'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=['/local_costmap/costmap_raw']))
 while r.has_next():
  tp,b,ns=r.read_next();t=ns/1e9
  if not 1794835560<=t<=1794835667:continue
  m=deserialize_message(b,Costmap);p=out/f'{ns}.bin';p.write_bytes(bytes(m.data));md=m.metadata;rows.append([t,md.size_x,md.size_y,md.resolution,md.origin.position.x,md.origin.position.y,str(p)])
(out/'maps.json').write_text(json.dumps(rows));print(len(rows))
