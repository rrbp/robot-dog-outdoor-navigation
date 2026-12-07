from pathlib import Path
import json,collections
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
ROOT=Path('/home/zhaolab/outdoor_navigation')
BAG=ROOT/'runs/web_console/4d79c41720934ab69bc6c1ec75eb04ec/field_b9fe8f1842c340669bf28c5409b060c7/bag'
OUT=ROOT/'runs/nav_review_20261117_11/scenes';OUT.mkdir(parents=True,exist_ok=True)
result=[]
for path in sorted(BAG.glob('*.mcap'),key=lambda p:int(p.stem.split('_')[-1])):
    r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/navigation/terrain_diagnostics']))
    while r.has_next():
        topic,raw,ns=r.read_next();data=deserialize_message(raw,String).data
        try:data=json.loads(data)
        except ValueError:pass
        result.append([ns/1e9,data])
with (OUT/'terrain_diagnostics.jsonl').open('w') as f:
    for row in result:f.write(json.dumps(row)+'\n')
summary=dict(samples=len(result),examples=result[:2])
if result and isinstance(result[0][1],dict):
    summary['source_counts']=dict(collections.Counter(x.get('source','unknown') for _,x in result))
    for source in summary['source_counts']:
        rows=[(t,x) for t,x in result if x.get('source','unknown')==source]
        summary[source]=dict(receive_gaps_p50_p95_max=np.quantile(np.diff([r[0] for r in rows]),[.5,.95,1]).tolist())
        for key in rows[0][1]:
            if all(isinstance(x.get(key),(int,float)) and not isinstance(x[key],bool) for _,x in rows):
                summary[source][key+'_min_p50_p95_max']=np.quantile([x[key] for _,x in rows],[0,.5,.95,1]).tolist()
(OUT/'terrain_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
