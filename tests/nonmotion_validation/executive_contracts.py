import json,time,threading
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from dog_nav_nodes.place_registry import PlaceRegistry
from dog_nav_nodes.nav_executive import NavExecutive
from dog_nav_interfaces.srv import FindPlace,StartNavigation,PreviewRoute,CancelNavigation
from dog_nav_interfaces.msg import LocalizationStatus
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init(args=['--ros-args','-p','map_root:=/home/zhaolab/outdoor_navigation/navigation_agent/maps/sample','-p','base_state_topic:=/nonmotion/base'])
a=PlaceRegistry();b=NavExecutive();n=Node('nonmotion_probe');ex=MultiThreadedExecutor(num_threads=6)
for x in [a,b,n]:ex.add_node(x)
t=threading.Thread(target=ex.spin);t.start()
out={'domain':95,'evidence':'production nodes with synthetic sample map, localhost DDS; no bridge, agent or Nav2','cases':{}}
def call(k,typ,path,**kw):
 c=n.create_client(typ,path);assert c.wait_for_service(timeout_sec=5)
 q=typ.Request()
 for key,v in kw.items():setattr(q,key,v)
 f=c.call_async(q)
 while not f.done():time.sleep(.02)
 out['cases'][k]=dict(message_to_ordereddict(f.result()))
try:
 pid=b.pkg.places[0]['place_id']
 call('place_lookup',FindPlace,'/place_registry/find_place',query=b.pkg.places[0]['name'])
 call('unknown_loc',StartNavigation,'/nav_executive/start_navigation',place_id=pid)
 lp=n.create_publisher(LocalizationStatus,'/localization/status',10)
 for state in ['DEGRADED','LOST','NO_MATCH','OK']:
  for i in range(5):lp.publish(LocalizationStatus(state=state));time.sleep(.1)
  call(state,StartNavigation,'/nav_executive/start_navigation',place_id=pid)
 call('preview',PreviewRoute,'/nav_executive/preview_route',place_id=pid)
 call('cancel_idle',CancelNavigation,'/nav_executive/cancel_navigation')
finally:
 ex.shutdown();t.join()
 for x in [a,b,n]:x.destroy_node()
 rclpy.shutdown()
 open('/home/zhaolab/outdoor_navigation/tests/output/nonmotion_validation/executive/ros_contracts.json','w').write(json.dumps(out,ensure_ascii=False,indent=2))
print(json.dumps(out,ensure_ascii=False))