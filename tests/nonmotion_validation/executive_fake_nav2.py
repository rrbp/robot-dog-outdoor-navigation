import os,json,time,threading,shutil
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionServer,CancelResponse
from nav2_msgs.action import NavigateToPose,ComputeRoute
from nav2_msgs.srv import DynamicEdges,SetRouteGraph
from dog_nav_nodes.nav_executive import NavExecutive
from dog_nav_nodes.place_registry import PlaceRegistry
from dog_nav_interfaces.srv import *
from dog_nav_interfaces.msg import LocalizationStatus,BaseState,MapUpdateNotice,NavEvent
from rosidl_runtime_py.convert import message_to_ordereddict
root='/home/zhaolab/outdoor_navigation/tests/output/nonmotion_validation/executive'
sample='/home/zhaolab/outdoor_navigation/navigation_agent/maps/sample'
sandbox=root+'/sample_maps'
if os.path.islink(sandbox+'/current'):os.unlink(sandbox+'/current')
shutil.copytree(sample,sandbox,dirs_exist_ok=True,symlinks=True)
gp=sandbox+'/sample-v1/route_graph.geojson'
g=json.load(open(gp))
stairs=next(f for f in g['features'] if 'startid' in f['properties'])
stairs['properties'].setdefault('metadata',{})['class']='stairs'
json.dump(g,open(gp,'w'))
rclpy.init(args=['--ros-args','-p','map_root:='+sandbox,'-p','base_state_topic:=/nonmotion/base'])
a=PlaceRegistry();b=NavExecutive();n=Node('explicit_fake_nav2')
out={'domain':95,'evidence':'SYNTHETIC sample maps and fake Nav2 endpoints only','calls':{},'events':[],'dynamic_edges':[],'graphs':[]}
mode={'finish':False,'loc':'OK','armed':True,'ready':True}
def nav(h):
 while not mode['finish'] and not h.is_cancel_requested:time.sleep(.03)
 if h.is_cancel_requested:h.canceled()
 else:h.succeed()
 return NavigateToPose.Result()
def route(h):
 r=ComputeRoute.Result();h.succeed();return r
servers=[ActionServer(n,NavigateToPose,'navigate_to_pose',nav,cancel_callback=lambda h:CancelResponse.ACCEPT),ActionServer(n,ComputeRoute,'compute_route',route)]
def edges(q,r):
 out['dynamic_edges'].append(dict(message_to_ordereddict(q)));r.success=True;return r
def graph(q,r):
 out['graphs'].append({'path':q.graph_filepath,'content':json.load(open(q.graph_filepath))});r.success=True;return r
services=[n.create_service(DynamicEdges,'/route_server/DynamicEdgesScorer/adjust_edges',edges),n.create_service(SetRouteGraph,'/route_server/set_route_graph',graph)]
n.create_subscription(NavEvent,'/nav_executive/events',lambda m:out['events'].append(dict(message_to_ordereddict(m))),50)
lp=n.create_publisher(LocalizationStatus,'/localization/status',10);bp=n.create_publisher(BaseState,'/nonmotion/base',10);mp=n.create_publisher(MapUpdateNotice,'/map_update_notice',10)
def pub():
 lp.publish(LocalizationStatus(state=mode['loc']));bp.publish(BaseState(armed=mode['armed'],ready=mode['ready']))
n.create_timer(.1,pub)
ex=MultiThreadedExecutor(num_threads=12)
for x in [a,b,n]:ex.add_node(x)
t=threading.Thread(target=ex.spin);t.start()
def call(k,typ,**kw):
 path=('/place_registry/' if typ in [FindPlace,GetPlaceInfo] else '/nav_executive/')+''.join(('_'+c.lower() if c.isupper() else c) for c in typ.__name__).lstrip('_')
 c=n.create_client(typ,path);assert c.wait_for_service(timeout_sec=5)
 q=typ.Request()
 for key,v in kw.items():setattr(q,key,v)
 f=c.call_async(q);end=time.time()+15
 while not f.done() and time.time()<end:time.sleep(.03)
 assert f.done(),k
 out['calls'][k]=dict(message_to_ordereddict(f.result()));return f.result()
try:
 time.sleep(.8);pid=b.pkg.places[0]['place_id'];eid=next(iter(b.pkg.edges))
 call('preview_fake_empty_success',PreviewRoute,place_id=pid)
 call('close',CloseRoad,edge_ids=[eid],reason='synthetic integration',ttl_min=1.)
 call('reopen',ReopenRoad,edge_ids=[eid])
 call('start_fake',StartNavigation,place_id=pid)
 call('active_duplicate',StartNavigation,place_id=pid)
 mode['loc']='NO_MATCH'
 time.sleep(6.2)
 call('active_NO_MATCH_after_6s',GetNavStatus)
 mode['loc']='OK'
 time.sleep(.4)
 call('cancel',CancelNavigation)
 time.sleep(.7)
 call('status_cancel',GetNavStatus)
 mode['finish']=True
 call('start_success',StartNavigation,place_id=pid)
 time.sleep(.7);call('status_success',GetNavStatus)
 mp.publish(MapUpdateNotice(map_dir=sandbox+'/sample-v1',map_version='sample-v1'))
 time.sleep(1.);call('registry_after_switch',FindPlace,query='东门')
 call('robot_after_switch',GetRobotState)
 mp.publish(MapUpdateNotice(map_dir=root+'/does_not_exist',map_version='invalid'))
 time.sleep(.5)
finally:
 ex.shutdown();t.join()
 for s in servers:s.destroy()
 for x in [a,b,n]:x.destroy_node()
 rclpy.shutdown()
 open(root+'/fake_nav2_extended.json','w').write(json.dumps(out,ensure_ascii=False,indent=2))
print(json.dumps({'calls':out['calls'],'events':len(out['events']),'graphs':len(out['graphs'])},ensure_ascii=False))