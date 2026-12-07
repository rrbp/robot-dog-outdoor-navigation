"""Real ROS service/event snapshot, isolated loopback domain; no robot nodes."""
import os, tempfile, time
from pathlib import Path
import yaml
assert os.environ.get('ROS_DOMAIN_ID') == '191' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from outdoor_navigation.parameter_snapshot import ParameterSnapshot
rclpy.init();source=Node('audit_parameter_source');observer=Node('audit_parameter_observer')
source.declare_parameter('test_limit', .4);source.declare_parameter('test_sources', ['lidar','rgbd'])
executor=SingleThreadedExecutor();executor.add_node(source);executor.add_node(observer)
with tempfile.TemporaryDirectory() as folder:
 p=Path(folder)/'params.yaml';snap=ParameterSnapshot(observer,p,names=['audit_parameter_source'])
 def until(check):
  deadline=time.monotonic()+5
  while time.monotonic()<deadline:
   executor.spin_once(timeout_sec=.05)
   if p.exists() and check(yaml.safe_load(p.read_text())):return
  raise AssertionError(p.read_text() if p.exists() else 'No snapshot')
 until(lambda d:d['_snapshot']['node_status']['/audit_parameter_source']=='captured')
 d=yaml.safe_load(p.read_text());assert d['/audit_parameter_source']['ros__parameters']['test_sources']==['lidar','rgbd']
 source.set_parameters([Parameter('test_limit',value=.7)])
 until(lambda d:d['/audit_parameter_source']['ros__parameters']['test_limit']==.7)
 # Force the event-before-older-service-response ordering.
 from rcl_interfaces.msg import ParameterEvent
 from rcl_interfaces.srv import GetParameters
 from rclpy.task import Future
 key='/audit_parameter_source';snap.pending_changes[key]={}
 event=ParameterEvent();event.node=key
 event.changed_parameters=[Parameter('test_limit',value=.9).to_parameter_msg()]
 event.deleted_parameters=[Parameter('test_sources').to_parameter_msg()]
 snap.changed(event)
 response=GetParameters.Response();response.values=[Parameter('test_limit',value=.4).get_parameter_value(),Parameter('test_sources',value=['old']).get_parameter_value()]
 old=Future();old.set_result(response);snap.received(key,['test_limit','test_sources'],old)
 assert snap.values[key]['test_limit']==.9 and 'test_sources' not in snap.values[key]
 print('PASS actual ROS list/get parameters and subsequent event update')
 print('PASS newer event/deletion survives an older GetParameters response')
executor.shutdown();source.destroy_node();observer.destroy_node();rclpy.shutdown()
