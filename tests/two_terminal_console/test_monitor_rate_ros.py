"""Real isolated ROS load smoke: synthetic IMU/images only, no hardware/control."""
from pathlib import Path
import importlib.util,json,os,tempfile,threading,time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu,Image
from lifecycle_msgs.srv import GetState
from rclpy.qos import qos_profile_sensor_data

assert os.environ.get('ROS_DOMAIN_ID')=='82'
assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
ROOT=Path('/home/zhaolab/outdoor_navigation')
spec=importlib.util.spec_from_file_location('field_session',ROOT/'application/scripts/outdoor_field_session.py')
session=importlib.util.module_from_spec(spec);spec.loader.exec_module(session)
rclpy.init();node=rclpy.create_node('synthetic_monitor_load_smoke')
executor=SingleThreadedExecutor();executor.add_node(node)
counts={'imu':0,'images':0,'services':{name:0 for name in
        ('map_server','planner_server','controller_server','bt_navigator')}}
imu=node.create_publisher(Imu,'/sensors/imu/data',qos_profile_sensor_data)
image=node.create_publisher(Image,'/camera/color/image_raw',qos_profile_sensor_data)
def publish_imu():
    imu.publish(Imu());counts['imu']+=1
def publish_image():
    msg=Image();msg.height=8;msg.width=8;msg.encoding='mono8';msg.step=8;msg.data=bytes(64)
    image.publish(msg);counts['images']+=1
node.create_timer(.005,publish_imu);node.create_timer(1/15,publish_image)
services=[]
for name in counts['services']:
    def callback(request,response,n=name):
        counts['services'][n]+=1;response.current_state.id=3;response.current_state.label='active';return response
    services.append(node.create_service(GetState,'/'+name+'/get_state',callback))
stopping=threading.Event();errors=[];lines=[]
with tempfile.TemporaryDirectory(prefix='field_monitor_rate_domain82_') as folder:
    directory=Path(folder)
    def monitor():
        try:session.monitor_inputs(stopping,lines.append,directory)
        except BaseException as error:errors.append(repr(error))
    thread=threading.Thread(target=monitor);thread.start()
    versions=set();start=time.monotonic();deadline=start+5.2
    try:
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.002)
            status=directory/'runtime_status.json'
            if status.exists():versions.add(status.stat().st_mtime_ns)
        report=json.loads(status.read_text())
    finally:
        stopping.set();thread.join(timeout=5)
        executor.shutdown();node.destroy_node();rclpy.shutdown()
    assert not thread.is_alive() and not errors,errors
    assert counts['imu']>700 and counts['images']>50,counts
    assert 4<=len(versions)<=6,len(versions)
    assert all(3<=count<=6 for count in counts['services'].values()),counts
    assert '/sensors/imu/data' not in report['inputs_missing_or_stale'],report
    assert '/camera/color/image_raw' not in report['inputs_missing_or_stale'],report
    result={'passed':True,'scope':'domain82 synthetic messages + diagnostic only; no hardware/model/control',
            'elapsed_s':time.monotonic()-start,'counts':counts,'json_updates':len(versions),'errors':errors,
            'clean_thread_exit':True}
    output=ROOT/'runs/two_terminal_console';output.mkdir(parents=True,exist_ok=True)
    (output/'monitor_rate_ros_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False))
