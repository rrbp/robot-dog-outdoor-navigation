"""Read-only probe of an already running field session; source field_env.sh first.

Creates only /agent/user_text publisher, for two explicit read-only questions.
Never starts a process/service/model or publishes poses, TF, goals or velocity.
"""
from pathlib import Path
from datetime import datetime,timezone
import json,os,threading,time,yaml
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import PointCloud2,Imu,Image,CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rtabmap_msgs.msg import Info,RGBDImage
from dog_nav_interfaces.msg import BaseState,LocalizationStatus
from dog_nav_interfaces.srv import GetRobotState,ListPlaces
from lifecycle_msgs.srv import GetState

ROOT=Path('/home/zhaolab/outdoor_navigation')
SAMPLE_SECONDS=45
LIFECYCLE=('map_server','planner_server','controller_server','smoother_server',
           'behavior_server','bt_navigator','velocity_smoother','collision_monitor')
TOPICS={'/sensors/lidar/points':PointCloud2,'/sensors/imu/data':Imu,
        '/camera/color/image_raw':Image,'/camera/aligned_depth_to_color/image_raw':Image,
        '/camera/color/camera_info':CameraInfo,'/lio/odom':Odometry,
        '/lio/cloud_deskewed':PointCloud2,'/odom':Odometry,'/rtabmap/info':Info,
        '/rtabmap/rgbd_image':RGBDImage,'/navigation/obstacles':PointCloud2,
        '/dog/base_state':BaseState,'/localization/status':LocalizationStatus,
        '/localization/state':String}
COMMANDS=('/cmd_vel_nav','/cmd_vel_smoothed','/grid_nav/cmd_vel')


def snapshot(path):
    try:return json.loads(path.read_text())
    except (OSError,ValueError) as error:return {'unavailable':str(error)}


def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='0'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    run=Path((ROOT/'runs/outdoor_field/latest_run.txt').read_text().strip())
    output=run/'readiness_probe';output.mkdir(exist_ok=True)
    meta=yaml.safe_load((ROOT/'maps/lite3_480s_stride4/map_meta.yaml').read_text())
    annotations=yaml.safe_load((ROOT/'maps/lite3_480s_stride4'/meta['annotations']).read_text())['annotations']
    names=[place['name'] for place in annotations]
    result={'scope':'existing domain0 session; observations and read-only Agent/service queries; no goals/no control',
            'run_dir':str(run),'start_utc':datetime.now(timezone.utc).isoformat(),
            'sample_seconds':SAMPLE_SECONDS,'expected_map_version':meta['map_version'],'expected_places':names,
            'manifest_start':snapshot(run/'manifest.json'),
            'clock_start':snapshot(Path('/run/dognav-time-sync/status.json')),
            'runtime_start':snapshot(run/'runtime_status.json'),'queries':[]}
    rclpy.init();node=rclpy.create_node('field_readiness_readonly_probe')
    executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node)
    mutex=threading.Lock();stats={};traces=[];replies=[];subscriptions=[]
    safety={'base_samples':0,'ever_armed':False,'ever_in_control':False,'nonzero_base_commands':0,
            'velocity_samples':0,'nonzero_velocity_messages':0}
    for topic in (*TOPICS,*COMMANDS):
        stats[topic]={'messages':0,'stamped':0,'duplicates':0,'backwards':0,'last_stamp_ns':None,
                      'age_min_s':None,'age_max_s':None,'publisher_counts':[],'publishers':[]}
    def observe(topic,message):
        with mutex:
            state=stats[topic];state['messages']+=1
            stamp=message.header.stamp if hasattr(message,'header') else getattr(message,'stamp',None)
            if stamp is not None:
                ns=stamp.sec*1_000_000_000+stamp.nanosec
                previous=state['last_stamp_ns']
                if previous is not None:
                    state['duplicates']+=int(ns==previous);state['backwards']+=int(ns<previous)
                age=(node.get_clock().now().nanoseconds-ns)/1e9
                state['age_min_s']=age if state['age_min_s'] is None else min(age,state['age_min_s'])
                state['age_max_s']=age if state['age_max_s'] is None else max(age,state['age_max_s'])
                state['stamped']+=1;state['last_stamp_ns']=ns
            if topic=='/dog/base_state':
                safety['base_samples']+=1
                safety['ever_armed']|=message.armed;safety['ever_in_control']|=message.in_control
                safety['nonzero_base_commands']+=int(any(abs(v)>1e-9 for v in (message.cmd_vx,message.cmd_vy,message.cmd_wz)))
                result['last_base_state']=dict(message_to_ordereddict(message))
            elif topic in COMMANDS:
                safety['velocity_samples']+=1
                safety['nonzero_velocity_messages']+=int(any(abs(v)>1e-9 for v in
                    (message.linear.x,message.linear.y,message.linear.z,message.angular.x,message.angular.y,message.angular.z)))
            elif topic=='/localization/status':result['last_localization_status']=dict(message_to_ordereddict(message))
            elif topic=='/localization/state':result['last_localization_state']=message.data
    for topic,kind in {**TOPICS,**{topic:Twist for topic in COMMANDS}}.items():
        subscriptions.append(node.create_subscription(kind,topic,lambda msg,t=topic:observe(t,msg),qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(String,'/agent/reply',lambda msg:replies.append(msg.data),10))
    subscriptions.append(node.create_subscription(String,'/agent/tool_trace',lambda msg:traces.append(json.loads(msg.data)),50))
    user=node.create_publisher(String,'/agent/user_text',10)
    thread=threading.Thread(target=executor.spin);thread.start()
    clients=[]
    def call(kind,name,timeout=8):
        client=node.create_client(kind,name)
        # Retain clients until executor shutdown: destroying one from this
        # thread while its response callback is finishing races rclpy waitsets.
        clients.append(client)
        if not client.wait_for_service(timeout_sec=timeout):return {'error':'service unavailable'}
        future=client.call_async(kind.Request());deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline:time.sleep(.05)
        if not future.done():return {'error':'service timeout'}
        return dict(message_to_ordereddict(future.result()))
    def publishers():
        for topic in stats:
            infos=node.get_publishers_info_by_topic(topic)
            with mutex:
                stats[topic]['publisher_counts'].append(len(infos))
                stats[topic]['publishers']=[{'name':info.node_name,'namespace':info.node_namespace,
                                            'gid':list(info.endpoint_gid)} for info in infos]
    try:
        time.sleep(3) # DDS discovery, excluded from publisher sampling.
        deadline=time.monotonic()+SAMPLE_SECONDS
        while time.monotonic()<deadline:publishers();time.sleep(1)
        result['lifecycles']={name:call(GetState,'/'+name+'/get_state') for name in LIFECYCLE}
        result['registry']=call(ListPlaces,'/place_registry/list_places')
        result['robot_before']=call(GetRobotState,'/nav_executive/get_robot_state')
        for text,expected in (
            ('只读查询：请调用get_robot_state告诉我当前位置和定位状态，不要导航或执行任何控制。','get_robot_state'),
            ('只读查询：请调用list_places列出当前地图所有地点，不要导航或执行任何控制。','list_places')):
            before=len(replies);user.publish(String(data=text));deadline=time.monotonic()+60
            trace=None
            while time.monotonic()<deadline:
                trace=next((item for item in reversed(traces) if item.get('user_text')==text),None)
                if trace and len(replies)>before:break
                time.sleep(.1)
            result['queries'].append({'text':text,'expected_tool':expected,'trace':trace,
                                      'reply':replies[-1] if len(replies)>before else None})
        result['robot_after']=call(GetRobotState,'/nav_executive/get_robot_state')
        publishers()
        result['checks']={
            'all_inputs_received':all(stats[topic]['messages']>0 for topic in TOPICS),
            'unique_input_publishers':all(set(stats[topic]['publisher_counts'])=={1} for topic in TOPICS),
            'stamps_strictly_increasing':all(stats[topic]['duplicates']==stats[topic]['backwards']==0 for topic in TOPICS),
            'stamped_input_age_within_5s':all(-1<=stats[topic]['age_min_s']<=stats[topic]['age_max_s']<=5
                for topic in TOPICS if stats[topic]['stamped']),
            'base_observed_disarmed_zero_commands':safety['base_samples']>0 and not any(
                safety[key] for key in ('ever_armed','ever_in_control','nonzero_base_commands','nonzero_velocity_messages')),
            'map_server_active':result['lifecycles']['map_server'].get('current_state',{}).get('id')==3,
            'registry_current_six_places':len(names)==6 and result['registry'].get('map_version')==meta['map_version']
                and [item['name'] for item in result['registry'].get('places',[])]==names,
            'robot_current_map':result['robot_after'].get('map_version')==meta['map_version'],
            'no_active_navigation_task':all(not result[key].get('active_task_id') and 'error' not in result[key]
                for key in ('robot_before','robot_after')),
            'readonly_real_tool_calls':all(q['trace'] and q['trace'].get('calls') and
                q['expected_tool'] in {c['name'] for c in q['trace']['calls']} and
                {c['name'] for c in q['trace']['calls']}<={'get_robot_state','list_places'} for q in result['queries']),
            'list_reply_all_current_places':all(name in (result['queries'][-1]['reply'] or '') for name in names)}
        list_trace=result['queries'][-1]['trace'] or {}
        list_calls=[call for call in list_trace.get('calls',[]) if call['name']=='list_places']
        result['checks']['list_tool_result_matches_registry']=bool(list_calls) and all(
            call.get('result',{}).get('map_version')==meta['map_version'] and
            [place['name'] for place in call.get('result',{}).get('places',[])]==names for call in list_calls)
        result['passed']=all(result['checks'].values())
    except Exception as error:result.update(passed=False,error=repr(error))
    finally:
        executor.shutdown();thread.join(timeout=5);node.destroy_node();rclpy.shutdown()
        result.update(topics=stats,safety=safety,traces=traces,replies=replies,
                      clock_end=snapshot(Path('/run/dognav-time-sync/status.json')),
                      runtime_end=snapshot(run/'runtime_status.json'),end_utc=datetime.now(timezone.utc).isoformat())
        destination=output/'verification.json';destination.write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps({'passed':result.get('passed'),'checks':result.get('checks'),'error':result.get('error'),
                          'report':str(destination)},ensure_ascii=False),flush=True)
    return 0 if result.get('passed') else 1


if __name__=='__main__':raise SystemExit(main())
