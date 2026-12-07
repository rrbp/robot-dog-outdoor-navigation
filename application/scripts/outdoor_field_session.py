"""One real-time field session with per-run configuration and rosbag diagnostics.

No automatic arm or navigation goal. Ctrl-C disarms before stopping the owned session.
Localization interruption handling is intentionally unchanged, per the user's decision.
"""
from datetime import datetime, timezone
from pathlib import Path
from zoneinfo import ZoneInfo
import hashlib
import fcntl
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
import yaml
from urllib.request import urlopen
from urllib.error import URLError

ROOT = Path('/home/zhaolab/outdoor_navigation')
MAP_META = ROOT / 'maps/lite3_480s_stride4/map_meta.yaml'
RECORD_RAW_SENSORS = True        # enables later replay; images/depth can use many GB
MODEL_NAME = 'Qwen3.5-4B'
MODEL_WAIT_TIMEOUT = 600
CLOCK_STATUS = Path('/run/dognav-time-sync/status.json')
CLOCK_MAX_AGE = 4.0


def clock_state():
    try:
        report=json.loads(CLOCK_STATUS.read_text())
        age=time.time()-CLOCK_STATUS.stat().st_mtime
        if 'host_mono_ns' in report:
            boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            if 'boot_id' in report and report['boot_id']!=boot_id:
                return False,'stale_status: boot_id mismatch'
            mono_age=(time.monotonic_ns()-report['host_mono_ns'])/1e9
            # Legacy status on /run predates boot_id: require both its mtime
            # and monotonic heartbeat to remain fresh during service upgrades.
            if mono_age < -1:
                return False,'stale_status: monotonic heartbeat is in the future'
            age=max(age,mono_age)
    except (OSError,ValueError) as error:
        return False,'status_unavailable: '+str(error)
    details='; '.join(str(key)+'='+str(report[key]) for key in
                     ('phase','reason','carrier','helpers_alive','phc','lidar_state',
                      'lidar_master_offset_ns','ptp_egress_blocked','ptp_port','lidar') if key in report)
    if age < -1 or age > CLOCK_MAX_AGE:
        return False,'stale_status age_s=%.1f; '%age+details
    return bool(report.get('ready')),details


def stop_process_group(process,emit,name):
    """Keep ownership of the process group even after its launch parent exits."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=15)
        except subprocess.TimeoutExpired:pass
    # launch may exit before a crashed/orphaned child; poll() alone cannot prove
    # its group is empty. Every owned Popen starts a dedicated session/group.
    for sig,seconds in ((signal.SIGTERM,5),(signal.SIGKILL,2)):
        try:os.killpg(process.pid,0)
        except ProcessLookupError:break
        emit(name+' remaining process group: '+signal.Signals(sig).name)
        os.killpg(process.pid,sig)
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            try:os.killpg(process.pid,0)
            except ProcessLookupError:break
            time.sleep(.05)
    process.wait()


def monitor_inputs(stopping,emit,directory):
    """Observe data independently of saved-map matching; UNKNOWN can be normal."""
    import rclpy
    from sensor_msgs.msg import PointCloud2,Imu,Image,CameraInfo
    from nav_msgs.msg import Odometry
    from rtabmap_msgs.msg import RGBDImage,Info
    from dog_nav_interfaces.msg import LocalizationStatus
    from std_msgs.msg import String
    from lifecycle_msgs.srv import GetState
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.executors import SingleThreadedExecutor
    context=rclpy.context.Context();rclpy.init(context=context,signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('field_session_diagnostics',context=context)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    seen={};subscriptions=[];localization={'state':'UNKNOWN','received_mono':None}
    for topic,kind in (('/sensors/lidar/points',PointCloud2),('/sensors/imu/data',Imu),
                       ('/camera/color/image_raw',Image),('/camera/aligned_depth_to_color/image_raw',Image),
                       ('/camera/color/camera_info',CameraInfo),('/rtabmap/rgbd_image',RGBDImage),
                       ('/rtabmap/info',Info),('/lio/odom',Odometry),('/odom',Odometry)):
        seen[topic]=None
        subscriptions.append(node.create_subscription(kind,topic,
            lambda msg,t=topic:seen.__setitem__(t,time.monotonic()),qos_profile_sensor_data,raw=True))
    def localization_event(message):
        localization.update(state=message.state,received_mono=time.monotonic())
    subscriptions.append(node.create_subscription(LocalizationStatus,'/localization/status',localization_event,10))
    def localization_health(message):
        report=json.loads(message.data)
        for key in ('navigation_reason','last_native_match_age_s','travel_since_native_match_m'):
            if key in report:localization[key]=report[key]
    subscriptions.append(node.create_subscription(String,'/localization/state',localization_health,10))
    clients={name:node.create_client(GetState,'/'+name+'/get_state') for name in
             ('map_server','planner_server','controller_server','bt_navigator')}
    pending={};states={};last=None;notice=0;next_report=0
    try:
        while not stopping.is_set():
            executor.spin_once(timeout_sec=.2)
            now=time.monotonic()
            # A ready sensor callback returns spin_once immediately. Only the
            # liveness timestamp follows message rate; RPCs and disk IO are 1Hz.
            if now<next_report:continue
            next_report=now+1.0
            for name,client in clients.items():
                if not client.service_is_ready():states[name]='waiting_service'
                future=pending.get(name)
                if future is not None and future.done():
                    try:states[name]=future.result().current_state.label
                    except Exception:states[name]='service_error'
                    del pending[name]
                if name not in pending and client.service_is_ready():
                    pending[name]=client.call_async(GetState.Request())
            missing=[topic for topic,stamp in seen.items() if stamp is None or now-stamp>5]
            inactive={name:states.get(name,'waiting_service') for name in clients
                      if states.get(name)!='active'}
            ready,clock=clock_state()
            loc_age=None if localization['received_mono'] is None else now-localization['received_mono']
            # LocalizationStatus reports current navigation usability. Raw RTAB
            # per-frame matches remain available on /localization/state.
            loc_state=localization['state']
            explanation=('等待地图定位；桌面场景UNKNOWN/NO_MATCH时生命周期等待可预期'
                         if loc_state in ('UNKNOWN','NO_MATCH') else
                         '定位健康检查未通过，请查看/localization/state中的navigation_reason' if loc_state == 'DEGRADED' else
                         '定位可用；未active节点请查看session.log生命周期配置')
            report={'inputs_missing_or_stale':missing,'lifecycle_not_active':inactive,
                    'clock_ready':ready,'clock':clock,
                    'phase':'waiting_inputs' if missing else 'waiting_lifecycle' if inactive else
                            'waiting_clock' if not ready else 'inputs_and_lifecycle_ready',
                    'localization':{'state':loc_state,'event_age_s':loc_age,
                                    'reason':localization.get('navigation_reason'),
                                    'last_match_age_s':localization.get('last_native_match_age_s'),
                                    'travel_since_match_m':localization.get('travel_since_native_match_m')},
                    'waiting_reason':explanation if inactive else '输入/生命周期与地图匹配状态分别报告',
                    'updated_utc':datetime.now(timezone.utc).isoformat()}
            temporary=directory/'runtime_status.json.tmp'
            temporary.write_text(json.dumps(report,ensure_ascii=False,indent=2))
            temporary.replace(directory/'runtime_status.json')
            summary=report['phase']+'; inputs='+str(missing)+'; lifecycle='+str(inactive)+'; clock='+str(ready)+'; localization='+loc_state
            if summary!=last or now-notice>10:
                emit(summary+'; '+report['waiting_reason']+'；保持DISARMED')
                last=summary;notice=now
    finally:
        executor.shutdown();node.destroy_node();rclpy.shutdown(context=context)
TOPICS = [
    '/sensors/lidar/points', '/navigation/ground', '/navigation/terrain_obstacles',
    '/navigation/planar_obstacles', '/navigation/planar_terrain', '/navigation/odom',
    '/navigation/projection', '/navigation/execution',
    '/navigation/terrain_obstacles/lidar', '/navigation/terrain_obstacles/rgbd',
    '/navigation/terrain_diagnostics', '/navigation/controller_diagnostics',
    '/navigation/controller_reference', '/navigation/map_correction',
    '/parameter_events', '/dog/control_mode', '/speed_limit',
    '/rosout', '/agent/user_text', '/agent/reply', '/agent/tool_trace', '/field_console/events',
    '/nav_executive/events', '/nav_executive/active_map',
    '/localization/state', '/localization/status', '/localization/pose',
    '/rtabmap/localization_pose', '/rtabmap/info', '/lio/odom', '/odom',
    '/tf', '/tf_static', '/map',
    '/dog/base_state', '/dog/battery', '/dog/leg_odom',
    '/cmd_vel_nav', '/cmd_vel_smoothed', '/grid_nav/cmd_vel',
    '/plan', '/plan_smoothed', '/local_plan', '/navigation/obstacles',
    '/navigation/path_decision', '/collision_monitor_state',
    '/global_costmap/costmap_raw', '/local_costmap/costmap_raw',
    '/local_costmap/published_footprint', '/navigation/planar_clearing',
    '/global_costmap/costmap', '/global_costmap/costmap_updates',
    '/local_costmap/costmap', '/local_costmap/costmap_updates',
    '/navigate_to_pose/_action/status', '/navigate_to_pose/_action/feedback',
    '/follow_path/_action/status', '/follow_path/_action/feedback',
]
RAW_TOPICS = [
    '/sensors/lidar/points', '/navigation/ground', '/navigation/terrain_obstacles',
    '/navigation/planar_obstacles', '/navigation/planar_terrain', '/navigation/odom',
    '/navigation/projection', '/navigation/execution','/sensors/lidar/points', '/sensors/imu/data', '/camera/color/image_raw',
              '/camera/aligned_depth_to_color/image_raw', '/camera/color/camera_info']


def available_models():
    try:
        with urlopen('http://127.0.0.1:8000/v1/models',timeout=2) as response:
            return [model['id'] for model in json.load(response)['data']]
    except (OSError,URLError,TimeoutError):
        return []


def ensure_model(directory,manifest,stopping,emit):
    """Reuse an existing model; stop only a container this session started."""
    manifest['model']={'name':MODEL_NAME,'started_by_session':False,'container_id':None}
    models=available_models()
    if models:
        if MODEL_NAME not in models:
            raise RuntimeError('8000端口运行的是其他模型，请先处理该服务：'+str(models))
        emit('模型已就绪，复用现有服务')
        return
    inspected=subprocess.run(['docker','inspect','dognav-vllm'],capture_output=True,text=True)
    with (directory/'model_start.log').open('a') as log:
        if inspected.returncode==0:
            container=json.loads(inspected.stdout)[0]
            if MODEL_NAME not in ' '.join(container['Config']['Cmd']):
                raise RuntimeError('dognav-vllm属于其他模型；未替换现有容器')
            manifest['model']['container_id']=container['Id']
            if not container['State']['Running']:
                emit('启动已有模型容器，正在加载模型…')
                manifest['model']['started_by_session']=True
                subprocess.run(['docker','start',container['Id']],stdout=log,stderr=subprocess.STDOUT,check=True)
            else:
                emit('模型容器正在运行，等待服务就绪…')
        else:
            emit('启动本地模型，首次加载需要数分钟…')
            subprocess.run(['bash',str(ROOT/'navigation_agent/scripts/serve_vllm.sh'),MODEL_NAME],
                           stdout=log,stderr=subprocess.STDOUT,check=True,timeout=90)
            inspected=subprocess.run(['docker','inspect','dognav-vllm'],capture_output=True,text=True,check=True)
            container=json.loads(inspected.stdout)[0]
            manifest['model'].update(container_id=container['Id'],started_by_session=True)
    deadline=time.monotonic()+MODEL_WAIT_TIMEOUT
    notice=0
    while not stopping.is_set():
        if MODEL_NAME in available_models():
            emit('模型已就绪')
            return
        state=subprocess.run(['docker','inspect','--format','{{.State.Running}}',manifest['model']['container_id']],
                             capture_output=True,text=True)
        if state.returncode or state.stdout.strip()!='true':
            raise RuntimeError('模型容器已退出，详见本次model.log和model_start.log')
        if time.monotonic()>deadline:
            raise RuntimeError('模型加载超过10分钟，详见本次模型日志')
        if time.monotonic()-notice>10:
            emit('等待模型加载，可在终端二打开对话窗口…');notice=time.monotonic()
        stopping.wait(1)


def wait_for_clock(stopping,emit):
    last=None;notice=0
    while not stopping.is_set():
        ready,phase=clock_state()
        if ready:
            emit('时间同步已就绪')
            return
        if phase!=last or time.monotonic()-notice>10:
            emit('等待雷达时间同步：'+phase+'；请保持设备通电接线，尚未启动运动')
            last=phase;notice=time.monotonic()
        stopping.wait(1)


def bag_command(directory):
    return ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast',
            '--max-bag-size', '1073741824', '--max-cache-size', '134217728',
            '--disable-keyboard-controls', '--include-hidden-topics',
            '-o', str(directory / 'bag'), '--topics'] + TOPICS + (RAW_TOPICS if RECORD_RAW_SENSORS else [])


def prepare(directory):
    from outdoor_navigation.field_profile import write_field_profile

    launch_parameters, profile, profile_sources = write_field_profile(directory)
    meta = yaml.safe_load(MAP_META.read_text())
    snapshot = directory/'map_snapshot';snapshot.mkdir()
    for relative in ['map_meta.yaml', meta['annotations'], meta['nav_grid'],
                     meta['nav_grid_image'], meta['extrinsics'], meta['rtabmap_config']]:
        destination=snapshot/relative;destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(MAP_META.parent/relative,destination)
    provenance={}
    for path in [ROOT/'application/launch/navigation_session.launch.py',
                 ROOT/'application/scripts/outdoor_field_session.py',
                 ROOT/'navigation_agent/src/dog_nav_bringup/launch/grid_stack.launch.py',
                 *profile_sources,
                 ROOT/'navigation_agent/src/dog_nav_base/dog_nav_base/bridge_core.py',
                 ROOT/'navigation_agent/src/dog_nav_base/dog_nav_base/lite3_base_bridge.py',
                 ROOT/'navigation_agent/src/dog_nav_base/dog_nav_base/lite3_protocol.py',
                 ROOT/'navigation_agent/src/dog_nav_interfaces/msg/BaseState.msg',
                 ROOT/'navigation_agent/src/dog_nav_agent/dog_nav_agent/agent_node.py']:
        provenance[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest={'start_utc':datetime.now(timezone.utc).isoformat(),'map_meta':str(MAP_META),
              'map_version':meta['map_version'],**profile,
              'raw_sensors_recorded':RECORD_RAW_SENSORS,
              'ROS_DOMAIN_ID':os.environ.get('ROS_DOMAIN_ID'),'ROS_LOCALHOST_ONLY':os.environ.get('ROS_LOCALHOST_ONLY'),
              'source_hashes':provenance,'localization_interruption_stop':'deferred by user; unchanged',
              'automatic_arm':False,'automatic_navigation_goal':False,
              'automatic_model_start':True,'wait_for_clock_sync':True}
    launch=['ros2','launch','outdoor_navigation','navigation_session.launch.py',
            'map_meta:='+str(MAP_META),'start_sensors:=true','use_sim_time:=false',
            'with_agent:=true','start_base_bridge:=true',
            'sensor_output_dir:='+str(directory/'sensor_status'),
            *(f'{key}:={value}' for key, value in launch_parameters.items())]
    manifest['commands']={'launch':launch,'bag':bag_command(directory)}
    (directory/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    return manifest


def echo_session_line(name,line):
    """Keep complete LIO science output on disk; show its milestones/faults."""
    if name!='session' or not line.startswith('[fastlivo_mapping-'):return True
    message=line.lower()
    return any(marker in message for marker in
               ('warn','error','fatal','initial','first lidar frame','time offset estimation'))


def main():
    parent=ROOT/'runs/outdoor_field';parent.mkdir(parents=True,exist_ok=True)
    # flock is released by the kernel on crash. Never unlink the lock inode.
    with (parent/'session.lock').open('a+') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            lock.seek(0)
            print('已有现场会话；未启动模型或ROS。PID/run/status/log: '+lock.read(),flush=True)
            return 2
        stamp=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
        directory=parent/(stamp+'_'+str(os.getpid()));directory.mkdir()
        lock.seek(0);lock.truncate()
        lock.write(json.dumps({'pid':os.getpid(),'run':str(directory),
            'status':str(directory/'manifest.json'),'log':str(directory/'terminal.log')}));lock.flush()
        return run_session(directory,parent)


def run_session(directory,parent):
    manifest=prepare(directory)
    print('RUN_DIR='+str(directory),flush=True)
    if '--dry-run' in sys.argv:
        print(json.dumps(manifest,ensure_ascii=False,indent=2))
        print('DRY RUN: no ROS, sensor, bridge, model, arm or goal process started')
        return
    (parent/'latest_run.txt').write_text(str(directory)+'\n')
    env=os.environ.copy();env['ROS_LOG_DIR']=str(directory/'ros_logs')
    env['PYTHONUNBUFFERED']='1';env['RCUTILS_COLORIZED_OUTPUT']='0'
    stopping=threading.Event();threads=[];owned={}
    console=(directory/'terminal.log').open('a',buffering=1)
    def emit(message):
        line=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='seconds')+' '+message
        console.write(line+'\n')
        try: print(line,flush=True)
        except (BrokenPipeError,OSError): pass
    def pump(process,name):
        with (directory/(name+'.log')).open('w',buffering=1) as log:
            for line in process.stdout:
                log.write(line)
                if echo_session_line(name,line):emit('['+name+'] '+line.rstrip())
    def start(name,command):
        process=subprocess.Popen(command,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                 text=True,start_new_session=True)
        owned[name]=process
        thread=threading.Thread(target=pump,args=(process,name));thread.start();threads.append(thread)
        return process
    def capture(command,name,timeout=4):
        with (directory/name).open('a') as log:
            try:
                completed=subprocess.run(command,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=timeout)
                emit(name+': returncode='+str(completed.returncode))
            except (subprocess.TimeoutExpired,OSError) as error:emit(name+': '+str(error))
    def stop(name):
        process=owned.get(name)
        if process:
            try:stop_process_group(process,emit,name)
            except ProcessLookupError:process.wait()
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:stopping.set())
    try:
        emit('Real-time field session; bridge starts DISARMED; no goal is issued')
        manifest['phase']='loading_model'
        (directory/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        ensure_model(directory,manifest,stopping,emit)
        if stopping.is_set():return
        manifest['phase']='waiting_clock'
        (directory/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        wait_for_clock(stopping,emit)
        if stopping.is_set():return
        clock=CLOCK_STATUS
        if clock.exists():shutil.copy2(clock,directory/'time_sync_start.json')
        start('recorder',manifest['commands']['bag'])
        time.sleep(1)
        if stopping.is_set():return
        if owned['recorder'].poll() is not None:raise RuntimeError('Recorder exited at startup')
        start('session',manifest['commands']['launch'])
        manifest['phase']='starting_inputs'
        (directory/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        def diagnostics():
            try:monitor_inputs(stopping,emit,directory)
            except Exception as error:
                manifest['error']='输入诊断失败：'+str(error);emit(manifest['error']);stopping.set()
        diagnostic_thread=threading.Thread(target=diagnostics)
        diagnostic_thread.start();threads.append(diagnostic_thread)
        emit('启动进程已创建；等待实际传感器数据和生命周期状态，定位另见/status；当前DISARMED')
        while not stopping.wait(.5):
            for name,process in owned.items():
                if process.poll() is not None:
                    manifest['error']=name+' unexpectedly exited, returncode='+str(process.returncode)
                    emit(manifest['error']);stopping.set()
    except Exception as error:
        manifest['error']=str(error)
        emit('启动/运行失败：'+str(error))
        raise
    finally:
        emit('Stopping: disarm, shut down owned lifecycle nodes, stop launch, flush recorder')
        if 'session' in owned:
            capture(['ros2','service','call','/lite3_base_bridge/disarm','std_srvs/srv/Trigger','{}'],'shutdown.log')
            for manager in ('lifecycle_manager_navigation','lifecycle_manager_local','map_lifecycle_manager'):
                capture(['ros2','service','call','/'+manager+'/manage_nodes',
                         'nav2_msgs/srv/ManageLifecycleNodes','{command: 4}'],'shutdown.log')
        stopping.set()
        stop('session');time.sleep(.5);stop('recorder')
        for thread in threads:thread.join(timeout=2)
        clock=CLOCK_STATUS
        if clock.exists():shutil.copy2(clock,directory/'time_sync_end.json')
        capture(['docker','logs','--since',manifest['start_utc'],'dognav-vllm'],'model.log',timeout=5)
        if manifest.get('model',{}).get('started_by_session'):
            capture(['docker','stop','--timeout','15',manifest['model']['container_id']],
                    'shutdown.log',timeout=25)
        if (directory/'bag').exists():
            capture(['ros2','bag','info',str(directory/'bag')],'bag_info.txt',timeout=5)
        manifest.update(end_utc=datetime.now(timezone.utc).isoformat(),
                        phase='failed' if 'error' in manifest else 'stopped',
                        process_returncodes={name:process.returncode for name,process in owned.items()})
        (directory/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        emit('Saved logs: '+str(directory));console.close()
    return 1 if 'error' in manifest else 0


if __name__=='__main__':
    sys.exit(main())
