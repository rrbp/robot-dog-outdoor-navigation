"""Dependency ownership/startup checks; all Docker/ROS process calls are mocked."""
from pathlib import Path
import importlib.util
import io
import json
import subprocess
import threading
import os
import sys
import time
import types
import pytest

ROOT=Path('/home/zhaolab/outdoor_navigation')
spec=importlib.util.spec_from_file_location('startup_under_test',ROOT/'application/scripts/outdoor_field_session.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def inspection(running=True):
    return subprocess.CompletedProcess([],0,json.dumps([{'Id':'owned-test-id','Config':{'Cmd':['vllm','serve',m.MODEL_NAME]},'State':{'Running':running}}]),'')

def test_reuses_ready_model_without_touching_docker(tmp_path,monkeypatch):
    monkeypatch.setattr(m,'available_models',lambda:[m.MODEL_NAME])
    monkeypatch.setattr(m.subprocess,'run',lambda *a,**kw:pytest.fail('Docker must not be called'))
    manifest={};m.ensure_model(tmp_path,manifest,threading.Event(),lambda _:None)
    assert manifest['model']['started_by_session'] is False


def test_only_lio_routine_console_output_is_filtered():
    assert not m.echo_session_line('session','[fastlivo_mapping-8] | ICP time: 12.3 |')
    assert m.echo_session_line('session','[fastlivo_mapping-8] [WARN] IMU gap')
    assert m.echo_session_line('session','[fastlivo_mapping-8] [ERROR] input failed')
    assert m.echo_session_line('session','[fastlivo_mapping-8] IMU Initial Done')
    assert m.echo_session_line('session','[INFO] [fastlivo_mapping-8]: process started with pid [42]')
    assert m.echo_session_line('session','[camera_driver-2] received color frame')
    assert m.echo_session_line('recorder','[fastlivo_mapping-8] anything')

def test_other_model_is_not_replaced(tmp_path,monkeypatch):
    monkeypatch.setattr(m,'available_models',lambda:['someone-elses-model'])
    manifest={}
    with pytest.raises(RuntimeError,match='其他模型'):m.ensure_model(tmp_path,manifest,threading.Event(),lambda _:None)
    assert manifest['model']['started_by_session'] is False

@pytest.mark.parametrize('already_running',[True,False])
def test_waits_for_existing_or_starts_stopped_container(tmp_path,monkeypatch,already_running):
    responses=iter([[],[m.MODEL_NAME]]);monkeypatch.setattr(m,'available_models',lambda:next(responses))
    commands=[]
    def run(command,**kw):
        commands.append(command)
        return inspection(already_running) if command[:2]==['docker','inspect'] else subprocess.CompletedProcess(command,0)
    monkeypatch.setattr(m.subprocess,'run',run);manifest={}
    m.ensure_model(tmp_path,manifest,threading.Event(),lambda _:None)
    assert manifest['model']['started_by_session'] is (not already_running)
    assert (['docker','start','owned-test-id'] in commands) is (not already_running)

def test_creates_model_when_absent(tmp_path,monkeypatch):
    responses=iter([[],[m.MODEL_NAME]]);monkeypatch.setattr(m,'available_models',lambda:next(responses))
    commands=[];inspects=0
    def run(command,**kw):
        nonlocal inspects
        commands.append(command)
        if command==['docker','inspect','dognav-vllm']:
            inspects+=1
            return subprocess.CompletedProcess(command,1,'','absent') if inspects==1 else inspection()
        return subprocess.CompletedProcess(command,0)
    monkeypatch.setattr(m.subprocess,'run',run);manifest={}
    m.ensure_model(tmp_path,manifest,threading.Event(),lambda _:None)
    assert commands[1][0]=='bash' and commands[1][-1]==m.MODEL_NAME
    assert manifest['model']['started_by_session'] is True

def test_failed_model_exits_before_ros(tmp_path,monkeypatch):
    monkeypatch.setattr(m,'available_models',lambda:[])
    monkeypatch.setattr(m.subprocess,'run',lambda command,**kw:
        subprocess.CompletedProcess(command,0,'false\n','') if '--format' in command else inspection())
    with pytest.raises(RuntimeError,match='已退出'):
        m.ensure_model(tmp_path,{},threading.Event(),lambda _:None)

def test_clock_ready_and_waiting_are_distinct(tmp_path,monkeypatch):
    status=tmp_path/'clock.json';monkeypatch.setattr(m,'CLOCK_STATUS',status)
    status.write_text(json.dumps({'ready':True}));lines=[]
    m.wait_for_clock(threading.Event(),lines.append);assert lines==['时间同步已就绪']
    status.write_text(json.dumps({'ready':False,'phase':'waiting_lidar'}))
    stop=threading.Event();lines=[]
    def waiting(line):lines.append(line);stop.set()
    m.wait_for_clock(stop,waiting)
    assert len(lines)==1 and 'waiting_lidar' in lines[0]

@pytest.mark.parametrize('owned_model',[True,False])
def test_main_cleanup_only_stops_owned_resources(tmp_path,monkeypatch,owned_model):
    monkeypatch.setattr(m,'ROOT',tmp_path)
    clock=tmp_path/'clock.json';clock.write_text('{"ready": true}')
    monkeypatch.setattr(m,'CLOCK_STATUS',clock)
    monkeypatch.setattr(m,'prepare',lambda directory:{'start_utc':'2026-11-10T00:00:00+00:00',
        'commands':{'bag':['fake-recorder'],'launch':['fake-session']}})
    monkeypatch.setattr(m,'ensure_model',lambda directory,manifest,*a:
        manifest.update(model={'started_by_session':owned_model,'container_id':'owned-test-id'}))
    monkeypatch.setattr(m,'wait_for_clock',lambda *a:None)
    monkeypatch.setattr(m,'monitor_inputs',lambda *a:None)
    monkeypatch.setattr(m,'stop_process_group',lambda process,*a:process.wait())
    monkeypatch.setattr(m.signal,'signal',lambda *a:None)
    monkeypatch.setattr(m.sys,'argv',['field_session'])
    commands=[]
    class Process:
        def __init__(self,command,**kw):
            self.command=command;self.stdout=io.StringIO('');self.returncode=0 if command==['fake-session'] else None
        def poll(self):return self.returncode
        def send_signal(self,sig):self.returncode=0
        def wait(self,**kw):self.returncode=0;return 0
    monkeypatch.setattr(m.subprocess,'Popen',Process)
    def run(command,**kw):commands.append(command);return subprocess.CompletedProcess(command,0)
    monkeypatch.setattr(m.subprocess,'run',run)
    m.main()
    assert commands[0][3]=='/lite3_base_bridge/disarm'
    assert (['docker','stop','--timeout','15','owned-test-id'] in commands) is owned_model
    assert not any('/arm'==word for command in commands for word in command)
    latest=(tmp_path/'runs/outdoor_field/latest_run.txt').read_text().strip()
    assert json.loads((Path(latest)/'manifest.json').read_text())['phase']=='failed'


def test_clock_stale_ready_is_rejected(tmp_path,monkeypatch):
    status=tmp_path/'clock.json';status.write_text('{"ready":true,"reason":"locked"}')
    monkeypatch.setattr(m,'CLOCK_STATUS',status)
    os.utime(status,(time.time()-30,time.time()-30))
    ready,reason=m.clock_state()
    assert not ready and 'stale_status' in reason and 'locked' in reason
    status.write_text('{partial')
    assert m.clock_state()[0] is False


def test_second_session_exits_before_prepare(tmp_path,monkeypatch,capsys):
    monkeypatch.setattr(m,'ROOT',tmp_path)
    parent=tmp_path/'runs/outdoor_field';parent.mkdir(parents=True)
    lock=parent/'session.lock'
    process=subprocess.Popen([sys.executable,'-c',
        'import fcntl,time,sys; f=open(sys.argv[1],"w"); fcntl.flock(f,fcntl.LOCK_EX); '
        'f.write("pid=123 run=existing status=manifest log=terminal"); f.flush(); print("locked",flush=True); time.sleep(30)',str(lock)],stdout=subprocess.PIPE,text=True)
    try:
        assert process.stdout.readline().strip()=='locked'
        monkeypatch.setattr(m,'prepare',lambda *a:pytest.fail('duplicate must not prepare/start anything'))
        assert m.main()==2
        assert 'pid=123' in capsys.readouterr().out
    finally:process.terminate();process.wait()


def test_clock_monotonic_heartbeat_rejects_old_boot(tmp_path,monkeypatch):
    status=tmp_path/'clock.json';monkeypatch.setattr(m,'CLOCK_STATUS',status)
    report={'ready':True,'host_mono_ns':time.monotonic_ns(),'boot_id':'previous-boot'}
    status.write_text(json.dumps(report))
    assert m.clock_state()==(False,'stale_status: boot_id mismatch')
    report['boot_id']=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    report['host_mono_ns']=time.monotonic_ns()-10_000_000_000
    status.write_text(json.dumps(report))
    assert m.clock_state()[0] is False
    report['host_mono_ns']=time.monotonic_ns();status.write_text(json.dumps(report))
    assert m.clock_state()[0] is True


def test_legacy_clock_monotonic_heartbeat_without_boot_id(tmp_path,monkeypatch):
    status=tmp_path/'clock.json';monkeypatch.setattr(m,'CLOCK_STATUS',status)
    report={'ready':True,'host_mono_ns':time.monotonic_ns()}
    status.write_text(json.dumps(report))
    assert m.clock_state()[0] is True
    os.utime(status,(time.time()-10,time.time()-10))
    assert m.clock_state()[0] is False
    report['host_mono_ns']=time.monotonic_ns()-10_000_000_000
    status.write_text(json.dumps(report))
    assert m.clock_state()[0] is False


def test_cleanup_signals_group_when_parent_already_exited(monkeypatch):
    calls=[]
    class Exited:
        pid=12345
        def poll(self):return 1
        def wait(self):return 1
    def kill(pid,sig):
        calls.append(sig)
        if len(calls)>2:raise ProcessLookupError
    monkeypatch.setattr(m.os,'killpg',kill)
    m.stop_process_group(Exited(),lambda *a:None,'test')
    assert calls[:2]==[0,m.signal.SIGTERM]


def test_monitor_full_inputs_without_map_match_is_not_sensor_failure(tmp_path,monkeypatch):
    stop=threading.Event();topics=[]
    def module(name,**values):
        value=types.ModuleType(name);value.__dict__.update(values)
        monkeypatch.setitem(sys.modules,name,value);return value
    message=type('Message',(),{})
    service=type('GetState',(),{'Request':message})
    module('sensor_msgs.msg',**{name:message for name in ('PointCloud2','Imu','Image','CameraInfo')})
    module('nav_msgs.msg',Odometry=message)
    module('rtabmap_msgs.msg',RGBDImage=message,Info=message)
    module('dog_nav_interfaces.msg',LocalizationStatus=message)
    module('lifecycle_msgs.srv',GetState=service)
    module('rclpy.qos',qos_profile_sensor_data=object())
    module('rclpy.signals',SignalHandlerOptions=types.SimpleNamespace(NO=0))
    class Node:
        def create_subscription(self,kind,topic,callback,qos,**kw):
            topics.append(topic);callback(types.SimpleNamespace(state='NO_MATCH'));return object()
        def create_client(self,*a):return types.SimpleNamespace(service_is_ready=lambda:False)
        def destroy_node(self):pass
    class Executor:
        def __init__(self,**kw):pass
        def add_node(self,node):pass
        def spin_once(self,**kw):stop.set()
        def shutdown(self):pass
    module('rclpy.executors',SingleThreadedExecutor=Executor)
    module('rclpy',context=types.SimpleNamespace(Context=object),init=lambda **kw:None,
           create_node=lambda *a,**kw:Node(),spin_once=lambda *a,**kw:stop.set(),shutdown=lambda **kw:None)
    monkeypatch.setattr(m,'clock_state',lambda:(True,'locked'))
    m.monitor_inputs(stop,lambda *a:None,tmp_path)
    report=json.loads((tmp_path/'runtime_status.json').read_text())
    assert report['inputs_missing_or_stale']==[]
    assert report['phase']=='waiting_lifecycle'
    assert report['localization']['state']=='NO_MATCH'
    assert '等待地图定位' in report['waiting_reason']
    assert {'/camera/color/camera_info','/rtabmap/rgbd_image','/rtabmap/info','/odom'}<=set(topics)
    assert not (tmp_path/'runtime_status.json.tmp').exists()
