"""Real LLM + isolated read-only registry/Agent; no Nav2, base, sensors or goals."""
from pathlib import Path
import json,os,signal,subprocess,threading,time,yaml
os.environ.update(ROS_DOMAIN_ID='88',ROS_LOCALHOST_ONLY='1')
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from dog_nav_agent.backend_ros import RosBackend

ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'runs/qwen4b_switch_20261116/list_places';OUT.mkdir(parents=True,exist_ok=True)
META=ROOT/'maps/lite3_480s_stride4/map_meta.yaml'
meta=yaml.safe_load(META.read_text())
annotations=yaml.safe_load((META.parent/meta['annotations']).read_text())['annotations']
names=[p['name'] for p in annotations]
rclpy.init();node=rclpy.create_node('list_places_readonly_probe')
executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node)
thread=threading.Thread(target=executor.spin);thread.start()
backend=RosBackend(node);publisher=node.create_publisher(String,'/agent/user_text',10)
replies=[];traces=[]
node.create_subscription(String,'/agent/reply',lambda m:replies.append(m.data),10)
node.create_subscription(String,'/agent/tool_trace',lambda m:traces.append(json.loads(m.data)),10)
owned=[];logs=[]
result={'scope':'domain88 localhost; only read-only registry/Agent/probe; shared existing real model',
        'map_meta':str(META),'expected_names':names,'queries':[]}
try:
    for executable,args in [
        (ROOT/'navigation_agent/install/dog_nav_nodes/lib/dog_nav_nodes/place_registry',
         ['--ros-args','-p','navigation_mode:=grid','-p','map_meta:='+str(META)]),
        (ROOT/'navigation_agent/install/dog_nav_agent/lib/dog_nav_agent/agent_node',
         ['--ros-args','--params-file',str(ROOT/'navigation_agent/src/dog_nav_bringup/config/agent_params.yaml')])]:
        log=(OUT/(executable.name+'.log')).open('w');logs.append(log)
        owned.append(subprocess.Popen([str(executable),*args],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    assert backend.clients['list_places'].wait_for_service(timeout_sec=20)
    response=backend.call('list_places',{})
    assert [p['name'] for p in response['places']]==names,response
    assert response['map_version']==meta['map_version'] and 'error' not in response
    result['service_response']=response
    deadline=time.monotonic()+20
    while publisher.get_subscription_count()==0 and time.monotonic()<deadline:time.sleep(.1)
    assert publisher.get_subscription_count()>0
    for text in ['地图上有哪些地方我们可以去','查询一下地图里有哪些地点','我都不知道地图有哪些地点，无法指定想去的地方']:
        before=len(replies);publisher.publish(String(data=text));deadline=time.monotonic()+45
        while len(replies)==before and time.monotonic()<deadline:time.sleep(.1)
        assert len(replies)>before,'No reply for '+text
        time.sleep(.2)
        trace=next(t for t in reversed(traces) if t.get('user_text')==text)
        reply=replies[-1];calls=trace['calls']
        assert calls and {c['name'] for c in calls}=={'list_places'},trace
        assert all(name in reply for name in names),reply
        assert '图书馆' not in reply and '食堂' not in reply,reply
        assert trace.get('grounded_readonly_reply') is True,trace
        result['queries'].append({'text':text,'reply':reply,'trace':trace})
    result['nodes']=node.get_node_names()
    assert not any(name in result['nodes'] for name in ('lite3_base_bridge','controller_server','nav_executive'))
    result['cmd_publishers']={topic:node.count_publishers(topic) for topic in ('/cmd_vel','/grid_nav/cmd_vel')}
    assert all(count==0 for count in result['cmd_publishers'].values())
    result['passed']=True
except Exception as error:
    result.update(passed=False,error=repr(error))
finally:
    for process in reversed(owned):
        if process.poll() is None:process.send_signal(signal.SIGINT)
        try:process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.terminate();process.wait(timeout=5);result['forced_stop']=True
    result['exit_codes']=[p.returncode for p in owned]
    for log in logs:log.close()
    executor.shutdown();thread.join(timeout=3);node.destroy_node();rclpy.shutdown()
    (OUT/'real_model_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps({'passed':result['passed'],'queries':len(result['queries']),'exit_codes':result['exit_codes'],'error':result.get('error')},ensure_ascii=False))
assert result['passed'],result.get('error')
