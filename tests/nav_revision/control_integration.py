"""Real ROS executive services + fake Nav2/base in isolated localhost domain.
The fixture creates no socket to the robot and no velocity publisher.
"""
import os,time,json,threading
from pathlib import Path
assert os.environ['ROS_DOMAIN_ID']=='118' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from nav2_msgs.action import NavigateToPose
from dog_nav_interfaces.msg import BaseState,LocalizationStatus
from dog_nav_interfaces.srv import StartNavigation,GetRobotState,GetNavStatus,CancelNavigation
from std_srvs.srv import Trigger
from std_msgs.msg import String
from dog_nav_nodes.nav_executive import NavExecutive

rclpy.init(args=['--ros-args','-p','navigation_mode:=grid','-p','map_meta:=/home/zhaolab/outdoor_navigation/maps/lite3_480s_stride4/map_meta.yaml',
                 '-p','robot_base_frame:=nav_base','-p','base_state_topic:=/dog/base_state'])
fixture=Node('offline_control_fixture');cb=ReentrantCallbackGroup();ex=NavExecutive()
armed=True;position=[0.,0.];delay=0.;finish=False;accepted=[];canceled=[];arm_calls=0
base=fixture.create_publisher(BaseState,'/dog/base_state',10);loc=fixture.create_publisher(LocalizationStatus,'/localization/status',10)
phase=fixture.create_publisher(String,'/navigation/execution',10);tf=TransformBroadcaster(fixture)
def status():
    m=BaseState();m.connected=m.ready=True;m.armed=armed;m.stamp=fixture.get_clock().now().to_msg();base.publish(m)
    l=LocalizationStatus();l.state='OK';l.score=1.;l.stamp=m.stamp;loc.publish(l)
    t=TransformStamped();t.header.stamp=m.stamp;t.header.frame_id='map';t.child_frame_id='nav_base';t.transform.translation.x=position[0];t.transform.translation.y=position[1];t.transform.rotation.w=1.;tf.sendTransform(t)
fixture.create_timer(.05,status,callback_group=cb)
def arm(req,res):
    global armed,arm_calls
    armed=True;arm_calls+=1;res.success=True;return res
def disarm(req,res):
    global armed
    armed=False;res.success=True;return res
fixture.create_service(Trigger,'/lite3_base_bridge/arm',arm,callback_group=cb)
fixture.create_service(Trigger,'/lite3_base_bridge/disarm',disarm,callback_group=cb)
def goal(req):
    time.sleep(delay);return GoalResponse.ACCEPT
def execute(handle):
    accepted.append({'position':position.copy(),'stamp':handle.request.pose.header.stamp})
    stamp=handle.request.pose.header.stamp
    phase.publish(String(data=json.dumps(dict(phase='FOLLOWING',goal_sec=stamp.sec,goal_nanosec=stamp.nanosec))))
    while not handle.is_cancel_requested and not finish:time.sleep(.02)
    result=NavigateToPose.Result()
    if handle.is_cancel_requested:
        time.sleep(.15);handle.canceled();canceled.append(stamp)
    else:handle.succeed()
    return result
server=ActionServer(fixture,NavigateToPose,'navigate_to_pose',execute_callback=execute,goal_callback=goal,
                    cancel_callback=lambda h:CancelResponse.ACCEPT,callback_group=cb)
executor=MultiThreadedExecutor(num_threads=8);executor.add_node(fixture);executor.add_node(ex)
thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
def wait_until(condition,timeout=5):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        if condition():return
        time.sleep(.02)
    raise AssertionError('condition timed out')
def call(kind,path,req=None,timeout=12):
    client=fixture.create_client(kind,path,callback_group=cb);assert client.wait_for_service(timeout_sec=3)
    f=client.call_async(req or kind.Request());wait_until(f.done,timeout);result=f.result();fixture.destroy_client(client);return result
report={}
try:
    wait_until(lambda:ex.loc_state=='OK' and ex.robot_pose() is not None and ex.base_msg is not None)
    place=next(p for p in ex.pkg.places if p.get('approach_pose'))
    response=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert response.accepted;task=ex.active
    wait_until(lambda:len(accepted)==1)
    paused=call(Trigger,'/nav_executive/pause_navigation');assert paused.success and not armed and ex.active is task and task.state=='PAUSED'
    wait_until(lambda:ex.goal_handle is None)
    query=call(GetRobotState,'/nav_executive/get_robot_state');assert query.has_pose and query.active_task_id==task.task_id
    old_calls=arm_calls;time.sleep(.5);assert arm_calls==old_calls and not armed
    position[:]=[2.,1.];time.sleep(.2)
    delay=.5
    responses=[]
    callers=[threading.Thread(target=lambda:responses.append(call(Trigger,'/nav_executive/resume_navigation'))) for _ in range(2)]
    for caller in callers:caller.start()
    for caller in callers:caller.join()
    assert sum(r.success for r in responses)==1
    delay=0.
    wait_until(lambda:len(accepted)==2);assert accepted[-1]['position']==[2.,1.] and ex.active is task and arm_calls==old_calls+1
    assert accepted[0]['stamp']!=accepted[1]['stamp']
    report['manual_takeover']={'paused_goal_preserved':True,'readonly_query_while_disarmed':True,'no_automatic_resume':True,'resume_start_xy':accepted[-1]['position'],'same_task_id':True,'fresh_goal_stamp':True}
    report['concurrent_resume_sends_one_goal']=True
    # Base fault preserves the task too, without labeling the unknown source as manual.
    armed=False
    wait_until(lambda:task.state=='PAUSED');wait_until(lambda:ex.goal_handle is None)
    assert 'base not armed' in task.pause_reason
    report['base_fault_recoverable']=True
    cancel=call(CancelNavigation,'/nav_executive/cancel_navigation');assert cancel.canceled and ex.active is None
    # Pending acceptance: pause during the server reply delay must cancel the late goal.
    armed=True;time.sleep(.2);delay=1.
    client=fixture.create_client(StartNavigation,'/nav_executive/start_navigation',callback_group=cb)
    f=client.call_async(StartNavigation.Request(place_id=place['place_id']))
    wait_until(lambda:ex.goal_request_pending)
    call(Trigger,'/nav_executive/pause_navigation');wait_until(f.done);wait_until(lambda:len(canceled)>=3)
    assert ex.active and ex.active.state=='PAUSED' and not armed
    report['pause_before_acceptance_cancels_late_goal']=True
    call(CancelNavigation,'/nav_executive/cancel_navigation')
    (Path('/home/zhaolab/outdoor_navigation/runs/nav_revision_20261114')/'control_integration.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
finally:
    finish=True;executor.shutdown(timeout_sec=2);thread.join();server.destroy();ex.destroy_node();fixture.destroy_node();rclpy.shutdown()
