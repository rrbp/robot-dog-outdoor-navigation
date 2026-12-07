"""Real ROS executive services + fake Nav2/base in isolated localhost domain.
The fixture creates no socket to the robot and no velocity publisher.
"""
import os,time,json,threading
from pathlib import Path
assert os.environ['ROS_DOMAIN_ID']=='119' and os.environ['ROS_LOCALHOST_ONLY']=='1'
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
import dog_nav_nodes.nav_executive as installed_executive
NavExecutive=installed_executive.NavExecutive
import hashlib
installed_path=Path(installed_executive.__file__)
print('INSTALLED_EXECUTIVE',str(installed_path),hashlib.sha256(installed_path.read_bytes()).hexdigest(),flush=True)


rclpy.init(args=['--ros-args','-p','navigation_mode:=grid','-p','map_meta:=/home/zhaolab/outdoor_navigation/maps/lite3_480s_stride4/map_meta.yaml',
                 '-p','robot_base_frame:=nav_base','-p','base_state_topic:=/dog/base_state'])
fixture=Node('offline_control_fixture');cb=ReentrantCallbackGroup();ex=NavExecutive()
armed=True;arm_delay=0.;arm_reject=False;fake_ready=True;publish_base=True;position=[0.,0.];delay=0.;finish=False;abort_active=False;accepted=[];canceled=[];arm_calls=0;reject=False
base=fixture.create_publisher(BaseState,'/dog/base_state',10);loc=fixture.create_publisher(LocalizationStatus,'/localization/status',10)
phase=fixture.create_publisher(String,'/navigation/execution',10);tf=TransformBroadcaster(fixture)
def status():
    m=BaseState();m.connected=True;m.ready=fake_ready;m.armed=armed;m.stamp=fixture.get_clock().now().to_msg()
    if publish_base:base.publish(m)
    l=LocalizationStatus();l.state='OK';l.score=1.;l.stamp=m.stamp;loc.publish(l)
    t=TransformStamped();t.header.stamp=m.stamp;t.header.frame_id='map';t.child_frame_id='nav_base';t.transform.translation.x=position[0];t.transform.translation.y=position[1];t.transform.rotation.w=1.;tf.sendTransform(t)
fixture.create_timer(.05,status,callback_group=cb)
def arm(req,res):
    global armed,arm_calls
    time.sleep(arm_delay);armed=not arm_reject;arm_calls+=1;res.success=armed;return res
def disarm(req,res):
    global armed
    armed=False;res.success=True;return res
fixture.create_service(Trigger,'/lite3_base_bridge/arm',arm,callback_group=cb)
fixture.create_service(Trigger,'/lite3_base_bridge/disarm',disarm,callback_group=cb)
def goal(req):
    time.sleep(delay);return GoalResponse.REJECT if reject else GoalResponse.ACCEPT
def execute(handle):
    accepted.append({'position':position.copy(),'stamp':handle.request.pose.header.stamp})
    stamp=handle.request.pose.header.stamp
    phase.publish(String(data=json.dumps(dict(phase='FOLLOWING',goal_sec=stamp.sec,goal_nanosec=stamp.nanosec))))
    while not handle.is_cancel_requested and not finish and not abort_active:time.sleep(.02)
    result=NavigateToPose.Result()
    if handle.is_cancel_requested:
        time.sleep(.15);handle.canceled();canceled.append(stamp)
    elif abort_active:
        result.error_code=104;result.error_msg='no valid control';handle.abort()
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
    # A new destination does not implicitly arm a disarmed robot.
    replacement=next(p for p in ex.pkg.places if p.get('approach_pose') and p['place_id']!=place['place_id'])
    old_calls=arm_calls
    blocked=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=replacement['place_id']))
    assert not blocked.accepted and blocked.reject_reason=='BASE_NOT_READY'
    assert ex.active is task and task.state=='PAUSED' and arm_calls==old_calls
    report['new_goal_does_not_bypass_disarmed_base']=True
    # Once explicitly armed, a rejected replacement preserves the old paused task.
    armed=True;time.sleep(.2);reject=True
    rejected=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=replacement['place_id']))
    assert not rejected.accepted and ex.active is task and task.state=='PAUSED'
    report['replacement_rejection_preserves_paused_goal']=True
    reject=False
    replaced=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=replacement['place_id']))
    assert replaced.accepted and ex.active.place_id==replacement['place_id'] and task.state=='CANCELED'
    wait_until(lambda:len(accepted)==3)
    report['paused_goal_atomic_replacement']={'old_state':task.state,'new_place_id':ex.active.place_id,'new_task_id':ex.active.task_id}
    # Active tasks still require explicit cancel; ordinary new requests cannot overlap.
    blocked=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert not blocked.accepted and blocked.reject_reason=='TASK_ALREADY_ACTIVE'
    report['active_goal_not_implicitly_replaced']=True
    cancel=call(CancelNavigation,'/nav_executive/cancel_navigation');assert cancel.canceled and ex.active is None
    # Pending acceptance: pause during the server reply delay must cancel the late goal.
    canceled_before=len(canceled);accepted_before=len(accepted)
    armed=True;time.sleep(.2);delay=1.
    client=fixture.create_client(StartNavigation,'/nav_executive/start_navigation',callback_group=cb)
    f=client.call_async(StartNavigation.Request(place_id=place['place_id']))
    wait_until(lambda:ex.goal_request_pending)
    call(Trigger,'/nav_executive/pause_navigation');wait_until(f.done)
    wait_until(lambda:len(accepted)==accepted_before+1 and len(canceled)==canceled_before+1)
    wait_until(lambda:ex.goal_handle is None and not ex.goal_request_pending)
    assert ex.active and ex.active.state=='PAUSED' and not armed
    assert not f.result().accepted and f.result().reject_reason=='PAUSED_DURING_ACCEPTANCE'
    report['pause_before_acceptance_cancels_late_goal']={'accepted_goal_count':len(accepted),'cancelled_goal_count':len(canceled),'reply':f.result().reject_reason}
    call(CancelNavigation,'/nav_executive/cancel_navigation')
    # Field explicit goals recover a disarmed base without a separate arm UI.
    delay=0.;ex.auto_arm_on_goal=True
    armed=False;time.sleep(.2);before_calls=arm_calls
    r=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert r.accepted and arm_calls==before_calls+1
    original=ex.active
    # Actual action ABORTED is terminal and Continue creates a fresh task.
    abort_active=True
    wait_until(lambda:original.state=='FAILED')
    abort_active=False
    assert original.state=='FAILED' and ex.active is None
    position[:]=[3.,2.]
    r=call(Trigger,'/nav_executive/resume_navigation')
    assert r.success and ex.active.task_id!=original.task_id and ex.active.place_id==original.place_id
    wait_until(lambda:accepted[-1]['position']==[3.,2.])
    assert original.state=='FAILED' and original.has_last_error
    report['continue_failed_creates_new_task_from_current']={'previous_task_id':original.task_id,'new_task_id':ex.active.task_id,'xy':accepted[-1]['position'],'previous_failure_preserved':True}
    canceled_task=ex.active
    assert call(CancelNavigation,'/nav_executive/cancel_navigation').canceled
    armed=False;time.sleep(.2)
    assert call(Trigger,'/nav_executive/resume_navigation').success
    assert ex.active.task_id!=canceled_task.task_id and canceled_task.state=='CANCELED'
    report['continue_canceled_creates_new_task']=True
    assert call(CancelNavigation,'/nav_executive/cancel_navigation').canceled
    # Read-only queries never arm or submit a goal.
    armed=False;time.sleep(.2);before_calls=arm_calls;before_goals=len(accepted)
    call(GetRobotState,'/nav_executive/get_robot_state');call(GetNavStatus,'/nav_executive/get_nav_status');time.sleep(.3)
    assert not armed and before_calls==arm_calls and before_goals==len(accepted)
    report['field_queries_never_arm']=True
    # Base readiness/freshness is rechecked; a request cannot resurrect missing hardware.
    fake_ready=False;time.sleep(.2)
    r=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert not r.accepted and arm_calls==before_calls
    fake_ready=True;publish_base=False;time.sleep(1.2)
    r=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert not r.accepted and arm_calls==before_calls
    publish_base=True;time.sleep(.2)
    report['unready_or_stale_base_not_armed']=True
    arm_reject=True
    r=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert not r.accepted and r.reject_reason=='BASE_ARM_FAILED'
    arm_reject=False
    assert ex.active is None
    report['arm_rejection_preserves_terminal_history']=True
    # Stop during an in-flight arm must win, including delayed successful replies.
    arm_delay=.6;before_goals=len(accepted)
    client=fixture.create_client(StartNavigation,'/nav_executive/start_navigation',callback_group=cb)
    f=client.call_async(StartNavigation.Request(place_id=place['place_id']))
    wait_until(lambda:ex.arm_request_pending)
    call(Trigger,'/nav_executive/pause_navigation')
    wait_until(f.done);time.sleep(.3)
    assert not f.result().accepted and not armed and len(accepted)==before_goals
    fixture.destroy_client(client);arm_delay=0.
    report['stop_wins_inflight_arm']=True
    # After that stop a fresh explicit goal can run immediately.
    r=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert r.accepted
    assert call(CancelNavigation,'/nav_executive/cancel_navigation').canceled
    report['new_goal_after_stop_succeeds']=True
    # A late arm acknowledgement after timeout is revoked and never sends a goal.
    armed=False;time.sleep(.2);arm_delay=2.4;before_goals=len(accepted)
    r=call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id']))
    assert not r.accepted and r.reject_reason=='BASE_ARM_FAILED'
    wait_until(lambda:not ex.arm_request_pending);time.sleep(.3)
    assert not armed and len(accepted)==before_goals
    arm_delay=0.
    report['late_arm_after_timeout_disarmed_no_goal']=True
    # Continue immediately after Pause absorbs the normal action cancellation delay.
    assert call(StartNavigation,'/nav_executive/start_navigation',StartNavigation.Request(place_id=place['place_id'])).accepted
    task=ex.active
    assert call(Trigger,'/nav_executive/pause_navigation').success
    assert call(Trigger,'/nav_executive/resume_navigation').success
    assert ex.active is task
    assert call(CancelNavigation,'/nav_executive/cancel_navigation').canceled
    report['immediate_continue_waits_cancel_ack']=True
    # Stop between selecting the last terminal task and resubmitting its target wins.
    original_start=ex._start_navigation;selected_retry=threading.Event();release_retry=threading.Event()
    def delayed_retry(req,res,expected_epoch=None):
        selected_retry.set();assert release_retry.wait(3)
        return original_start(req,res,expected_epoch=expected_epoch)
    ex._start_navigation=delayed_retry
    before_goals=len(accepted);before_calls=arm_calls
    client=fixture.create_client(Trigger,'/nav_executive/resume_navigation',callback_group=cb)
    f=client.call_async(Trigger.Request());assert selected_retry.wait(3)
    call(CancelNavigation,'/nav_executive/cancel_navigation')
    release_retry.set();wait_until(f.done);ex._start_navigation=original_start
    assert not f.result().success and len(accepted)==before_goals and arm_calls==before_calls
    time.sleep(.2)
    fixture.destroy_client(client)
    report['stop_wins_between_terminal_selection_and_retry']=True
    (Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/executive')/'installed_integration.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
finally:
    finish=True;time.sleep(.3);executor.shutdown(timeout_sec=2);thread.join();server.destroy();ex.destroy_node();fixture.destroy_node();rclpy.shutdown()
