"""Mock ROS clients only: admission and late response handling, no robot I/O."""
import sys,threading,time
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'application/web_console'))
from field_agent import FieldAgent
from server import Handler

def fixture():
    f=FieldAgent.__new__(FieldAgent)
    f.lock=threading.Lock();f.configuration_lock=threading.Lock()
    f.session='s';f.session_epoch=1;f.revoked=False;f.authorized=False;f.saw_armed=False
    f.pending=None;f.base=NS(armed=False,ready=False)
    f.voice_publisher=Mock();f.voice_publisher.get_subscription_count.return_value=1
    f.pause_order=f.pause_inflight=0
    f.node=Mock();f.node.get_clock().now().nanoseconds=100
    f.seq=0;f.events=deque();f.pause_client=object();f.resume_client=object()
    return f

def test_chat_remains_available_after_disarm():
    f=fixture();assert f.send('现在是什么状态') == {"success": True, "user_seq": 1}
    f.voice_publisher.publish.assert_called_once()

def test_resume_timeout_requests_pause_instead_of_leaving_late_goal():
    f=fixture();f._call=Mock(side_effect=[(None,'timeout'),(NS(success=True),'')])
    assert not f.resume(epoch=1)['success']
    assert f._call.call_args_list[-1].args[0] is f.pause_client
    assert not f.authorized

def test_stop_during_resume_invalidates_successful_response():
    f=fixture()
    def rpc(client,*args,**kwargs):
        if client is f.resume_client:f.revoked=True
        return NS(success=True,message='ok'),''
    f._call=Mock(side_effect=rpc)
    assert not f.resume(epoch=1)['success']
    assert f._call.call_args_list[-1].args[0] is f.pause_client

def test_resume_rpc_does_not_hold_http_control_lock():
    lock=threading.Lock();f=fixture();f.configuration_epoch=lambda:1
    def resume(*args,**kwargs):
        assert lock.acquire(False),'status/stop/heartbeat would be blocked'
        lock.release();return {'success':True}
    f.resume=resume
    state=dict(phase='field_navigating',session_id='s',map_version='v',inputs={'phase':'running'})
    app=NS(field=f,control=lock,workflow=NS(closing=threading.Event(),snapshot=lambda:state),
           field_owner='test',field_deadline=time.monotonic()+10)
    handler=Handler.__new__(Handler);handler.server=app;handler.headers={'X-Console-Client':'test'};handler.respond=Mock()
    handler.field_api(['resume'],{'session_id':'s','map_version':'v'})
    handler.respond.assert_called_once_with({'success':True},200)
