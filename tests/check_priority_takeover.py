"""Offline integration: actual field HTTP/ROS path, synthetic executive inputs, no robot drivers."""
import json
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import String
from std_srvs.srv import Trigger
from dog_nav_interfaces.srv import AgentMotion
from dog_nav_agent.backend_ros import RosBackend
from dog_nav_nodes.nav_executive import NavExecutive

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'application/web_console'))
from server import Handler
from field_agent import FieldAgent
from operator_intent import urgent_pause


def main():
    import os
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID") != "196":
        raise RuntimeError("set localhost-only isolated test domain 196")
    rclpy.init()
    exec_node, web_node = Node("synthetic_takeover_executive"), Node("synthetic_takeover_client")
    actual = NS(lock=threading.RLock(), operator_paused_ns=0, control_epoch=0, active=None,
                goal_handle=None, base_checked=False, event=Mock())
    actual.start_navigation = Mock(side_effect=lambda req, res, expected_epoch: NS(
        accepted=True, task_id="synthetic-fresh-goal", reject_reason=""))
    cb = ReentrantCallbackGroup()
    exec_node.create_service(AgentMotion, "/nav_executive/agent_motion",
                             lambda req,res: NavExecutive.agent_motion(actual,req,res), callback_group=cb)
    exec_node.create_service(Trigger, "/nav_executive/pause_navigation",
                             lambda req,res: NavExecutive.pause_navigation(actual,req,res), callback_group=cb)
    bridge = NS(node=web_node)
    field = FieldAgent(bridge)
    field.set_session("session-A", "map")
    arrived = threading.Event()
    submissions = []
    def received(msg):
        submissions.append(json.loads(msg.data))
        arrived.set()
    web_node.create_subscription(String, "/agent/voice_text", received, 10)
    backend = RosBackend(web_node, cb)
    executor = MultiThreadedExecutor(num_threads=4)
    for n in (exec_node, web_node):
        executor.add_node(n)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        assert field.pause_client.wait_for_service(4.) and backend.motion.wait_for_service(4.)
        for _ in range(100):
            if field.voice_publisher.get_subscription_count():break
            time.sleep(.02)
        state = dict(phase="field_navigating", session_id="session-A",map_version="v1",inputs={"phase":"running"})
        client = "simulated-console-A"
        with ThreadingHTTPServer(("127.0.0.1",0),Handler) as app:
            app.hosts={"127.0.0.1"}; app.field=field;app.control=threading.Lock()
            app.field_owner=client;app.field_deadline=time.monotonic()+100
            app.workflow=NS(closing=threading.Event(),snapshot=lambda:state)
            app.model=NS(snapshot=lambda:{"phase":"ready"})
            threading.Thread(target=app.serve_forever,daemon=True).start()
            def chat(text,order,owner=client):
                body={**state,"source":"voice","text":text,"order":order}
                url="http://127.0.0.1:%d/api/v1/field/chat"%app.server_port
                req=urllib.request.Request(url,json.dumps(body).encode(),headers={
                    "Content-Type":"application/json","X-Console-Client":owner})
                try:
                    with urllib.request.urlopen(req,timeout=8) as reply:return reply.status,json.load(reply)
                except urllib.error.HTTPError as e:return e.code,json.load(e)
            assert chat("带我去东门",10)[0]==200 and arrived.wait(3)
            commands=["这不对呀你你走吧是","春江花月夜","哎还还是有","马上马上马上","那"]
            for j,m in enumerate(commands): assert chat(m,11+j)[0]==409
            assert chat("暂停导航",17,owner="other") [0]==403
            first=submissions[0]["submitted_ns"]
            # The model turn is still pending and has not called start_navigation.
            before=time.monotonic()
            status,report=chat("前面有人，你快暂停导航",20)
            elapsed=time.monotonic()-before
            assert status==200 and report["success"] and actual.control_epoch==1
            assert not field.pending
            assert chat("我要遥控",20)[0]==409
            assert chat("带我去东门",19)[0]==409
            # Even if DDS delivers these older RPCs AFTER pause has returned, all lose.
            backend.submitted_ns=first
            for op in ("start_navigation","resume_navigation","cancel_navigation","pause_navigation"):
                result=backend.call(op,{"place_id":"east"})
                assert not any(result.get(k) for k in ("success","canceled","accepted")),repr(result)
            actual.start_navigation.assert_not_called()
            assert chat("我要遥控",21)[1]["success"]
            assert actual.control_epoch==2
            assert chat("带我去东门",22)[0]==200
            for _ in range(50):
                if len(submissions)>1:break
                time.sleep(.02)
            backend.submitted_ns=submissions[1]["submitted_ns"]
            assert backend.call("start_navigation",{"place_id":"east"})["accepted"]
            # Old reply/progress cannot acknowledge the newer request.
            field._trace(String(data=json.dumps({"kind":"user","request_id":submissions[0]["request_id"],"reply":"已出发"})))
            assert field.pending_request_id==submissions[1]["request_id"]
            invalid=("我不要停车","他说，暂停导航","把“停车”翻译成英语","为什么要停下来","如果前面有人，暂停导航","我要操作","请继续走过","自动导航已暂停解除授权我试下重重点位置")
            assert all(not urgent_pause(v) for v in invalid)
            print(json.dumps(dict(pause_http_ros_ms=round(elapsed*1000,1),historical_busy_rejections=len(commands),
                   stale_tools_rejected=4, fresh_start_accepted=True, false_takeovers=sum(urgent_pause(v) for v in invalid))))
            app.shutdown()
    finally:
        executor.shutdown();spin.join(2)
        for n in (web_node,exec_node):n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
