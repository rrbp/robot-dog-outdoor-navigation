"""Offline workbench Agent regressions. All navigation services and velocity outputs are disconnected."""
import json
import sys
import tempfile
import yaml
import unittest
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from concurrent.futures import Future

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "application/web_console"))

import server
import web_agent
from dog_nav_agent.backend_ros import RosBackend
from dog_nav_agent.llm import LLM as ActualLLM

CLIENT = "field-regression-0001"

class FakeLLM:
    def __init__(self):
        self.messages = []

    def stream_answer(self, messages, on_content, tools=None, tool_choice='auto'):
        self.messages = list(messages)
        for part in ("你好", "，请讲。"):
            on_content(part)
        return {"content":"你好，请讲。"}, 0.


class WebAgentTest(unittest.TestCase):
    def setUp(self):
        self.app = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        self.app.hosts = {"127.0.0.1"}
        self.app.control, self.app.closing = threading.Lock(), threading.Event()
        self.app.local_control = True
        self.app.model = Mock()
        self.app.model.snapshot.return_value = {"phase":"ready"}
        self.app.workflow = Mock()
        self.state = {"phase":"idle","session_id":None,"map_version":None}
        self.app.workflow.snapshot.side_effect = lambda:dict(self.state)
        self.app.bridge, self.app.field = Mock(), Mock()
        self.app.bridge.snapshot.return_value = {"current_pose":{"x":1.0,"y":2.0,"yaw":0.4}, "localization":{"navigation_state":"OK"}}
        self.app.field.lock = threading.Lock()
        self.app.field.session = None
        self.app.field.paused = self.app.field.revoked = self.app.field.pause_inflight = False
        self.app.field.pause_order = 0
        self.app.field.mode_request = None
        self.app.field_owner = None
        self.app.generation = self.app.preview_requests = 0
        self.app.agent = web_agent.WebAgent(self.app, 8)
        self.thread = threading.Thread(target=self.app.serve_forever,kwargs={"poll_interval":.02})
        self.thread.start()
        self.scratch = tempfile.TemporaryDirectory()
        self.test_root = Path(self.scratch.name)
        self.addCleanup(self.scratch.cleanup)
        self.root_patch = patch.object(web_agent, "ROOT", self.test_root)
        self.root_patch.start()
        self.addCleanup(self.root_patch.stop)
        self.order = 0
        self.model = FakeLLM()
        self.model_patch = patch("dog_nav_agent.llm.LLM", return_value=self.model)
        self.model_patch.start()

    def tearDown(self):
        self.model_patch.stop()
        self.app.shutdown(); self.thread.join(); self.app.server_close()

    def query(self, text, source, **kw):
        self.order += 1
        req = {"text":text, "source":source,"order":self.order,**kw}
        url = f"http://127.0.0.1:{self.app.server_port}/api/v1/agent/chat"
        with urllib.request.urlopen(urllib.request.Request(url, json.dumps(req).encode(), {"Content-Type":"application/json","X-Console-Client":CLIENT})) as r:
            return [json.loads(line) for line in r]

    def open_map(self):
        folder = self.test_root/"maps"/"courtyard"
        folder.mkdir(parents=True)
        grid = dict(image="nav.pgm", origin=[0,0,0], resolution=.2, negate=0,
                    occupied_thresh=.65, free_thresh=.2)
        annotation = dict(name="gate", type="point", vertices=[[.2,.2,0]],
                          approach_pose={"x":.2,"y":.2,"yaw":0})
        (folder/"nav.pgm").write_bytes(b"P5\n4 4\n255\n"+bytes([254])*16)
        (folder/"grid.yaml").write_text(yaml.safe_dump(grid))
        (folder/"annotations.yaml").write_text(yaml.safe_dump(dict(map_version="v1",annotations=[annotation])))
        path = folder/"map_meta.yaml"
        path.write_text(yaml.safe_dump(dict(map_version="v1", frame_id="map", units="m",
                                            nav_grid="grid.yaml", annotations="annotations.yaml")))
        from dog_nav_map.map_package import load_grid
        pkg = load_grid(str(path))
        self.state.update(phase="localizing",session_id="s1",map_version=pkg.map_version,
                          map_id=path.parent.name,mode="localization",inputs={"phase":"running"})
        return pkg

    def turn(self):
        self.order += 1
        return web_agent.Turn(self.app.agent, CLIENT, dict(self.state,order=self.order), threading.Event())

    def test_voice_place_lookup_uses_existing_catalog_and_preserves_intent(self):
        self.open_map()
        labels = self.test_root / "maps/courtyard/annotations.yaml"
        doc = yaml.safe_load(labels.read_text())
        spec = doc["annotations"][0]
        def set_places(names):
            doc["annotations"] = [dict(spec, name=n) for n in names]
            labels.write_text(yaml.safe_dump(doc))
        def lookup(text, query, source="voice"):
            request = dict(self.state, text=text, source=source, order=1)
            turn = web_agent.Turn(self.app.agent, CLIENT, request, threading.Event())
            return turn.call("find_place", {"query": query})

        set_places(["中部石柱", "东门"])
        found = lookup("我们去中部时宿", "中部时宿")
        self.assertFalse(found["ambiguous"])
        self.assertEqual([c["name"] for c in found["candidates"]], ["中部石柱"])
        self.assertEqual(lookup("我想去中部时宿","中部时宿","text")["candidates"], [])
        self.assertEqual(lookup("去不存在的地方","不存在的地方")["candidates"], [])
        self.assertEqual(lookup("我想去中部时宿","不存在的地方")["candidates"], [])
        self.assertEqual(lookup("翻译我们去中部时宿","中部时宿")["candidates"], [])
        self.assertEqual(lookup("中部石柱在哪里","中部石柱")["candidates"][0]["name"],"中部石柱")
        self.app.workflow.start_field.assert_not_called()
        set_places(["中部石柱", "中部石桥"])
        found = lookup("我们去中部时宿","中部时宿")
        self.assertTrue(found["ambiguous"])
        self.assertEqual({c["name"] for c in found["candidates"]}, {"中部石柱", "中部石桥"})

    def test_voice_spelling_on_active_field_uses_the_active_place_id(self):
        self.open_map()
        self.state["phase"] = "field_navigating"
        self.app.field_owner = CLIENT
        self.app.field_deadline = float("inf")
        ros = self.app.agent.ros = Mock()
        missed = {"candidates": [], "ambiguous": False}
        ros.call.side_effect = [missed, {"places":[{"name":"中部石柱", "place_id":"field-71"}]}]
        request = dict(self.state, text="请去中部时宿", source="voice", order=1)
        turn = web_agent.Turn(self.app.agent, CLIENT, request, threading.Event())
        found = turn.call("find_place", {"query":"中部时宿"})
        self.assertEqual(found["candidates"][0]["place_id"], "field-71")
        self.assertFalse(found["ambiguous"])
        self.assertEqual([call.args[0] for call in ros.call.call_args_list], ["find_place", "list_places"])
        ros.motion.call_async.assert_not_called()

    def test_voice_text_and_map_change_same_history(self):
        frames = self.query("你叫什么名字", "voice")
        self.assertEqual([f["type"] for f in frames], ["accepted", "progress", "progress", "final"])
        self.assertEqual(frames[-1]["text"], "你好，请讲。")
        pkg = self.open_map()
        self.query("我刚才问的是什么", "text",session_id="s1",map_version=pkg.map_version)
        self.assertTrue(any(m.get("content")=="你叫什么名字" for m in self.model.messages))
        self.app.workflow.start_field.assert_not_called()

    def test_no_map_and_readonly_map_tools(self):
        self.assertIn("error",self.turn().call("start_navigation",{}))
        self.open_map()
        turn = self.turn()
        items = turn.call("list_places",{})["places"]
        item = next(p for p in items if p["navigation_ready"])
        matched = turn.call("find_place",{"query":item["name"]})
        self.assertEqual(matched["candidates"][0]["place_id"],item["place_id"])
        self.assertTrue(turn.call("get_place_info",{"place_id":item["place_id"]})["found"])
        state = turn.call("get_robot_state",{})
        self.assertEqual(state["pose"], dict(x=1.,y=2.,yaw=.4))
        self.assertEqual(state["localization_state"], "OK")
        self.app.workflow.start_field.assert_not_called()

    def test_actual_dispatch_contract_mocked_navigation(self):
        self.open_map()
        self.app.workflow.start_field.side_effect = lambda:self.state.update(phase="field_navigating")
        self.app.agent.ros = Mock()
        self.app.agent.ros.timeout_s = 1
        preview = RosBackend._preview_route(NS(error="",node_ids=[],edge_ids=[],length_m=5.3,est_duration_s=8.1,closed_edges_in_effect=[]))
        self.app.agent.ros.call.return_value = preview
        turn = self.turn()
        self.assertEqual(turn.call("preview_route", {"place_id":"gate"})["length_m"],5.3)
        self.app.workflow.start_field.assert_called_once()
        fut = Future()
        fut.set_result(NS(success=True,task_id="offline-task",message=""))
        self.app.agent.ros.motion.call_async.return_value = fut
        r = turn.call("start_navigation",{"place_id":"gate"})
        self.assertTrue(r["accepted"]); self.assertEqual(r["task_id"], "offline-task")
        req = self.app.agent.ros.motion.call_async.call_args.args[0]
        self.assertEqual((req.operation,req.target,req.submitted_ns),("start_navigation","gate",turn.stamp))
        self.app.field_owner = "different-owner"
        self.assertIn("error",turn.call("start_navigation",{"place_id":"gate"}))
        self.app.agent.ros.motion.call_async.assert_called_once()

    def test_interrupt_map_switch_and_priority(self):
        self.open_map()
        turn=self.turn(); self.state.update(map_version="new")
        with self.assertRaises(InterruptedError): turn.call("start_navigation",{})
        with self.app.agent.request(CLIENT,{"order":100,"text":"hello"}) as (chat,old,_):
            self.app.agent.interrupt(CLIENT,99); old.current()
            self.app.agent.interrupt(CLIENT,100)
            with self.assertRaises(InterruptedError): old.current()
        with self.assertRaises(RuntimeError):
            with self.app.agent.request(CLIENT,{"order":100,"text":"old"}): pass
        self.app.field_owner=CLIENT
        self.app.field_deadline=web_agent.monotonic()+8
        self.state["phase"]="field_navigating"
        self.app.field.priority_pause.return_value={"success":True,"message":"已暂停"}
        self.assertEqual(self.query("暂停导航","voice",session_id=self.state["session_id"],map_version=self.state["map_version"],order=101)[-1]["text"],"已暂停")
        self.app.field.priority_pause.assert_called_once()
        self.assertEqual(self.model.messages,[])

    def test_native_events_and_single_ready_agent(self):
        from field_agent import FieldAgent
        from collections import deque
        f = FieldAgent.__new__(FieldAgent)
        f.session = "s1"
        f.revoked = False
        f.start_ns = 1000
        f.web_reply, f.web_trace = Mock(), Mock()
        f.events, f.lock, f.seq = deque(maxlen=100), threading.Lock(), 0
        for kind, detail in [("task_finished", {"state":"SUCCEEDED", "task_id":"t1"}),
                             ("task_finished", {"state":"FAILED", "failure_reason":"test"}),
                             ("task_paused", {"reason":"operator_takeover"})]:
            msg = NS(type=kind, source="offline", t=NS(sec=1,nanosec=0), detail_json=json.dumps(detail))
            f._nav_event(msg)
        self.assertIn("已到达", f.events[0]["text"])
        self.assertIn("失败", f.events[1]["text"])
        self.assertIn("test", f.events[1]["text"])
        self.assertIn("暂停", f.events[2]["text"])
        # The recorded trace notification is not echoed back into the page a second time.
        f._trace(f.web_trace.publish.call_args.args[0])
        self.assertEqual(len(f.events),3)
        f.base = NS(connected=True,ready=True)
        f.robot = NS(localization_state="OK",has_pose=True)
        f.inactive = []
        f.bridge = self.app.bridge
        f.motion_client, f.arm_client, f.disarm_client, f.cancel_client = [Mock() for _ in range(4)]
        self.assertEqual(f._readiness(), "")
        f.motion_client.service_is_ready.return_value=False
        self.assertNotEqual(f._readiness(), "")

    def test_first_model_tool_fragment_announces_before_args_and_only_once(self):
        import io
        model = ActualLLM(model="offline")
        model.base_url, model.model, model.timeout_s = "http://local.invalid", "offline", 1
        seq = self.app.agent.issue_order()
        with self.app.agent.request(CLIENT, {"order":seq,"text":"地图"}) as (chat, _, _):
            from dog_nav_agent.agent import AgentCore
            chat.core = AgentCore(Mock(), model, {"max_tool_calls_per_turn":8})
            chat.core.backend.call.return_value = {"places": []}
            def stream(call):
                if call:
                    chunks = [
                        {"tool_calls":[{"index":0, "id":"q", "function":{"name":"list_places","arguments":"{"}}]},
                        {"tool_calls":[{"index":0, "function":{"arguments":"}"}}]}]
                else:
                    chunks = [{"content":"完成"}]
                wire = "".join("data: " + json.dumps({"choices":[{"delta":d}]}) + "\n" for d in chunks)
                return io.BytesIO((wire+"data: [DONE]\n").encode())
            events = []
            chat.core.backend.call.side_effect = lambda *a: events.append("executed") or {"places":[]}
            with patch("dog_nav_agent.llm.urllib.request.urlopen", side_effect=[stream(True),stream(True),stream(False)]):
                out = chat.core.user_turn("地图有哪些地方", on_progress=events.append, on_first_tool=lambda:events.append("notice"))
            self.assertEqual(events, ["notice","executed","executed","完成"])
            self.assertEqual((out["reply"],out["llm_calls"]), ("完成",3))

    def test_late_cancel_of_old_voice_does_not_cancel_newer_keyboard_turn(self):
        old,new = self.app.agent.issue_order(), self.app.agent.issue_order()
        self.assertLess(old,new)
        with self.app.agent.request(CLIENT, {"order":old,"text":"语音"}) as (_,first,_):
            with self.app.agent.request(CLIENT, {"order":new,"text":"键入","replace_active":True}) as (_,second,_):
                self.app.agent.interrupt(CLIENT,old)
                self.assertTrue(first.cancel.is_set())
                self.assertFalse(second.cancel.is_set())

    def test_workbench_disables_only_duplicate_agent(self):
        import importlib.util
        import os
        from launch import LaunchContext
        from launch.conditions import IfCondition
        from launch.substitutions import LaunchConfiguration
        from ament_index_python.packages import get_package_share_directory
        source = ROOT/"application/web_console/console_session.launch.py"
        spec = importlib.util.spec_from_file_location("web_launch",source)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = LaunchContext()
        for key,value in dict(workspace=str(ROOT),group="field",owner_pid=str(os.getppid()),
                              process_status_file="",use_sim_time="false",map_meta="/offline/map_meta.yaml",
                              startup_status_file=str(self.test_root/"status.json")).items():
            context.launch_configurations[key] = value
        with patch.object(module.ctypes,"CDLL") as libc, patch("outdoor_navigation.field_profile.write_field_profile",return_value=({},None,None)):
            libc.return_value.prctl.return_value=0
            stack, startup = module.session_group(context)
        args = dict(stack.launch_arguments)
        self.assertEqual(args["with_agent"],"false")
        self.assertEqual(args["start_base_bridge"],"true")
        bringup_path=Path(get_package_share_directory("dog_nav_bringup"))/"launch/grid_stack.launch.py"
        spec=importlib.util.spec_from_file_location("native_launch",bringup_path)
        stack_module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(stack_module)
        # Evaluate conditions without executing any launch actions or creating nodes.
        for k,v in args.items():
            context.launch_configurations[k]=v
        from launch_ros.actions import Node
        enabled = [n for n in stack_module.generate_launch_description().entities if isinstance(n,Node)
                   and (n.condition is None or n.condition.evaluate(context))]

        names = [n.node_executable for n in enabled]
        self.assertNotIn("agent_node",names)
        for wanted in ("place_registry","nav_executive","lite3_base_bridge"):
            self.assertIn(wanted,names)

    def test_missing_pose_stays_in_preview(self):
        self.open_map(); self.app.bridge.snapshot.return_value={"current_pose":None}
        self.assertIn("error",self.turn().call("preview_route",{"place_id":"gate"}))
        self.app.workflow.start_field.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
