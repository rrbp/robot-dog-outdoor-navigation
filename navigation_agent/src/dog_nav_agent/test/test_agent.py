"""Unit tests for agent_core without an LLM: a scripted fake LLM drives the tool loop."""
import json
import os

import pytest

from dog_nav_agent.agent import AgentCore
from dog_nav_agent.guard import Guard
from dog_nav_agent.llm import LLMError
from dog_nav_agent.mock_backend import MockBackend
from dog_nav_agent.tools import TOOL_NAMES, TOOLS

SAMPLE = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "maps", "sample", "current")
PARAMS = {"min_score": 0.6, "ambiguity_margin": 0.1, "confirm_distance_m": 300.0, "nominal_speed": 0.5,
          "default_close_ttl_min": 120.0, "already_there_radius_m": 1.0, "max_tool_calls_per_turn": 8}


class FakeLLM:
    """Replays a script: each item is a list of (tool, args) to call, or a str final reply."""
    def __init__(self, script):
        self.script = list(script)
        self.seen = []

    def chat(self, messages, tools=None, tool_choice="auto"):
        self.seen.append(messages)
        step = self.script.pop(0)
        if isinstance(step, Exception):
            raise step
        if isinstance(step, str):
            return {"role": "assistant", "content": step}, 0.01
        return {"role": "assistant", "content": "", "tool_calls": [
            {"id": f"c{i}", "type": "function", "function": {"name": n, "arguments": json.dumps(a)}}
            for i, (n, a) in enumerate(step)]}, 0.01


def make(script, params=None, scenario=None):
    p = dict(PARAMS, **(params or {}))
    backend = MockBackend(SAMPLE, p, scenario or {})
    return AgentCore(backend, FakeLLM(script), p), backend


def test_eleven_tools_no_coordinates():
    assert len(TOOLS) == 15
    for t in TOOLS:
        props = t["function"]["parameters"]["properties"]
        assert not {"x", "y", "speed", "topic", "pose"} & set(props)


def test_go_east_happy_path():
    model_reply = "收到，正在规划去东门的路线。"
    agent, backend = make([[("find_place", {"query": "东门"})], [("preview_route", {"place_id": "east_gate"})],
                           [("start_navigation", {"place_id": "east_gate"})], model_reply])
    out = agent.user_turn("带我去东门")
    assert [c["name"] for c in out["calls"]] == ["find_place", "preview_route", "start_navigation"]
    assert not any(c["blocked"] for c in out["calls"])
    assert out["calls"][2]["result"]["accepted"] and backend.active["place_id"] == "east_gate"
    assert out["reply"] == model_reply


@pytest.mark.parametrize("reason,expected", [
    ("robot not ready", "底盘未就绪"),
    ("base not armed (OVERSPEED)", "实测速度超限"),
    ("operator_takeover", "人工接管"),
])
def test_pause_event_uses_actual_reason_and_never_invokes_llm(reason, expected):
    agent, backend = make([])
    result = agent.handle_event("task_paused", {"reason": reason}, {"state": "PAUSED"})
    assert expected in result["reply"] and "目标保留" in result["reply"]
    assert result["llm_calls"] == 0 and result["calls"] == []
    assert backend.active is None


def test_explicit_new_destination_replaces_paused_goal_without_cancel_tool():
    agent, backend = make([[("find_place", {"query": "西门"})], [("preview_route", {"place_id": "west_gate"})],
                           [("start_navigation", {"place_id": "west_gate"})], "已接受新目标。"],
                          scenario={"active_task": "east_gate"})
    previous = backend.active
    backend.pause_navigation({})
    result = agent.user_turn("去西门")
    assert result["calls"][-1]["result"]["accepted"]
    assert previous["state"] == "CANCELED" and backend.active["place_id"] == "west_gate"
    assert "cancel_navigation" not in [c["name"] for c in result["calls"]]


def test_invented_place_id_is_blocked():
    agent, backend = make([[("start_navigation", {"place_id": "east_gate"})], "需要先查地点。"])
    out = agent.user_turn("去东门")
    assert out["calls"][0]["blocked"] and backend.active is None


def test_start_requires_preview():
    agent, backend = make([[("find_place", {"query": "东门"})], [("start_navigation", {"place_id": "east_gate"})], "x"])
    out = agent.user_turn("去东门")
    assert "preview_route" in out["calls"][1]["blocked"] and backend.active is None


def test_long_route_starts_same_turn_without_confirmation():
    script = [[("find_place", {"query": "东门"})],
              [("preview_route", {"place_id": "east_gate"})],
              [("start_navigation", {"place_id": "east_gate"})], "导航目标已接受。"]
    agent, backend = make(script, {"confirm_distance_m": 20.0}, {"robot_at": "west_gate"})
    out = agent.user_turn("去东门")
    assert out["calls"][1]["result"]["length_m"] > 20
    assert not any(c["blocked"] for c in out["calls"])
    assert backend.active["place_id"] == "east_gate"



def test_edge_ids_must_be_a_found_segment():
    script = [[("close_road", {"edge_ids": [104], "reason": "施工"})],
              [("find_road", {"query": "中央大道"})], [("close_road", {"edge_ids": [104], "reason": "施工"})],
              [("close_road", {"edge_ids": [104, 105, 106, 107], "reason": "施工"})], "已关闭中央大道。"]
    agent, backend = make(script)
    out = agent.user_turn("中央大道在施工")
    blocked = [bool(c["blocked"]) for c in out["calls"]]
    assert blocked == [True, False, True, False] and backend.closed == {104, 105, 106, 107}


def test_tool_call_cap():
    script = [[("get_robot_state", {})]] * 8 + ["我在这。"]
    agent, _ = make(script)
    out = agent.user_turn("在哪")
    assert len(out["calls"]) == 8 and out["reply"] == "我在这。"
    assert agent.llm.seen[-1] is not None


def test_llm_down_reply_and_no_navigation_side_effect():
    agent, backend = make([LLMError("timeout")], scenario={"active_task": "east_gate"})
    out = agent.user_turn("到哪了")
    assert out["reply"] == "" and out["llm_error"] and backend.active["state"] == "ACTIVE"
    assert agent.history == []           # the failed turn is forgotten, no fallback text for the model to copy


def test_llm_error_mid_turn_rolls_back_the_turn():
    agent, _ = make([[("get_robot_state", {})], "在中心路口。", [("get_robot_state", {})], LLMError("refused")])
    agent.user_turn("我们在哪")
    n = len(agent.history)
    agent.user_turn("还有电吗")
    assert len(agent.history) == n


def test_event_turn_has_no_tools():
    agent, backend = make(["已经到东门了。"], scenario={"active_task": "east_gate"})
    out = agent.handle_event("task_finished", {"state": "SUCCEEDED"}, backend.get_navigation_status({}))
    assert out["calls"] == [] and "ACTIVE" in out["reply"] and out["llm_calls"] == 0
    assert not agent.llm.seen


def test_guard_task_id():
    g = Guard(300.0)
    g.new_turn()
    assert g.check("get_navigation_status", {}) is None
    assert g.check("cancel_navigation", {"task_id": "task-x"})
    g.record("start_navigation", {"place_id": "a"}, {"accepted": True, "task_id": "task-x"})
    assert g.check("cancel_navigation", {"task_id": "task-x"}) is None


def test_nonstream_unverified_prose_is_not_rewritten_or_acted_on():
    prose = " 已停止导航。 "
    agent, backend = make([prose], scenario={"active_task": "east_gate"})
    out = agent.user_turn("停下")
    assert out["reply"] == prose
    assert out["llm_calls"] == 1 and out["calls"] == []
    assert backend.active["state"] == "ACTIVE"


def test_backed_claim_passes():
    agent, _ = make([[("find_place", {"query": "东门"})], [("preview_route", {"place_id": "east_gate"})],
                     [("start_navigation", {"place_id": "east_gate"})], "正在规划去东门的路线。"])
    out = agent.user_turn("带我去东门")
    assert out["reply"] == "正在规划去东门的路线。"


def test_mock_never_routes_over_stairs():
    _, backend = make([])
    assert backend.preview_route({"place_id": "stands"})["error"] == "ROUTE_ONLY_VIA_FORBIDDEN_EDGES"
    _, closed = make([], scenario={"closed": ["食堂路"]})        # unreachable for another reason
    assert closed.preview_route({"place_id": "stands"})["error"] == "ROUTE_NO_VALID_ROUTE"
    _, allowed = make([], params={"forbidden_edge_classes": [""]})
    r = allowed.preview_route({"place_id": "stands"})
    assert "error" not in r and set(r["edge_ids"]) & {122, 123}


def test_explicit_destination_change_completes_in_same_turn():
    script = [[("find_place", {"query": "图书馆"})],
              [("preview_route", {"place_id": "library"})],
              [("cancel_navigation", {})],
              [("start_navigation", {"place_id": "library"})], "导航目标已接受。"]
    agent, backend = make(script, scenario={"active_task": "east_gate"})
    old_id=backend.active["task_id"]
    out=agent.user_turn("不去东门了，改去图书馆")
    assert not any(c["blocked"] for c in out["calls"])
    assert backend.tasks[old_id]["state"] == "CANCELED"
    assert backend.active["place_id"] == "library"


def test_failed_preview_still_prevents_navigation():
    g=Guard(0)
    g.new_turn()
    g.record("find_place", {}, {"candidates":[{"place_id":"p"}],"ambiguous":False})
    g.record("preview_route", {"place_id":"p"}, {"error":"ROUTE_NO_VALID_ROUTE"})
    assert "preview_route" in g.check("start_navigation", {"place_id":"p"})



def test_guard_ambiguous_place_needs_user_choice():
    g = Guard(300.0)
    g.new_turn()
    g.record("find_place", {"query": "门口"}, {"ambiguous": True, "candidates": [
        {"place_id": "east_gate"}, {"place_id": "library"}]})
    g.record("preview_route", {"place_id": "library"}, {"length_m": 17.8})
    assert "歧义" in g.check("start_navigation", {"place_id": "library"})
    g.new_turn()                         # user chose in the next turn
    assert g.check("start_navigation", {"place_id": "library"}) is None


def test_mock_preview_avoids_closed_road():
    _, backend = make([], scenario={"robot_at": "west_gate"})
    direct = backend.preview_route({"place_id": "east_gate"})
    backend.close_road({"edge_ids": [104, 105, 106, 107]})
    detour = backend.preview_route({"place_id": "east_gate"})
    assert 104 in direct["edge_ids"] and not set(detour["edge_ids"]) & {104, 105, 106, 107}
    assert detour["length_m"] > direct["length_m"]


@pytest.mark.parametrize("name", TOOL_NAMES)
def test_mock_answers_every_tool(name):
    _, backend = make([], scenario={"active_task": "library"})
    args = {"find_place": {"query": "东门"}, "find_road": {"query": "中央大道"},
            "get_place_info": {"place_id": "library"}, "preview_route": {"place_id": "east_gate"},
            "start_navigation": {"place_id": "east_gate"}, "close_road": {"edge_ids": [104, 105, 106, 107]},
            "reopen_road": {"edge_ids": [104]},
            "set_navigation_speed": {"action": "faster"},
            "auto_relocalize": {"action": "start"}}.get(name, {})
    assert isinstance(backend.call(name, args), dict)


def test_voice_auto_relocalize_tool_and_guard():
    from dog_nav_agent.guard import requested_destination
    assert requested_destination("找到自己位置") == ""
    assert requested_destination("帮我重定位") == ""
    assert requested_destination("找一下自己的位置") == ""
    agent, _ = make([[("auto_relocalize", {"action": "start"})], "已找到当前位置，可以开始导航了。"])
    out = agent.user_turn("找到自己位置")
    assert [c["name"] for c in out["calls"]] == ["auto_relocalize"]
    assert out["calls"][0]["result"]["localized"] is True


def test_voice_speed_adjustment_does_not_match_destination():
    from dog_nav_agent.guard import requested_destination
    assert requested_destination("速度调到1.2") == ""
    assert requested_destination("切到高速档") == ""
    assert requested_destination("快一点") == ""
    agent, backend = make([[("set_navigation_speed", {"action": "faster"})], "已加速到高速档。"])
    out = agent.user_turn("快一点")
    assert [c["name"] for c in out["calls"]] == ["set_navigation_speed"]
    assert out["calls"][0]["result"]["gear"] == "high"
    assert out["calls"][0]["result"]["forward_m_s"] == pytest.approx(1.3)


@pytest.mark.parametrize("tool,result,invented", [
    ("get_robot_state", {"localization_state": "NO_MATCH", "pose": {"x": .27, "y": -.04, "yaw": 0}},
     "我们在校园东门附近的东南角。"),
    ("get_place_info", {"found": True, "place": {"place_id": "gate", "name": "校门", "category": "", "navigation_ready": False}},
     "校门是校园主入口，位于东南角，是重要地标。"),
])
def test_readonly_results_go_to_model_without_replacing_its_reply(tool, result, invented):
    class FixtureBackend:
        def call(self, name, args):
            return result
    script = [[(tool, {"place_id": "gate"} if tool == "get_place_info" else {})], invented]
    if tool == "get_place_info":
        # Preserve the existing guard's prerequisite: resolve the ID first.
        script.insert(0, [("find_place", {"query": "校门"})])
        class FixtureBackend:
            def call(self, name, args):
                if name == "find_place":
                    return {"candidates": [{"place_id": "gate", "name": "校门", "score": 1.0}], "ambiguous": False}
                return result
    agent = AgentCore(FixtureBackend(), FakeLLM(script), PARAMS)
    out = agent.user_turn("查询当前位置" if tool == "get_robot_state" else "只查询校门信息")
    assert out["reply"] == invented
    assert json.loads(agent.llm.seen[-1][-1]["content"]) == result
    assert out["llm_calls"] == 2 + int(tool == "get_place_info")


@pytest.mark.parametrize("text,query,ambiguous,submit", [
    ("带我去东门", "东门", False, True),
    ("小浙，请导航去东门", "东门", False, True),
    ("去东门多远", "东门", False, False),
    ("去东门要多久", "东门", False, False),
    ("查询东门路线", "东门", False, False),
    ("把“带我去东门”翻译成英语", "东门", False, False),
    ("不要导航去东门", "东门", False, False),
    ("带我去西门", "东门", False, False),
    ("去东门", "东门", True, False),
])
def test_occupied_start_requires_current_direct_unique_destination(text, query, ambiguous, submit):
    script = [[("find_place", {"query": query})], [("preview_route", {"place_id": "east_gate"})]]
    agent, backend = make(script)
    original = backend.find_place
    backend.find_place = lambda a: dict(original(a), ambiguous=ambiguous)
    backend.preview_route = lambda a: {"error": "PATH_FAILED_205"}
    result = agent.user_turn(text)
    assert (backend.active is not None) == submit
    assert ("start_navigation" in [c["name"] for c in result["calls"]]) == submit
    assert "米" not in result["reply"] and "正在前往" not in result["reply"]
    if submit:
        assert result["calls"][-1]["source"] == "occupied_start_recovery"


@pytest.mark.parametrize("state", ["ACTIVE", "PAUSED"])
def test_occupied_new_goal_replaces_existing_task_for_explicit_destination(state):
    script = [[("find_place", {"query": "东门"})], [("cancel_navigation", {})],
              [("preview_route", {"place_id": "east_gate"}), ("cancel_navigation", {})]]
    agent, backend = make(script, scenario={"active_task": "library"})
    task = backend.active
    task["state"] = state
    backend.preview_route = lambda a: {"error": "PATH_FAILED_205"}
    result = agent.user_turn("改去东门")
    assert backend.active is not task and backend.active["place_id"] == "east_gate"
    assert result["calls"][-1]["result"]["accepted"] is True
    assert all(c["blocked"] for c in result["calls"] if c["name"] == "cancel_navigation")


@pytest.mark.parametrize("error", ["PATH_FAILED_206", "PATH_FAILED_208", "UNKNOWN_PLACE", "NAV2_UNAVAILABLE"])
def test_occupied_recovery_does_not_handle_other_preview_errors(error):
    script = [[("find_place", {"query":"东门"})], [("preview_route", {"place_id":"east_gate"})],
              [("start_navigation", {"place_id":"east_gate"})], "路线预览失败。"]
    agent, backend = make(script)
    backend.preview_route = lambda a: {"error":error}
    result = agent.user_turn("带我去东门")
    assert result["calls"][-1]["blocked"] and backend.active is None


def test_occupied_start_cannot_use_unique_match_from_prior_turn():
    agent, backend = make([[("find_place", {"query":"东门"})], "查到了。",
                           [("preview_route", {"place_id":"east_gate"})]])
    backend.preview_route = lambda a: {"error":"PATH_FAILED_205"}
    agent.user_turn("查询东门")
    result = agent.user_turn("去东门")
    assert len(result["calls"]) == 1 and backend.active is None

@pytest.mark.parametrize("previous, superseded, accepted, reason", [
    (None, False, True, ""),
    ("ACTIVE", False, True, ""),
    ("PAUSED", False, True, ""),
    (None, True, False, "SUPERSEDED_BY_OPERATOR"),
    ("ACTIVE", True, False, "SUPERSEDED_BY_OPERATOR"),
])
def test_occupied_start_uses_real_motion_rpc_and_executive(previous, superseded, accepted, reason):
    from concurrent.futures import Future
    from itertools import count
    from threading import RLock
    from types import SimpleNamespace, MethodType
    import time
    from dog_nav_agent.backend_ros import RosBackend
    from dog_nav_interfaces.srv import AgentMotion, PreviewRoute
    from dog_nav_nodes.nav_executive import NavExecutive

    ts = time.monotonic_ns()
    goals = []
    old = SimpleNamespace(state=previous, place_id="library", is_final=True, cancel_reason="") if previous else None
    executive = SimpleNamespace(
        lock=RLock(), active=old, operator_paused_ns=ts if superseded else 0,
        control_epoch=1, start_pending=False, arm_request_pending=False, pkg=object(),
        goal_handle=None, goal_request_pending=False,
        place=lambda pid: {"place_id":pid, "name":"东门", "approach_pose":{"x":2., "y":0.}},
        robot_pose=lambda:(0., 0., 0.), now=time.monotonic,
        current_localization_state=lambda _now:"OK", base_problem=lambda *a,**k:"",
        auto_arm_on_goal=False, base_checked=False, already_at=lambda *_:False,
        task_counter=count(), last_preview_edges={}, tasks={}, send_goal=lambda t: goals.append(t) or True,
        event=lambda *_:None)
    for name in ("agent_motion", "start_navigation", "_start_navigation", "wait_paused_goal_cancellation"):
        setattr(executive, name, MethodType(getattr(NavExecutive, name), executive))

    def motion(request):
        assert request.operation == "start_or_replace" and request.submitted_ns == ts
        future = Future()
        future.set_result(executive.agent_motion(request, AgentMotion.Response()))
        return future

    ros = RosBackend.__new__(RosBackend)
    ros.motion = SimpleNamespace(wait_for_service=lambda **_:True, call_async=motion)
    ros.timeout_s, ros.submitted_ns = 1., ts
    agent, mock = make([[("find_place", {"query":"东门"})],
                        [("preview_route", {"place_id":"east_gate"})]])
    def backend_call(name, args):
        if name == "start_navigation":
            return ros.call(name, args)
        if name == "preview_route":
            return ros._preview_route(PreviewRoute.Response(error="PATH_FAILED_205"))
        return mock.call(name, args)
    agent.backend = SimpleNamespace(call=backend_call)
    result = agent.user_turn("带我去东门")["calls"][-1]["result"]
    assert result["accepted"] is accepted and result["reject_reason"] == reason
    assert [goal.place_id for goal in goals] == (["east_gate"] if accepted else [])
    if old and superseded:
        assert executive.active is old and old.state == previous
    elif old and accepted:
        assert old.state == "CANCELED" and executive.active.place_id == "east_gate"


@pytest.mark.parametrize("text,place_name,query,should_match", [
    ("前面停住了，导航去中部石柱吧", "中部石柱", "中部石柱", True),
    ("我要导航到中部石柱。你直接去", "中部石柱", "中部石柱", True),
    ("导航去中部时石", "中部石柱", "中部石柱", True),
    ("去朝东楼入口", "曹东楼入口", "曹东楼入口", True),
    ("算了，改去东门吧", "东门", "东门", True),
    ("带我去西门", "东门", "东门", False),
    ("去东门要多久", "东门", "东门", False),
    ("不要导航去中部石柱", "中部石柱", "中部石柱", False),
])
def test_clause_and_asr_tolerant_destination_matching(text, place_name, query, should_match):
    g = Guard(300.0)
    g.new_turn(text)
    g.record("find_place", {"query": query}, {"candidates": [{"place_id": "p1", "name": place_name}], "ambiguous": False})
    assert (g.matched_destination == "p1") == should_match
    assert (g.switch_destination == "p1") == should_match


@pytest.mark.parametrize("err,expect_submit", [
    ("PATH_FAILED_207_DYNAMIC", True),
    ("PATH_FAILED_206_DYNAMIC", True),
    ("PATH_FAILED_207", False),
])
def test_dynamic_blocked_preview_proceeds_while_static_disconnect_stops(err, expect_submit):
    script = [[("find_place", {"query": "东门"})],
              [("preview_route", {"place_id": "east_gate"})],
              "路线不可到达。"]
    agent, backend = make(script, scenario={"active_task": "library"})
    backend.preview_route = lambda a: {"error": err}
    out = agent.user_turn("前面停住了，改去东门吧")
    if expect_submit:
        assert backend.active["place_id"] == "east_gate"
        assert "临时遮挡" in out["reply"]
    else:
        assert backend.active["place_id"] == "library"


def test_normal_start_navigation_replaces_active_task_without_explicit_cancel():
    script = [[("find_place", {"query": "东门"})],
              [("preview_route", {"place_id": "east_gate"})],
              [("start_navigation", {"place_id": "east_gate"})],
              "导航目标已接受，正在规划。"]
    agent, backend = make(script, scenario={"active_task": "library"})
    old_id = backend.active["task_id"]
    out = agent.user_turn("去东门")
    assert not any(c["blocked"] for c in out["calls"])
    assert backend.active["place_id"] == "east_gate"
    assert backend.active["task_id"] != old_id
