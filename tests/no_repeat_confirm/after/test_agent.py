"""Unit tests for agent_core without an LLM: a scripted fake LLM drives the tool loop."""
import json
import os

import pytest

from dog_nav_agent.agent import CLAIM_FALLBACK, LLM_DOWN_REPLY, AgentCore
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
    assert len(TOOLS) == 13
    for t in TOOLS:
        props = t["function"]["parameters"]["properties"]
        assert not {"x", "y", "speed", "topic", "pose"} & set(props)


def test_go_east_happy_path():
    agent, backend = make([[("find_place", {"query": "东门"})], [("preview_route", {"place_id": "east_gate"})],
                           [("start_navigation", {"place_id": "east_gate"})], "好的，出发去东门。"])
    out = agent.user_turn("带我去东门")
    assert [c["name"] for c in out["calls"]] == ["find_place", "preview_route", "start_navigation"]
    assert not any(c["blocked"] for c in out["calls"])
    assert out["calls"][2]["result"]["accepted"] and backend.active["place_id"] == "east_gate"
    assert "目标已接受" in out["reply"] and "已出发" not in out["reply"]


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
    assert len(out["calls"]) == 8 and "定位状态：OK" in out["reply"]
    assert agent.llm.seen[-1] is not None


def test_llm_down_reply_and_no_navigation_side_effect():
    agent, backend = make([LLMError("timeout")], scenario={"active_task": "east_gate"})
    out = agent.user_turn("到哪了")
    assert out["reply"] == LLM_DOWN_REPLY and out["llm_error"] and backend.active["state"] == "ACTIVE"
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


def test_claimed_stop_without_tool_is_corrected():
    # model says "已停止" without calling cancel_navigation, then calls it after the correction
    agent, backend = make(["已停止导航。", [("cancel_navigation", {})], "已停下了。"],
                          scenario={"active_task": "east_gate"})
    out = agent.user_turn("停下")
    assert [c["name"] for c in out["calls"]] == ["cancel_navigation"]
    assert out["unbacked_claims"] == [[("cancel_navigation", "已停止")]]
    assert out["reply"] == "已停下了。"


def test_claim_still_unbacked_gets_safe_reply():
    agent, _ = make(["已出发，去东门。", "已出发，去东门。"])
    out = agent.user_turn("带我去东门")
    assert out["reply"] == CLAIM_FALLBACK and len(out["unbacked_claims"]) == 2


@pytest.mark.parametrize("reply,tools", [
    ("已规划好路线，去东门距离18米，预计用时36秒，现在就出发。", ["start_navigation"]),
    ("好的，马上带你去食堂。", ["start_navigation"]),
    ("已取消去食堂的任务，正在为您规划前往东门的路线。", ["start_navigation", "cancel_navigation"]),
    ("已取消去食堂的任务，准备前往东门。", ["start_navigation", "cancel_navigation"]),
    ("准备好出发了吗？", []),
    ("已停止导航。", ["cancel_navigation"]),
    ("中央大道已将其封闭，导航会自动绕行。", ["close_road"]),
    ("已确认北侧林荫道，将关闭两小时。", ["close_road"]),
    ("已将北侧林荫道封闭，预计两小时后恢复。", ["close_road"]),
    ("已确认东门路封了，正在为你绕开这条路规划新路线。", ["close_road"]),
    ("东门路封了吗？要我把它关闭吗？", []),
    ("我来帮你重新开放东门路。", ["查询类工具"]),
    ("需要我来帮你规划路线吗？", []),
    ("我正在查询当前位置，请稍等。", ["查询类工具"]),
    ("去东门大约22米，现在出发吗？", []),
    ("要取消当前任务，改去图书馆吗？", []),
    ("正在前往图书馆，还剩20米。", []),
    ("取消导航失败，可能没有进行中的任务。", []),
])
def test_claim_patterns(reply, tools):
    from dog_nav_agent.agent import unbacked_claims
    assert [t for t, _ in unbacked_claims(reply, [])] == tools


def test_backed_claim_passes():
    agent, _ = make([[("find_place", {"query": "东门"})], [("preview_route", {"place_id": "east_gate"})],
                     [("start_navigation", {"place_id": "east_gate"})], "已出发，去东门。"])
    out = agent.user_turn("带我去东门")
    assert "目标已接受" in out["reply"] and "已出发" not in out["reply"] and out["unbacked_claims"] == []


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
            "reopen_road": {"edge_ids": [104]}}.get(name, {})
    assert isinstance(backend.call(name, args), dict)


@pytest.mark.parametrize("tool,result,invented,expected", [
    ("get_robot_state", {"localization_state": "NO_MATCH", "pose": {"x": .27, "y": -.04, "yaw": 0}},
     "我们在校园东门附近的东南角。", "当前所在地点尚未确认"),
    ("get_place_info", {"found": True, "place": {"place_id": "gate", "name": "校门", "category": "", "navigation_ready": False}},
     "校门是校园主入口，位于东南角，是重要地标。", "描述：未提供"),
])
def test_readonly_facts_replace_model_inventions(tool, result, invented, expected):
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
    assert expected in out["reply"]
    assert "东南" not in out["reply"] and "重要地标" not in out["reply"]
    assert "校园东门" not in out["reply"]
    assert out["grounded_readonly_reply"] is True
    assert out["llm_calls"] == len(script)


def test_grounded_readonly_preserves_available_facts():
    from dog_nav_agent.agent import grounded_readonly_reply
    def call(name, result):
        return {"name": name, "blocked": "", "result": result}
    state = grounded_readonly_reply([call("get_robot_state", {
        "localization_state": "OK", "at_place_name": "校门", "nearest_node_id": 0,
        "nearest_node_name": "入口节点", "battery_pct": 0, "active_task_id": "task-42",
        "map_version": "indoor-v1", "pose": {"x": 1, "y": 2, "yaw": .5}})])
    for fact in ["当前地点：校门", "入口节点", "电量（%）：0", "task-42", "indoor-v1", "最近节点 ID：0"]:
        assert fact in state
    place = grounded_readonly_reply([call("get_place_info", {"found": True, "place": {
        "place_id": "gate", "name": "校门", "aliases": ["入口"], "category": "门",
        "description": "现场标注", "navigation_ready": True, "approach_node_id": 0,
        "approach_pose": {"x": 1, "y": 2, "yaw": .5}, "area_polygon": [[1, 2], [3, 4]]}})])
    for fact in ["gate", "入口", "现场标注", "到达节点 ID：0", '"yaw": 0.5', "[[1, 2], [3, 4]]", "已配置"]:
        assert fact in place
    missing = grounded_readonly_reply([call("get_robot_state", {"localization_state": "NO_MATCH"})])
    for absent in ["电量", "当前任务", "地图版本", "地图坐标记录"]:
        assert absent not in missing
