import pytest

from dog_nav_agent.agent import pause_requested, is_handoff_report
from test_agent import make


@pytest.mark.parametrize("text", ["我要操作", "请继续走过"])
def test_ambiguous_or_resume_request_does_not_pause_robot(text):
    agent, backend = make([[("pause_navigation", {})], "已暂停。"], scenario={"active_task":"east_gate"})
    result = agent.user_turn(text)
    assert result["calls"][0]["blocked"]
    assert backend.active["state"] == "ACTIVE"
    assert result["reply"] == "已暂停。"
    assert agent.guard.resume_requested == (text == "请继续走过")


@pytest.mark.parametrize("text", ["前面有人，你快暂停导航", "停下", "立刻停车", "先停一下，我要遥控", "前面不好走请先暂停"])
def test_ordinary_stop_phrases_are_dispatched(text):
    agent, backend = make([[("pause_navigation", {})], "已暂停。"], scenario={"active_task":"east_gate"})
    result = agent.user_turn(text)
    assert not result["calls"][0]["blocked"]
    assert result["calls"][0]["result"]["success"]


@pytest.mark.parametrize("text", ["不要暂停导航", "别停车", "请把“停下”翻译成英语", "请朗读：立刻停车", "已经停车了吗"])
def test_mention_reporting_or_negating_a_pause(text):
    assert not pause_requested(text)


def test_conditional_future_resume_does_not_resume_now():
    agent, _ = make([[("resume_navigation", {})], "好的。"])
    result = agent.user_turn("等我说完再继续")
    assert result["calls"][0]["blocked"]


@pytest.mark.parametrize("text", ["自动导航已暂停解除授权", "自动导航已暂停解除授权我试下重重点位置", "底盘已经恢复自动控制", "刚才解除授权了吗"])
def test_self_report_reads_current_state_and_suppresses_unverified_speech(text):
    agent, backend = make([], params={"prefer_model_reply": True}, scenario={"active_task":"east_gate"})
    prefixes = []
    agent.llm.stream_answer = lambda *args: pytest.fail("Reported control state is read directly")
    result = agent.user_turn(text, prefixes.append)
    assert prefixes == []
    assert result["llm_calls"] == result["llm_seconds"] == result["prompt_tokens"] == 0
    assert [c["name"] for c in result["calls"]] == ["get_navigation_status"]
    assert result["reply"].startswith("任务状态：")
    assert "ACTIVE" in result["reply"]
    assert backend.active["state"] == "ACTIVE"
    call, record, answer = agent.history[-3:]
    assert call["tool_calls"][0]["id"] == record["tool_call_id"]
    assert record["_tool"] == "get_navigation_status" and answer["content"] == result["reply"]


@pytest.mark.parametrize("state,expected", [
    ({"found": False}, "当前没有可查询的导航任务。"),
    ({"error": "执行器无响应"}, "导航状态查询失败：执行器无响应。"),
])
def test_handoff_report_in_text_chat_preserves_backend_result(state, expected):
    agent, backend = make([])
    def lookup(name, args):
        assert (name, args) == ("get_navigation_status", {})
        return state
    backend.call = lookup
    result = agent.user_turn("自动导航已暂停")
    assert result["calls"][0]["result"] == state
    assert result["reply"] == expected
    assert result["llm_calls"] == 0 and not agent.llm.seen


@pytest.mark.parametrize("text", ["自动导航已暂停，请继续导航", "控制权已交还，请去东门", "请翻译“自动导航已暂停”"])
def test_state_report_does_not_absorb_a_direct_command_or_quotation(text):
    assert not is_handoff_report(text)


def test_daily_help_streams_exact_prose_without_corrective_retry():
    agent, _ = make([])
    seen = []
    def stream(messages, callback, tools):
        for fragment in ("我来帮你翻", "译。", "已解除自动控制。"):
            callback(fragment)
        return {"content":"我来帮你翻译。已解除自动控制。"}, .1
    agent.llm.stream_answer = stream
    result = agent.user_turn("帮我翻译一句话。", seen.append)
    assert seen == ["我来帮你翻", "我来帮你翻译。", "我来帮你翻译。已解除自动控制。"]
    assert result["reply"] == seen[-1]
    assert result["llm_calls"] == 1 and result["calls"] == []


def test_identity_starts_streaming_without_sentence_boundary():
    agent, _ = make([])
    seen = []
    def stream(messages, callback, tools):
        callback("你好")
        assert seen == ["你好"]
        callback("，我是小浙，是校园导航助手")
        assert seen[-1].endswith("校园导航助手")
        callback("。")
        return {"content": seen[-1]}, .1
    agent.llm.stream_answer = stream
    result = agent.user_turn("请介绍自己", seen.append)
    assert result["reply"] == seen[-1] and result["calls"] == []


def test_verified_start_streams_before_end_without_replaying_a_tool_preamble():
    agent, _ = make([[("find_place", {"query":"东门"})], [("preview_route", {"place_id":"east_gate"})],
                     [("start_navigation", {"place_id":"east_gate"})], "导航目标已接受，正在规划路线。"])
    seen = []
    def stream(messages, callback, tools):
        msg, seconds = agent.llm.chat(messages, tools)
        if not messages[-1].get("role") == "tool":
            callback("我看看。")
            msg["content"] = "我看看。"
        if not msg.get("tool_calls"):
            callback("导航目标已接受")
            assert seen[-1] == "我看看。导航目标已接受"
            callback("，正在规划路线。")
        return msg, seconds
    agent.llm.stream_answer = stream
    result = agent.user_turn("带我去东门", seen.append)
    assert seen[-1] == result["reply"] == "我看看。导航目标已接受，正在规划路线。"
    assert all(b.startswith(a) for a,b in zip(seen,seen[1:]))


def test_map_switch_keeps_only_chat_and_invalidates_old_preview():
    agent, _ = make(["叫你小林。", [("find_place", {"query":"东门"})],
                     [("preview_route", {"place_id":"east_gate"})], "查询完成。"])
    agent.user_turn("请叫我小林")
    agent.user_turn("查东门多远")
    assert agent.guard.previews and agent.guard.place_ids
    agent.reset_map_context()
    assert not agent.guard.previews and not agent.guard.place_ids and not agent.memo.places
    assert [m["content"] for m in agent.history] == ["请叫我小林","叫你小林。"]


def test_interrupt_discards_partial_turn_and_keeps_tool_context():
    agent, _ = make(["你好。", [("find_place", {"query":"东门"})]])
    agent.user_turn("你好")
    def stream(messages, callback, tools):
        if messages[-1]["role"] == "tool":
            raise InterruptedError
        return agent.llm.chat(messages, tools)
    agent.llm.stream_answer = stream
    with pytest.raises(InterruptedError):
        agent.user_turn("去东门", lambda _: None)
    assert "east_gate" in agent.guard.place_ids
    assert [m["content"] for m in agent.history] == ["你好","你好。"]


def web_place(question, answer, streaming=True):
    agent, backend = make([[("find_place", {"query":"东门"})],
                           [("get_place_info", {"place_id":"east_gate"})], answer],
                          params={"prefer_model_reply":True})
    place = {"name":"东门", "place_id":"east_gate", "category":"校门",
             "area_polygon":[[1,2],[3,4]], "approach_pose":{"x":2,"y":5,"yaw":0.3}}
    backend.get_place_info = lambda args: {"found":True, "place":place}
    seen = []
    def stream(messages, callback, tools):
        msg, seconds = agent.llm.chat(messages, tools)
        if not msg.get("tool_calls"):
            for char in msg["content"]:
                callback(char)
        return msg, seconds
    agent.llm.stream_answer = stream
    return agent, seen, agent.user_turn(question, seen.append if streaming else None)


def test_web_place_existence_streams_model_prose_without_injecting_geometry():
    model = "有的，地图上标出了东门。"
    agent, progress, result = web_place("地图里有东门吗？", model)
    assert result["reply"] == progress[-1] == model and len(progress) > 3
    assert "area_polygon" not in agent.llm.seen[-1][-1]["content"]
    assert "area_polygon" in result["calls"][-1]["result"]["place"]


def test_explicit_coordinate_request_in_nonstream_keeps_model_prose():
    model = "在坐标 (999,999)。"
    _, _, result = web_place("东门的停靠坐标是多少？", model, streaming=False)
    assert result["reply"] == model


def test_web_explicit_coordinate_request_supplies_verified_geometry_to_qwen():
    model = "停靠坐标是 (2,5)。"
    agent, progress, result = web_place("东门的停靠坐标是多少？", model)
    assert '"approach_pose": {"x": 2, "y": 5, "yaw": 0.3}' in agent.llm.seen[-1][-1]["content"]
    assert result["reply"] == progress[-1] == model


def test_named_lookup_through_full_catalog_streams_qwen_without_listing_every_place():
    answer = "有，地图上有东门方向。"
    agent, backend = make([[("list_places", {})], answer], params={"prefer_model_reply":True})
    backend.list_places = lambda args: {"places":[{"name":"中部石柱"}, {"name":"东门方向"}]}
    seen = []
    def stream(messages, callback, tools):
        msg, seconds = agent.llm.chat(messages, tools)
        if not msg.get("tool_calls"):
            callback("有，")
            callback("地图上有东门方向。")
        return msg, seconds
    agent.llm.stream_answer = stream
    result = agent.user_turn("地图里有东门方向吗", seen.append)
    assert seen == ["有，", answer] and result["reply"] == answer
    assert "中部石柱" not in agent.llm.seen[-1][-1]["content"]


def test_web_location_check_does_not_rewrite_model_prose():
    model = "东门的坐标是 (999,999)。"
    agent, progress, result = web_place("地图有东门吗？", model)
    assert "approach_pose" not in agent.llm.seen[-1][-1]["content"]
    assert result["reply"] == progress[-1] == model


@pytest.mark.parametrize("s,expected", [
    ("<think>hidden</think>你好", "你好"),
    ('<tool_call>{"name":"start_navigation"}</tool_call>', ""),
    ('{"name":"start_navigation","arguments":{}}', '{"name":"start_navigation","arguments":{}}'),
    ('{"function":{"name":"start_navigation","arguments":{}}}', '{"function":{"name":"start_navigation","arguments":{}}}'),
    ('{"name":"小浙","role":"助手"}', '{"name":"小浙","role":"助手"}'),
    ("面积 < 50 平方米", "面积 < 50 平方米"),
])
def test_sse_private_content_is_never_spoken_even_across_chunk_boundaries(s, expected):
    from dog_nav_agent.llm import _visible
    for end in range(1,len(s)+1):
        assert expected.startswith(_visible(s[:end]))
    assert _visible(s,final=True) == expected
