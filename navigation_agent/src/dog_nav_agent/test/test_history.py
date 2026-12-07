"""Unit tests for conversation history compaction (dog_nav_agent/history.py)."""
import json

from dog_nav_agent import history as H
from test_agent import make

STATUS = {"task_id": "task-1", "place_id": "east_gate", "place_name": "东门", "state": "ACTIVE",
          "elapsed_s": 20.0, "localization_state": "OK", "distance_remaining_m": 12.0, "eta_s": 24,
          "recoveries": 0, "progress_text": "正在中央大道，剩余约12米", "current_edge_id": 105,
          "current_edge_name": "中央大道",
          "events": [{"t": i, "type": "edge_changed", "detail": {"to_edge_id": 100 + i}} for i in range(10)]}


def test_compact_results_keep_ids_and_numbers_only():
    fp = H.compact_result("find_place", {"candidates": [{"place_id": "east_gate", "name": "东门",
                                                         "approach_node_id": 3, "matched_by": "exact_name",
                                                         "score": 1.0}], "ambiguous": False})
    assert fp == {"candidates": [{"place_id": "east_gate", "name": "东门"}], "ambiguous": False}
    pr = H.compact_result("preview_route", {"node_ids": [1, 2, 3], "edge_ids": [7, 8], "length_m": 22.0,
                                            "est_duration_s": 44, "closed_edges_in_effect": []})
    assert pr == {"length_m": 22.0, "est_duration_s": 44}
    st = H.compact_result("get_navigation_status", STATUS)
    assert "events" not in st and st["distance_remaining_m"] == 12.0 and st["current_edge_name"] == "中央大道"
    assert "recoveries" not in st                                  # 0 recoveries is left out
    rd = H.compact_result("find_road", {"segments": [{"edge_ids": [104, 105], "name": "中央大道", "class": "road",
                                                      "start_node_name": "A", "end_node_name": "B"}],
                                        "multiple_segments": False})
    assert rd["segments"][0]["edge_ids"] == [104, 105] and "class" not in rd["segments"][0]
    assert H.compact_result("preview_route", {"error": "UNKNOWN_PLACE", "closed_edges_in_effect": []}) == \
        {"error": "UNKNOWN_PLACE"}
    assert H.compact_result("start_navigation", {"error": "blocked"}) == {"error": "blocked"}


def _session(budget, full_min=2, max_turns=20, turns=6):
    """Agent with `turns` user turns, each calling get_navigation_status once."""
    script = []
    for _ in range(turns):
        script += [[("get_navigation_status", {})], "正在中央大道。"]
    script += ["好的。"]
    agent, _ = make(script, params={"history_token_budget": budget, "history_full_turns_min": full_min,
                                    "history_max_turns": max_turns}, scenario={"active_task": "east_gate"})
    for i in range(turns):
        agent.user_turn(f"到哪了{i}")
    agent.user_turn("谢谢")
    return agent, agent.llm.seen[-1]


def test_unlimited_budget_sends_everything_in_full():
    agent, sent = _session(budget=10 ** 6)
    assert agent.last_stats["compact"] == 0 and agent.last_stats["dropped"] == 0
    assert all(not m["content"].startswith("（第") for m in sent if m["role"] == "tool")


def test_budget_zero_keeps_newest_turns_and_a_memo():
    agent, sent = _session(budget=0)                    # every request is over budget -> compacts
    assert agent.last_stats["full"] == 2 and agent.last_stats["compact"] == 0
    memo = sent[1]["content"]
    assert memo.startswith(H.MEMO_HEAD) and "「到哪了0」" in memo and "东门/east_gate" not in memo
    assert not any(k.startswith("_") for m in sent for k in m)      # private keys stripped


def test_medium_budget_compacts_older_turns_and_keeps_tool_calls():
    agent, sent = _session(budget=2000, turns=12)                  # one full turn here is ~280 tokens
    assert agent.compactor.compactions >= 1 and agent.last_stats["full"] >= 2
    compact_tool_msgs = [m for m in sent if m["role"] == "tool" and m["content"].startswith("（第")]
    assert compact_tool_msgs and all("events" not in json.loads(m["content"].split("）", 1)[1])
                                     for m in compact_tool_msgs)
    # every tool result still follows its assistant tool call (the "call tools" pattern stays visible)
    for i, m in enumerate(sent):
        if m["role"] == "tool":
            assert sent[i - 1]["role"] in ("assistant", "tool")


def test_levels_are_newest_full_then_compact_then_dropped():
    agent, sent = _session(budget=600, turns=10)
    tool_texts = [m["content"] for m in sent if m["role"] == "tool"]
    kinds = ["c" if t.startswith("（第") else "f" for t in tool_texts]
    assert kinds == sorted(kinds)                                  # all compact ones come before full ones
    assert agent.last_stats["dropped"] > 0 and sent[1]["content"].startswith(H.MEMO_HEAD)


def _long(budget, turns=20, max_turns=30):
    script = []
    for _ in range(turns):
        script += [[("get_navigation_status", {})], "正在中央大道。"]
    agent, _ = make(script, params={"history_token_budget": budget, "history_max_turns": max_turns},
                    scenario={"active_task": "east_gate"})
    for i in range(turns):
        agent.user_turn(f"到哪了{i}")
    return agent


def test_compaction_happens_in_steps_not_every_turn():
    agent = _long(budget=1500)
    assert agent.compactor.floor > 0
    assert 1 <= agent.compactor.compactions <= 20 // 3      # far fewer steps than turns


def test_requests_between_compactions_extend_the_previous_one():
    """vLLM prefix caching only helps if a request starts with the previous request unchanged."""
    agent = _long(budget=1500)
    seen = agent.llm.seen
    breaks = sum(1 for a, b in zip(seen, seen[1:]) if b[:len(a)] != a)
    assert breaks == agent.compactor.compactions


def test_memo_lists_places_roads_and_closures_from_tool_results():
    memo = H.Memo()
    memo.record("find_place", {}, {"candidates": [{"place_id": "east_gate", "name": "东门"}]})
    memo.record("find_road", {}, {"segments": [{"edge_ids": [104, 105], "name": "中央大道"}]})
    memo.record("close_road", {"edge_ids": [104, 105]}, {"applied": True})
    memo.record("start_navigation", {"place_id": "east_gate"}, {"accepted": True, "task_id": "task-1"})
    text = memo.render(["东门多远"])
    assert "东门/east_gate" in text and "中央大道/[104,105]" in text and "task-1" in text and "「东门多远」" in text
    assert "关闭且尚未恢复" in text
    memo.record("reopen_road", {"edge_ids": [104, 105]}, {"applied": True, "reopened_edge_ids": [104, 105]})
    assert "关闭且尚未恢复" not in memo.render()
