import json
from unittest.mock import patch

import pytest

from application.voice.external_reply import ExternalReply
from dog_nav_agent.agent import AgentCore
from dog_nav_agent.llm import LLM


class FakeSSE:
    def __init__(self, deltas):
        self.deltas = deltas

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def __iter__(self):
        for delta in self.deltas:
            yield b"data: " + json.dumps({"choices": [{"delta": delta}]}).encode()
        yield b"data: [DONE]"


class Backend:
    def __init__(self):
        self.calls = []

    def call(self, name, args):
        self.calls.append((name, args))
        return {"battery_pct": 61, "raw": "PRIVATE_BACKEND_PAYLOAD"}


@pytest.mark.parametrize("prefer_model_reply", [False, True])
def test_native_sse_agent_to_external_reply(prefer_model_reply):
    async def run():
        backend = Backend()
        llm = LLM(model="fake")
        agent = AgentCore(backend, llm, {"max_tool_calls_per_turn": 8,
                                        "prefer_model_reply": prefer_model_reply})
        deltas = [{"role": "assistant", "reasoning": "SECRET"},
                  {"content": "  我来查一下"},
                  {"content": "<th"},
                  {"content": "ink>SECRET</thi"},
                  {"content": "nk>导航。", "tool_calls": [
                      {"index": 0, "id": "first", "function": {"name": "get_robot_state",
                                                             "arguments": "{"}}]},
                  {"tool_calls": [{"index": 0, "function": {"arguments": "}"}}]},
                  {"content": "\n工具之后的普通文字。"},
                  {"role": "tool", "content": "PRIVATE_ROLE_PAYLOAD"},
                  {"content": "MORE_PRIVATE_ROLE_PAYLOAD"}]
        finish = [{"reasoning_content": "SECRET"},
                  {"content": "<tool_res"},
                  {"content": "ponse>PRIVATE_FALLBACK_PAYLOAD</tool_response>"},
                  {"content": "现在就"}, {"content": "出发。 "}]
        external = ExternalReply()
        snapshots = []

        def progress(text):
            snapshots.append(text)
            external.update(text, final=False)

        requests = []

        def urlopen(req, **kwargs):
            requests.append(json.loads(req.data))
            return FakeSSE((deltas, finish)[len(requests) - 1])

        with patch("urllib.request.urlopen", side_effect=urlopen):
            result = agent.user_turn("你好，顺便说说当前电量", on_progress=progress)

        expected = "  我来查一下导航。\n工具之后的普通文字。现在就出发。 "
        assert snapshots == ["  我来查一下", "  我来查一下导航。",
                             "  我来查一下导航。\n工具之后的普通文字。",
                             "  我来查一下导航。\n工具之后的普通文字。现在就",
                             expected]
        assert result["reply"] == expected
        assert result["llm_calls"] == 2
        assert backend.calls == [("get_robot_state", {})]
        assert requests[1]["messages"][-2]["content"] == "  我来查一下导航。\n工具之后的普通文字。"
        assert requests[1]["messages"][-1]["role"] == "tool"
        assert "PRIVATE_BACKEND_PAYLOAD" in requests[1]["messages"][-1]["content"]
        assert agent.history[-1]["content"] == "现在就出发。 "
        external.update(result["reply"], final=True)
        assert [event["content"] async for event in external.chat_stream([])] == [
            "  我来查一下", "导航。", "\n工具之后的普通文字。", "现在就", "出发。 "]
    # The reply queue is fully prefilled, so consumption requires no socket-backed loop.
    with pytest.raises(StopIteration):
        run().send(None)


@pytest.mark.parametrize("tool_envelope", [
    '{"tool_calls":[{"name":"get_robot_state","arguments":{}}]}',
    '{"FUNCTION":{"name":"get_robot_state","arguments":{}}}',
    '```json\n[{"name":"get_robot_state","arguments":{}}]\n```',
    '<tool_call><function=get_robot_state></function></tool_call>',
])
def test_only_reserved_markup_is_removed_at_every_boundary(tool_envelope):
    llm = LLM(model="fake")
    pieces = []
    with patch("urllib.request.urlopen", return_value=FakeSSE(
            [{"content": c} for c in tool_envelope])):
        result, _ = llm.stream_answer([], pieces.append)
    expected = "" if tool_envelope.startswith("<tool_call>") else tool_envelope
    assert result["content"] == expected
    assert "".join(pieces) == expected


def test_direct_text_does_not_call_or_retry_tools():
    llm = LLM(model="fake")
    backend = Backend()
    agent = AgentCore(backend, llm, {"max_tool_calls_per_turn": 8})
    pieces = []
    with patch("urllib.request.urlopen", return_value=FakeSSE(
            [{"content": "我来"}, {"content": "查一下导航。"}])) as request:
        result = agent.user_turn("你好", on_progress=pieces.append)
    assert backend.calls == []
    assert request.call_count == 1
    assert pieces == ["我来", "我来查一下导航。"]
    assert result["reply"] == pieces[-1]


def test_streamed_tool_request_still_obeys_guard():
    llm = LLM(model="fake")
    backend = Backend()
    agent = AgentCore(backend, llm, {"max_tool_calls_per_turn": 8})
    pieces = []
    start = FakeSSE([{"content": "我看看。", "tool_calls": [
        {"index": 0, "id": "start",
         "function": {"name": "start_navigation", "arguments": '{"place_id":"east_gate"}'}}]}])
    finish = FakeSSE([{"content": "没有执行。"}])
    with patch("urllib.request.urlopen", side_effect=[start, finish]):
        result = agent.user_turn("你好", on_progress=pieces.append)
    assert backend.calls == []
    assert result["calls"][0]["blocked"]
    assert pieces == ["我看看。", "我看看。没有执行。"]
    assert result["reply"] == pieces[-1]


def test_broken_sse_keeps_only_already_emitted_prose_and_error_metadata():
    agent = AgentCore(Backend(), LLM(model="fake"), {"max_tool_calls_per_turn": 8})
    observed = []

    class BrokenSSE(FakeSSE):
        def __iter__(self):
            yield b'data: {"choices":[{"delta":{"content":"first "}}]}'
            raise OSError("connection lost")

    with patch("urllib.request.urlopen", return_value=BrokenSSE([])):
        result = agent.user_turn("你好", on_progress=observed.append)
    assert observed == ["first "]
    assert result["reply"] == "first " and result["llm_error"] == "connection lost"
    assert agent.history == []


def test_nonstream_chat_routes_message_fields_structurally():
    import io

    llm = LLM(model="fake")
    prose = ' {"name":"start_navigation","arguments":{}} '
    message = {"role": "assistant", "content": "<think>SECRET</think>" + prose,
               "reasoning_content": "SECRET", "tool_calls": [{"id": "example"}]}
    with patch("urllib.request.urlopen", return_value=io.BytesIO(
            json.dumps({"choices":[{"message":message}]}).encode())):
        result, _ = llm.chat([])
    assert result["content"] == prose
    assert result["tool_calls"] == [{"id": "example"}]
