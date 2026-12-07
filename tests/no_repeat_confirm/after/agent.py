"""agent_core: LLM + tool loop (manual 2.2, 4.3, 8.1).

The LLM only reads tool fields, decides and talks. It never produces status fields: every value it can
quote comes from a backend result (nav_executive / place_registry, or the mock in evaluation).
Event driven: the LLM is called only for a user utterance or a key event (handle_event).
"""
import json
import re
import threading

from dog_nav_agent import history
from dog_nav_agent.guard import Guard
from dog_nav_agent.llm import LLMError
from dog_nav_agent.prompt import system_prompt
from dog_nav_agent.tools import TOOL_NAMES, TOOLS

LLM_DOWN_REPLY = "抱歉，我现在暂时无法处理语音指令，正在进行的导航不受影响。"

# Action claims in a reply must be backed by a successful call of that tool in the same user turn
# (phase-4 evaluation: both models sometimes said "已停止/已出发" without calling the tool; phase 5:
# "现在就出发" slipped through a fixed phrase list, hence patterns). Clauses that are questions
# ("要出发吗？") are not claims.
ACTION_CLAIMS = {
    "start_navigation": re.compile(r"(已经?|现在|马上|这就|立即|立刻)就?(出发|开始导航|动身|带[你您]去|送[你您]去)|出发了"
                                   r"|正在(为[你您])?规划|准备(前往|出发|去|带[你您])"),
    "cancel_navigation": re.compile(r"(已经?|正在|这就|马上|立即)(为[你您])?(停止|停下|取消)|停下了|取消了"),
    "close_road": re.compile(r"(已经?|将|会)(将其|把它)?(封闭|关闭|封路|封上)|已经?[将把].{1,12}?(封闭|关闭|封上)"
                             r"|(会|将|正在|已经?)(为[你您])?(自动)?(绕行|绕开)|绕开它"),
    "reopen_road": re.compile(r"已经?(恢复通行|解封|重新开放|恢复开放)"),
}
# with no tool call at all in the turn: "checking / I'll do it for you" (phase 5: "我来帮你重新开放东门路"
# without calling reopen_road)
LOOKUP_CLAIMS = re.compile(r"正在(查询|检查|查看|确认)|请稍等|我(先|来)?查一下|我来(帮|为)[你您]|我这就|马上(帮|为)[你您]")
_CLAUSE_END = "。！!？?；;，,\n"
SUCCESS_FIELD = {"start_navigation": "accepted", "cancel_navigation": "canceled",
                 "close_road": "applied", "reopen_road": "applied"}
CLAIM_NUDGE = ("[系统校验] 你的回答里说了 {}，但本轮没有成功调用对应的工具。"
               "如果需要这个动作或信息，现在就调用工具；否则改正回答，不要说做了没做的事。")
CLAIM_FALLBACK = "抱歉，这个操作没有执行，请再说一次。"


def _first_statement(pattern, text):
    """First match of pattern whose clause is not a question; returns the matched text or None."""
    for m in pattern.finditer(text):
        end = m.end()
        while end < len(text) and text[end] not in _CLAUSE_END:
            end += 1
        clause_tail = text[m.end():end + 1]
        if "吗" in clause_tail or "？" in clause_tail or "?" in clause_tail:
            continue
        return m.group(0)
    return None


def unbacked_claims(reply, calls):
    """[(tool, phrase)] for action phrases in reply without a successful call of that tool."""
    done = {c["name"] for c in calls
            if c["name"] in SUCCESS_FIELD and not c["blocked"] and (c["result"] or {}).get(SUCCESS_FIELD[c["name"]])}
    found = []
    for tool, pattern in ACTION_CLAIMS.items():
        if tool in done:
            continue
        w = _first_statement(pattern, reply)
        if w:
            found.append((tool, w))
    if not calls:                       # "I am checking, please wait" with no tool call at all
        w = _first_statement(LOOKUP_CLAIMS, reply)
        if w:
            found.append(("查询类工具", w))
    return found


def grounded_readonly_reply(calls):
    """Render factual lookup answers from this turn only; tool selection remains LLM-owned.

    Read-only state/place turns have a deliberately bounded output vocabulary.
    Arbitrary semantic prose cannot be validated against absent map metadata.
    """
    if not calls or any(c["blocked"] for c in calls):
        return None
    for call in reversed(calls):
        result = call["result"] or {}
        if call["name"] in ("pause_navigation", "resume_navigation"):
            return result.get("message") or result.get("error") or "操作未确认。"
        if call["name"] == "start_navigation" and result.get("accepted"):
            return "导航目标已接受，正在规划。接单不代表已经开始移动。"
        if call["name"] == "get_navigation_status":
            status = result.get("status", result)
            return "任务状态：" + str(status.get("state", "未知")) + "。" + str(status.get("progress_text", "")) + str(status.get("failure_reason", ""))
    names = {c["name"] for c in calls}
    if names == {"list_places"}:
        result = calls[-1]["result"] or {}
        if result.get("error"):
            return "地点列表查询失败：" + str(result["error"]) + "。"
        places = result.get("places", [])
        if not places:
            return "当前地图尚未标注地点。"
        labels = [str(p["name"]) + ("（停靠目标已配置）" if p["navigation_ready"]
                                     else "（停靠目标尚未配置）") for p in places]
        return "当前地图的地点：" + "、".join(labels) + "。路线是否可达需再预览确认。"
    if names == {"get_robot_state"}:
        state = calls[-1]["result"] or {}
        if state.get("error"):
            return "机器人状态查询失败：" + str(state["error"])
        loc = state.get("localization_state", "UNKNOWN")
        parts = ["定位状态：" + str(loc) + "。"]
        if loc == "OK" and state.get("at_place_name"):
            parts.append("当前地点：" + str(state["at_place_name"]) + "。")
        else:
            parts.append("当前所在地点尚未确认。")
        if loc == "OK" and state.get("nearest_node_name"):
            parts.append("最近节点：" + str(state["nearest_node_name"]) + "。")
        if state.get("pose"):
            parts.append("地图坐标记录（米、弧度）：" + json.dumps(state["pose"], ensure_ascii=False) + "。")
        for key, label in (("battery_pct", "电量（%）"), ("active_task_id", "当前任务"),
                           ("map_version", "地图版本"), ("nearest_node_id", "最近节点 ID")):
            if key in state and state[key] is not None:
                parts.append(label + "：" + str(state[key]) + "。")
        return "".join(parts)
    if names <= {"find_place", "get_place_info"} and "get_place_info" in names:
        parts = []
        for call in calls:
            if call["name"] != "get_place_info":
                continue
            result = call["result"] or {}
            if result.get("error"):
                parts.append("地点查询失败：" + str(result["error"]) + "。")
                continue
            if not result.get("found"):
                parts.append("未找到该地点。")
                continue
            place = result["place"]
            parts.append("地点：" + str(place["name"]) + "。")
            parts.append("类别：" + str(place.get("category") or "未提供") + "。")
            parts.append("描述：" + str(place.get("description") or "未提供") + "。")
            for key, label in (("place_id", "地点 ID"), ("aliases", "别名"),
                               ("approach_pose", "到达姿态（地图坐标，米、弧度）"),
                               ("approach_node_id", "到达节点 ID"), ("area_polygon", "标注区域顶点（地图坐标，米）")):
                if key in place and place[key] is not None:
                    parts.append(label + "：" + json.dumps(place[key], ensure_ascii=False) + "。")
            if "navigation_ready" in place:
                parts.append("导航目标：" + ("已配置。" if place["navigation_ready"] else "尚未配置。"))
        return "".join(parts)
    return None


class AgentCore:
    def __init__(self, backend, llm, params):
        self.backend = backend
        self.llm = llm
        self.max_calls = int(params["max_tool_calls_per_turn"])
        self.guard = Guard()
        self.system = {"role": "system", "content": system_prompt()}
        # history compaction (history.py): append-only until the budget is exceeded, then one step
        self.compactor = history.Compactor(int(params.get("history_token_budget", 4000)),
                                           int(params.get("history_full_turns_min", 2)),
                                           int(params.get("history_max_turns", 30)))
        self.memo = history.Memo()
        self.history = []                     # entries carry private "_" keys, stripped before sending
        self.last_stats = {}
        self.turn = 0
        self.lock = threading.Lock()          # one conversation step at a time (user turns and events)

    def _add(self, msg):
        msg["_turn"] = self.turn
        self.history.append(msg)

    def _messages(self):
        msgs, self.last_stats = self.compactor.build(self.history, self.memo)
        return [self.system] + msgs

    def user_turn(self, text):
        """Handle one user utterance. Returns dict: reply, calls[], llm_calls, llm_seconds, llm_error."""
        with self.lock:
            self.turn += 1
            self.guard.new_turn()
            self.guard.resume_requested = bool(re.fullmatch(r"[请帮我]*[继恢][续复](?:原来|之前|当前|后续|的)*(?:导航|任务|行走)?[吧。！! ]*", text.strip()))
            self._add({"role": "user", "content": text})
            return self._run(tools=TOOLS)

    def handle_event(self, event_type, detail, status):
        """Key event (task_finished / recovery / localization_changed to DEGRADED|LOST): tell the user.

        status is the status record from get_navigation_status (a backend result), attached by code.
        """
        with self.lock:
            content = (f"[系统事件] {event_type} {json.dumps(detail, ensure_ascii=False)}\n"
                       f"状态记录：{json.dumps(status, ensure_ascii=False)}")
            self.turn += 1
            self._add({"role": "user", "content": content, "_event": (event_type, detail, status)})
            state = status.get("status", status)
            reply = "任务状态：" + str(state.get("state", detail.get("state", "未知"))) + "。" + str(state.get("progress_text", ""))
            if event_type == "recovery":
                reply = "导航正在尝试恢复或重新规划；尚未确认恢复行进。"
            if event_type == "task_paused":
                reply = "自动导航已暂停，目标保留。调整完成后说“继续导航”，将从当前位置重新规划。"
            reason = state.get("failure_reason") or detail.get("failure_reason")
            if reason:
                reply += "原因：" + str(reason) + "。"
            self._add({"role": "assistant", "content": reply})
            return dict(reply=reply,calls=[],llm_calls=0,llm_seconds=0.,llm_error="",prompt_tokens=0)

    def _run(self, tools):
        out = {"reply": "", "calls": [], "llm_calls": 0, "llm_seconds": 0.0, "llm_error": "",
               "unbacked_claims": [], "prompt_tokens": 0}
        executed = 0
        nudged = False
        turn_start = len(self.history) - 1      # index of this turn's user / event message
        while True:
            # cap executed calls, and also all attempts (blocked calls repeated by the model)
            force_text = tools is None or executed >= self.max_calls or len(out["calls"]) >= 2 * self.max_calls
            try:
                msg, secs = self.llm.chat(self._messages(), None if force_text else tools)
            except LLMError as e:
                out["llm_error"] = str(e)
                out["reply"] = LLM_DOWN_REPLY
                # forget the whole turn: a stored fallback reply was copied by the model later
                # (phase 5: after an LLM outage it answered events with "暂时无法处理" although it was up)
                del self.history[turn_start:]
                return out
            out["llm_calls"] += 1
            out["llm_seconds"] += secs
            usage = getattr(self.llm, "last_usage", None) or {}
            out["prompt_tokens"] = max(out["prompt_tokens"], usage.get("prompt_tokens", 0))
            calls = msg.get("tool_calls") or []
            if not calls or force_text:
                reply = (msg.get("content") or "").strip()
                claims = unbacked_claims(reply, out["calls"]) if tools is not None else []
                if claims:
                    out["unbacked_claims"].append(claims)
                    if not nudged and not force_text:
                        # one correction round: the model said it did something it did not do
                        nudged = True
                        self._add({"role": "assistant", "content": reply})
                        self._add({"role": "user", "content": CLAIM_NUDGE.format(
                            "、".join(f"“{w}”（需要 {t} 成功）" for t, w in claims))})
                        continue
                    reply = CLAIM_FALLBACK
                grounded = grounded_readonly_reply(out["calls"]) if tools is not None else None
                if grounded is not None:
                    reply = grounded
                    out["grounded_readonly_reply"] = True
                out["reply"] = reply
                self._add({"role": "assistant", "content": reply})
                return out
            self._add({"role": "assistant", "content": msg.get("content") or "", "tool_calls": calls})
            for call in calls:
                name = call["function"]["name"]
                record = {"name": name, "args": None, "blocked": "", "result": None}
                try:
                    args = json.loads(call["function"].get("arguments") or "{}")
                    if not isinstance(args, dict):
                        raise ValueError("arguments must be an object")
                except ValueError as e:
                    args, err = {}, f"参数不是合法 JSON：{e}"
                else:
                    err = None
                record["args"] = args
                if err is None and name not in TOOL_NAMES:
                    err = f"没有名为 {name} 的工具"
                if err is None and executed >= self.max_calls:
                    err = f"本轮工具调用已达上限 {self.max_calls} 次，请直接回答用户"
                if err is None:
                    err = self.guard.check(name, args)
                if err is None:
                    executed += 1
                    result = self.backend.call(name, args)
                    self.guard.record(name, args, result)
                    self.memo.record(name, args, result)
                else:
                    record["blocked"] = err
                    result = {"error": err}
                record["result"] = result
                out["calls"].append(record)
                self._add({"role": "tool", "tool_call_id": call.get("id", name),
                           "content": json.dumps(result, ensure_ascii=False), "_tool": name, "_result": result})
