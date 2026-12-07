"""agent_core: LLM + tool loop (manual 2.2, 4.3, 8.1).

The LLM proposes calls and provides prose. Backend results, not the prose, record what executed.
"""
import json
import re
import threading

from dog_nav_agent import history
from dog_nav_agent.guard import Guard
from dog_nav_agent.llm import LLMError
from dog_nav_agent.prompt import system_prompt
from dog_nav_agent.tools import TOOL_NAMES, TOOLS, request_tools

_PAUSE_VERBS = re.compile(
    r"暂停|中止|停(?:下来?|一下|一停|车|住)|(?:停|刹车)[啊吧呀哦]?$|"
    r"(?:切换到?|改用|交给|换成)(?:手动|人工|遥控)|"
    r"(?:我要|让我|我来|我想)(?:用)?(?:手动控制|遥控|接管)|"
    r"(?:手动|人工|遥控器?)(?:操作|控制|接管)|^(?:手动|人工|遥控器?)$|解除(?:底盘)?(?:自动控制|控制授权|授权)")

_HANDOFF_REPORT = re.compile(
    r"(?:导航|底盘|自动控制|控制权|授权|任务|暂停状态).{0,5}?(?:已经?|被)(?:解[除锁]|暂停|恢复|取消|交给|交还|切换)|"
    r"(?:已经?|刚刚|刚才)(?:解除|恢复|暂停|切换到|交还|交给)(?:了)?(?:自动控制|自动导航|导航|授权|控制权|暂停|遥控)")
_NEW_REQUEST = re.compile(r"(?:(?:[，,。！!；;\s]+(?:小浙[，, ]*)?(?:再|先)?)|(?:请|帮我|麻烦|我想|我要|你先|现在))"
                          r"(?:继续|恢复|出发|前往|去|带我|查|取消|暂停|停下|停一下|停车|切换|解除)")
_QUOTES = re.compile(r'“[^”]*”|「[^」]*」|‘[^’]*’|"[^"]*"')


def is_handoff_report(text):
    """A reported state of navigation/control needs confirmation from the executive."""
    unquoted = _QUOTES.sub(" ", text)
    match = _HANDOFF_REPORT.search(unquoted)
    if not match or re.search(r"翻译|复述|朗读|解释.{0,4}(?:意思|含义)", unquoted):
        return False
    return not _NEW_REQUEST.search(unquoted[match.end():])


def pause_requested(text):
    """Recognize direct requests even when the operator explains the situation first."""
    # A quoted command may be part of a translation or read-aloud request.
    unquoted = _QUOTES.sub(" ", text)
    for clause in re.split(r"[，,。！!？?；;\n]", unquoted):
        for match in _PAUSE_VERBS.finditer(clause):
            before, after = clause[:match.start()], clause[match.end():]
            if re.search(r"(?:不(?:要|用|能|必|会|想)?|别|没有|没让)(?:再|你|执行|立即|直接|马上|自动){0,3}$|"
                         r"已经?|为什么|是否|翻译|复述|朗读|解释|如果|假如|等到|等我", before):
                continue
            if re.search(r"了|了吗|没有|的意思|是什么意思", after):
                continue
            return True
    return False


def pause_reason_text(reason):
    """Translate the executive's observed pause reason without guessing its cause."""
    reasons = {
        "operator_takeover": "已交给人工接管",
        "robot not ready": "底盘未就绪",
        "no base state": "未收到有效的底盘状态",
        "base not armed": "底盘自动控制授权已解除",
        "base not armed (OVERSPEED)": "底盘检测到实测速度超限，已解除自动控制授权",
        "base not armed (TILT)": "底盘检测到机身倾斜超限，已解除自动控制授权",
        "resume_rejected": "恢复导航的请求未被接受",
    }
    return reasons.get(reason, str(reason))


_GEOMETRY = re.compile(r"坐标|经纬度|顶点|多边形|朝向角|(?:\bx|\by|\byaw)\s*[=:：]|"
                       r"[（(\[]\s*-?\d+(?:\.\d+)?\s*[,，]\s*-?\d+", re.I)


def _status_reply(result):
    if result.get("error"):
        return "导航状态查询失败：" + str(result["error"]) + "。"
    if result.get("found") is False:
        return "当前没有可查询的导航任务。"
    status = result.get("status", result)
    return ("任务状态：" + str(status.get("state", "未知")) + "。"
            + str(status.get("progress_text", "")) + str(status.get("failure_reason", "")))


class AgentCore:
    def __init__(self, backend, llm, params):
        self.backend = backend
        self.llm = llm
        self.max_calls = int(params["max_tool_calls_per_turn"])
        self.guard = Guard()
        self.system = {"role": "system", "content": system_prompt()}
        self.prefer_model_reply = bool(params.get("prefer_model_reply"))
        if self.prefer_model_reply:
            self.system["content"] += "\n口头回答直接针对用户的问题。“地图里有东门方向吗”等已指名的问题调用 find_place 查询该名称，用一句话回答。仅在明确索要时读出坐标、标识符或边界顶点。"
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

    def _named_list_entry(self, result):
        """A full catalog can also resolve a question about one explicitly named place."""
        if not re.search(r"有没有|是否有|是否包含|存在|有.{1,24}[吗么]", self.current_request):
            return None
        matches = [p for p in result.get("places", ()) if p["name"] and p["name"] in self.current_request]
        return matches[0] if len(matches) == 1 else None

    def reset_map_context(self):
        """Keep completed conversation, dropping tool outcomes and IDs from the old map."""
        with self.lock:
            self._forget_tool_context()

    def _forget_tool_context(self):
        discard = {m["_turn"] for m in self.history
                   if m.get("tool_calls") or m["role"] == "tool" or "_event" in m}
        self.history = [m for m in self.history if m["_turn"] not in discard]
        self.guard = Guard()
        self.memo = history.Memo()
        self.compactor = history.Compactor(self.compactor.budget, self.compactor.full_min,
                                           self.compactor.max_turns)
        self.last_stats = {}

    def user_turn(self, text, on_progress=None, *, on_first_tool=None):
        """Handle one user utterance. Returns dict: reply, calls[], llm_calls, llm_seconds, llm_error."""
        with self.lock:
            self.turn += 1
            self.current_request = text
            self.guard.new_turn(text)
            command = text.strip().rstrip("吧。！! ").strip()
            polite = r"(?:小浙[，, ]*)?(?:请|麻烦)?(?:帮我|给我)?(?:先)?"
            unquoted_cmd = _QUOTES.sub(" ", command)
            resume_re = re.compile(polite + r"(?:继续|恢复)(?:原来|之前|当前|后续|的)*(?:导航|任务|行走|前进|往前走|走过(?:去)?|走)?")
            self.guard.resume_requested = (
                not re.search(r"不要|别|不用|不能|如果|假如|翻译|复述|朗读|吗|[?？]", unquoted_cmd)
                and any(resume_re.fullmatch(c.strip().rstrip("吧啊呀哦 ")) for c in re.split(r"[，,。！!；;]", unquoted_cmd) if c.strip())
            )
            self.guard.pause_requested = pause_requested(command)
            self._add({"role": "user", "content": text})
            # Match the tool menu to the existing explicit-resume contract. A new
            # destination request must use find/preview/start, including after failure.
            status_only = is_handoff_report(command)
            tools = request_tools(pause=self.guard.pause_requested, resume=self.guard.resume_requested,
                                  status_only=status_only)
            try:
                return self._run(tools=tools, on_progress=on_progress, status_only=status_only, on_first_tool=on_first_tool)
            except InterruptedError:
                self.history = [m for m in self.history if m["_turn"] != self.turn]
                raise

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
                if detail.get("task_id") == "" and detail.get("disarmed") is True:
                    reply = "底盘已解除自动控制授权，当前没有需要保留的导航目标。"
                if detail.get("disarmed") is False:
                    reply = "已请求暂停，底盘解除控制授权尚未确认。"
            reason = state.get("failure_reason") or detail.get("failure_reason") or detail.get("reason")
            if reason:
                reply += "原因：" + (pause_reason_text(reason) if event_type == "task_paused" else str(reason)) + "。"
            self._add({"role": "assistant", "content": reply})
            return dict(reply=reply,calls=[],llm_calls=0,llm_seconds=0.,llm_error="",prompt_tokens=0)

    def _finish_occupied_preview(self, out, place_id, remaining_calls, spoken="", preview_error="PATH_FAILED_205"):
        is_dynamic_block = preview_error in ("PATH_FAILED_206_DYNAMIC", "PATH_FAILED_207_DYNAMIC")
        reply = ("当前实时地图存在临时遮挡，暂时算不出这条路线的距离和用时。"
                 if is_dynamic_block else "起点轮廓与地图障碍重叠，暂时算不出这条路线的距离和用时。")
        if (remaining_calls > 0 and place_id == self.guard.matched_destination
                and place_id not in self.guard.ambiguous_ids.get(self.guard.turn, set())):
            # Continue the user's uniquely resolved goal, replacing any active/paused task
            # atomically so the robot obeys new destination commands while moving or stopped.
            args = {"place_id": place_id}
            call_id = f"start_recovery_{self.turn}"
            self._add({"role": "assistant", "content": "", "tool_calls": [{"id": call_id,
                       "type": "function", "function": {"name": "start_navigation",
                       "arguments": json.dumps(args, ensure_ascii=False)}}]})
            result = self.backend.call("start_navigation", {**args, "replace_current_task": True})
            self.memo.record("start_navigation", args, result)
            self.guard.record("start_navigation", args, result)
            out["calls"].append({"name": "start_navigation", "args": args, "blocked": "",
                                 "result": result, "source": "occupied_start_recovery"})
            self._add({"role": "tool", "tool_call_id": call_id, "_tool": "start_navigation",
                       "_result": result, "content": json.dumps(result, ensure_ascii=False)})
            if result.get("accepted"):
                reply = ("导航目标已接受。当前实时地图存在临时遮挡，导航将尝试清障脱困并重新规划。"
                         if is_dynamic_block else "导航目标已接受。起点轮廓与障碍重叠，导航将检查能否退出后重新规划。")
            elif result.get("reject_reason") == "TASK_ALREADY_ACTIVE":
                reply = "已有导航任务，保留原任务。此次起点受阻，未提交新目标。"
            else:
                reason = str(result.get("reject_reason") or result.get("error") or "未确认")
                reply += "提交失败，原因：" + reason + "。"
        if spoken and not reply.startswith(spoken):
            reply = spoken + reply
        out["reply"] = reply
        out["grounded_readonly_reply"] = True
        self._add({"role": "assistant", "content": reply})
        return out

    def _run(self, tools, on_progress=None, status_only=False, on_first_tool=None):
        out = {"reply": "", "calls": [], "llm_calls": 0, "llm_seconds": 0.0, "llm_error": "",
               "prompt_tokens": 0}
        executed = 0
        turn_start = len(self.history) - 1      # index of this turn's user / event message
        spoken = ""
        while True:
            # cap executed calls, and also all attempts (blocked calls repeated by the model)
            force_text = tools is None or executed >= self.max_calls or len(out["calls"]) >= 2 * self.max_calls
            try:
                messages = self._messages()
                if status_only:
                    # A reported handoff always queries the executive. Reuse the normal
                    # tool dispatch and history without asking the model to echo this call.
                    msg = {"content": "", "tool_calls": [{
                        "id": f"status_{self.turn}", "type": "function",
                        "function": {"name": "get_navigation_status", "arguments": "{}"},
                    }]}
                elif on_progress:
                    def speak_content(piece):
                        nonlocal spoken
                        spoken += piece
                        on_progress(spoken)

                    notice = {"on_tool_start": on_first_tool} if on_first_tool and not out["llm_calls"] else {}
                    msg, secs = self.llm.stream_answer(messages, speak_content, None if force_text else tools, **notice)
                else:
                    msg, secs = self.llm.chat(messages, None if force_text else tools)
            except LLMError as e:
                out["llm_error"] = str(e)
                out["reply"] = spoken
                # Leave interrupted model output out of the next conversation context.
                del self.history[turn_start:]
                return out
            if not status_only:
                out["llm_calls"] += 1
                out["llm_seconds"] += secs
                usage = getattr(self.llm, "last_usage", None) or {}
                out["prompt_tokens"] = max(out["prompt_tokens"], usage.get("prompt_tokens", 0))
            calls = msg.get("tool_calls") or []
            if not calls or force_text:
                # SSE has already sent the public text; finalize without replay.
                reply = msg.get("content") or ""
                out["reply"] = spoken if on_progress else reply
                self._add({"role": "assistant", "content": reply})
                return out
            self._add({"role": "assistant", "content": msg.get("content") or "", "tool_calls": calls})
            occupied_place = None
            occupied_error = ""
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
                if occupied_place is not None:
                    err = "起点受阻，先处理当前预览结果。"
                if err is None and name not in TOOL_NAMES:
                    err = f"没有名为 {name} 的工具"
                if err is None and executed >= self.max_calls:
                    err = f"本轮工具调用已达上限 {self.max_calls} 次，请直接回答用户"
                if err is None:
                    err = self.guard.check(name, args)
                if err is None:
                    executed += 1
                    call_args = ({**args, "replace_current_task": True}
                                 if name == "start_navigation" and args.get("place_id") == self.guard.matched_destination
                                 else args)
                    result = self.backend.call(name, call_args)
                    if name == "preview_route" and result.get("error") in (
                            "PATH_FAILED_205", "PATH_FAILED_206_DYNAMIC", "PATH_FAILED_207_DYNAMIC"):
                        occupied_place = args["place_id"]
                        occupied_error = result["error"]
                    self.guard.record(name, args, result)
                    self.memo.record(name, args, result)
                else:
                    record["blocked"] = err
                    result = {"error": err}
                record["result"] = result
                out["calls"].append(record)
                model_result = result
                if self.prefer_model_reply and name == "find_place" and result.get("ambiguous"):
                    choices = "还是".join(c["name"] for c in result["candidates"])
                    model_result = {**result, "clarification": f"目的地未确定。请现在直接问用户：{choices}？用户选好后再预览路线。"}
                elif self.prefer_model_reply and name == "get_place_info" and result.get("found"):
                    # An existence or description question does not need a polygon with
                    # tens of XYZ triples in the prompt. Preserve its full trace for audit.
                    place = result["place"]
                    fields = ("name", "category", "description", "aliases", "navigation_ready")
                    if _GEOMETRY.search(self.current_request):
                        fields += ("approach_pose", "area_polygon")
                    model_result = {**result, "place": {key: place[key] for key in fields if key in place}}
                elif self.prefer_model_reply and name == "list_places" and not result.get("error"):
                    match = self._named_list_entry(result)
                    if match:
                        model_result = {"map_version":result.get("map_version"), "requested_place":match,
                                        "found":True, "total_places":len(result["places"])}
                self._add({"role": "tool", "tool_call_id": call.get("id", name),
                           "content": json.dumps(model_result, ensure_ascii=False), "_tool": name, "_result": result})
            if occupied_place is not None:
                return self._finish_occupied_preview(out, occupied_place, self.max_calls - executed, spoken, occupied_error)
            if status_only:
                out["reply"] = _status_reply(out["calls"][-1]["result"])
                out["grounded_readonly_reply"] = True
                self._add({"role":"assistant", "content":out["reply"]})
                return out
