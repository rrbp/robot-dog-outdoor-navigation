"""Unified web & voice Agent: no tab-lease lockouts and never triggers map/Nav2 reloads."""
from contextlib import contextmanager
from pathlib import Path
from importlib.util import find_spec
import re
import sys
from threading import Event, Lock
from time import monotonic, monotonic_ns, sleep, time_ns

from map_store import bundle_path
from operator_intent import urgent_pause
from voice.place_review import resolve_voice_place

ROOT = Path(__file__).resolve().parents[2]
if find_spec("dog_nav_agent") is None:
    sys.path.insert(0, str(ROOT / "navigation_agent/src/dog_nav_agent"))

PLACE_TOOLS = {"list_places", "find_place", "get_place_info"}
MOTION_TOOLS = {"start_navigation", "cancel_navigation", "pause_navigation", "resume_navigation"}
_PURE_QUERY_RE = re.compile(
    r"不要|别|不用|不能|如果|假如|翻译|复述|朗读|多远|多久|几分钟|几米|距离|时间|路线|怎么(?:走|去|到)|预览|查询|查看|介绍|在哪|吗|[?？]"
)
_RETURN_GO_RE = re.compile(r"(?:回到?|返回)\s*[^\s，,。！？!?；;]+")
_TRANSIENT_PREVIEW_ERRORS = {"PLANNER_SERVER_UNAVAILABLE", "PATH_REQUEST_REJECTED", "LOCALIZATION_NOT_OK"}


def is_explicit_go_intent(text: str) -> bool:
    """True when user explicitly asked to go/navigate to a place (not a pure distance/route query)."""
    raw = (text or "").strip()
    if not raw or _PURE_QUERY_RE.search(raw):
        return False
    from dog_nav_agent.guard import requested_destination
    if requested_destination(raw):
        return True
    return bool(_RETURN_GO_RE.search(raw))


def _is_btc_localized(app) -> bool:
    reloc = getattr(app, "relocalizer", None)
    if reloc is not None:
        return bool(reloc.is_localized())
    b = app.bridge.snapshot()
    return (b.get("localization") or {}).get("navigation_state") == "OK" and bool(b.get("current_pose"))


class Replaced(InterruptedError):
    pass


class Conversation:
    def __init__(self):
        self.lock = Lock()
        self.core = None
        self.context = None
        self.last_used = monotonic()
        self.active = {}
        self.interrupted_through = 0
        self.last_order = 0
        self.event_seq = 0
        self.pending_go_intent = False


def catalog_result(name, args, package):
    from dog_nav_nodes.textmatch import rank

    places = {p["place_id"]: p for p in package.places}
    if name == "list_places":
        return {"map_version": package.map_version, "places": [
            {"place_id": pid, "name": p["name"], "navigation_ready": bool(p.get("approach_pose"))}
            for pid, p in places.items()
        ]}
    if name == "get_place_info":
        p = places.get(args.get("place_id"))
        return {"found": True, "place": {**p, "navigation_ready": bool(p.get("approach_pose"))}} if p else {"found": False}
    items = [(pid, p["name"], p.get("aliases", [])) for pid, p in places.items()]
    ranked, ambiguous = rank(str(args.get("query", "")), items, 0.6, 0.1)
    return {"ambiguous": ambiguous, "candidates": [
        {"place_id": pid, "name": places[pid]["name"], "score": score, "matched_by": how}
        for pid, score, how in ranked
    ]}


class Turn:
    def __init__(self, service, client, data, cancel, *, chat=None, inherited_go=False):
        self.service, self.app, self.client, self.chat = service, service.app, client, chat
        self.explicit_session = bool(data.get("session_id"))
        self.session = (data.get("session_id") or None, data.get("map_version") or None)
        self.order, self.cancel = data["order"], cancel
        self.stamp = monotonic_ns()
        self.raw_text = str(data.get("text") or "")
        self.voice_text = self.raw_text if data.get("source") == "voice" else ""
        self.inherited_go = bool(inherited_go)
        self.package = None
        self.package_map = None
        self.progress = None

    def current(self):
        if self.cancel.is_set() or self.app.closing.is_set():
            raise Replaced("这条指令已中断。")

    def state(self):
        self.current()
        state = self.app.workflow.snapshot() if self.app.workflow else {}
        live = (state.get("session_id") or None, state.get("map_version") or None)
        if self.explicit_session and self.session != live:
            raise Replaced("活动地图已切换，请重新发送导航指令。")
        if not self.explicit_session and live[0]:
            self.session = live
        return state

    def _ros_backend(self):
        if self.service.ros is None:
            from dog_nav_agent.backend_ros import RosBackend
            self.service.ros = RosBackend(self.app.bridge.node)
        return self.service.ros

    def call(self, name, args):
        app = self.app
        with app.control:
            s = self.state()
            if not s.get("session_id") or s.get("mode") != "localization" or s.get("phase") != "ready":
                return {"error": "尚未加载导航地图，请先在地图库选择地图并点击「加载地图」。"}
            map_id = s["map_id"]
            map_version = s["map_version"]
            nav_enabled = bool(s.get("nav_enabled"))

        # Place lookups read directly from the active map package (always fresh, works before or after arming).
        if name in PLACE_TOOLS:
            from dog_nav_map.map_package import load_grid
            path = bundle_path(getattr(app, "root", ROOT), map_id)
            if self.package is None or self.package_map != (map_id, map_version):
                self.package = load_grid(str(path))
                self.package_map = (map_id, map_version)
            result = catalog_result(name, args, self.package)
            if name == "find_place" and self.voice_text:
                result = resolve_voice_place(
                    self.voice_text, args.get("query"), result,
                    lambda: {"places": self.package.places},
                )
            if name == "find_place" and result.get("ambiguous") and self.chat is not None:
                if is_explicit_go_intent(self.raw_text) or (self.inherited_go and not _PURE_QUERY_RE.search(self.raw_text)):
                    self.chat.pending_go_intent = True
            return result

        if name in ("find_road", "close_road", "reopen_road"):
            return {"error": "栅格导航不使用路网工具。"}

        if name == "get_robot_state":
            b = app.bridge.snapshot()
            pose = b.get("current_pose")
            f = app.field.snapshot() if app.field else {}
            result = {
                "map_version": map_version,
                "localization_state": (b.get("localization") or {}).get("navigation_state") or "UNKNOWN",
                "localization_stage": b.get("stage") or "UNKNOWN",
                "nav_enabled": nav_enabled,
                "nav_ready": bool(f.get("stack_ready")),
                "armed": bool(f.get("armed")),
                "relocalizing": bool(getattr(app, "relocalizer", None) and app.relocalizer.is_active()),
            }
            if pose:
                result["pose"] = {k: pose[k] for k in ("x", "y", "yaw")}
            return result

        if name == "auto_relocalize":
            reloc = getattr(app, "relocalizer", None)
            if reloc is None:
                return {
                    "success": False,
                    "localized": _is_btc_localized(app),
                    "error": "当前工作台未启用自动重定位模块。",
                }
            action = str(args.get("action") or "start").strip().lower()
            if action == "cancel":
                return reloc.cancel()
            force_reset = bool(args.get("force_reset", False))
            if reloc.is_localized() and not force_reset:
                nav_ready = reloc.is_nav_ready()
                if not nav_ready:
                    w = reloc.wait_nav_ready(10.0, progress_cb=None, external_cancel=self.cancel)
                    if w == "canceled":
                        return {"success": False, "localized": True, "nav_ready": False, "message": "已取消。"}
                    nav_ready = reloc.is_nav_ready()
                return {
                    "success": True,
                    "localized": True,
                    "nav_ready": nav_ready,
                    "stage": "already_localized",
                    "message": "当前已经完成定位，可以直接告诉我目的地。",
                }
            # Mode A authorization gate: require operator to click 「开启导航」 before autonomous motion.
            if not nav_enabled:
                return {
                    "success": False,
                    "localized": reloc.is_localized(),
                    "error": "当前尚未开启导航，请先在网页点击「开启导航」按钮授权自主运动，然后再让我自动找位置。",
                }
            if force_reset and app.field is not None:
                robot = getattr(app.field, "robot", None)
                if robot is not None and getattr(robot, "active_task_id", ""):
                    return {
                        "success": False,
                        "localized": True,
                        "error": "当前有正在执行的导航任务，请先停止或暂停导航后再清除定位。",
                    }
            return reloc.run(
                force_reset=force_reset,
                wait_nav_ready=True,
                progress_cb=None,
                announce=False,
                external_cancel=self.cancel,
            )

        if name == "set_navigation_speed":
            if not app.field:
                return {"success": False, "error": "当前工作台未连接导航控制模块。"}
            try:
                return app.field.adjust_speed(
                    action=args.get("action", "set"),
                    target_m_s=args.get("target_m_s"),
                    gear=args.get("gear"),
                )
            except (ValueError, RuntimeError) as exc:
                return {"success": False, "error": str(exc)}

        if name == "get_navigation_status":
            if not app.field or not app.field.snapshot().get("stack_ready"):
                return {"found": False}
            return self._ros_backend().call(name, args)

        if name == "preview_route":
            if not app.field:
                return {"error": "当前工作台未连接导航服务。"}
            reloc = getattr(app, "relocalizer", None)
            f_snap = app.field.snapshot()
            localized_now = _is_btc_localized(app)
            # Fast path: already localized and Nav2 ready -> zero impact on existing navigation!
            if localized_now and f_snap.get("stack_ready"):
                return self._ros_backend().call(name, args)
            # BTC already locked, only waiting a brief moment for Nav2 lifecycle activation.
            if localized_now:
                if reloc is not None:
                    w = reloc.wait_nav_ready(12.0, progress_cb=None, external_cancel=self.cancel)
                    if w == "canceled":
                        return {"error": "本次指令已取消。"}
                if not app.field.snapshot().get("stack_ready"):
                    return {"error": "BTC 定位已锁定，但 Nav2 导航栈尚未激活，请稍候重试。"}
                return self._preview_route_with_retry(args)
            # Cold start (not localized): pure distance/info queries must NOT move the robot.
            go_intent = is_explicit_go_intent(self.raw_text) or (
                self.inherited_go and bool(self.raw_text.strip()) and not _PURE_QUERY_RE.search(self.raw_text)
            )
            if not go_intent:
                return {
                    "error": "当前尚未完成定位，暂时无法计算到该地点的路线和距离；如需让我自己找位置，请点击「开启导航」后说“找到自己位置”或直接说“去某地”。"
                }
            # Explicit go intent on cold start: Mode A requires 「开启导航」 authorization first.
            if not nav_enabled:
                return {
                    "error": "当前尚未开启导航，请先在网页点击「开启导航」按钮，之后直接说去目的地我会自动先找位置再出发。"
                }
            if reloc is None:
                return {"error": "当前尚未完成定位，请移动机器狗完成 BTC 自动双锁定位。"}
            res = reloc.run(
                force_reset=False,
                wait_nav_ready=True,
                progress_cb=None,
                announce=False,
                external_cancel=self.cancel,
            )
            if not res.get("success"):
                return {"error": res.get("error") or res.get("message") or "自动重定位未完成，暂无法规划路线。"}
            if not res.get("nav_ready"):
                return {"error": "定位已锁定，但 Nav2 导航栈尚未激活，请稍后再试。"}
            return self._preview_route_with_retry(args)

        if name not in MOTION_TOOLS:
            if not app.field:
                return {"error": "当前工作台未连接导航服务。"}
            return self._ros_backend().call(name, args)

        # Motion tools (start / resume / pause / cancel)
        if not app.field:
            return {"error": "当前工作台未连接实机导航控制。"}
        if name in ("start_navigation", "resume_navigation"):
            if not nav_enabled:
                return {
                    "accepted": False,
                    "success": False,
                    "reject_reason": "当前尚未开启导航，请先在网页点击「开启导航」按钮。",
                    "error": "当前尚未开启导航，请先在网页点击「开启导航」按钮。",
                }
            if not app.bridge.snapshot().get("current_pose"):
                return {"accepted": False, "error": "地图定位尚未对齐，请移动机器狗完成 BTC 自动双锁定位。"}
            f_snap = app.field.snapshot()
            if not f_snap.get("stack_ready"):
                return {"accepted": False, "error": "Nav2 导航栈尚未激活，请等待定位稳定后重试。"}

        ros = self._ros_backend()
        from dog_nav_interfaces.srv import AgentMotion
        from dog_nav_agent.backend_ros import _wait
        if not ros.motion.wait_for_service(timeout_sec=2):
            return {"error": "导航执行器接口未连接。"}

        field = app.field
        with app.control:
            state = self.state()
            if state["phase"] != "ready":
                return {"error": "地图会话已变化。"}
            if name in ("start_navigation", "resume_navigation") and not state.get("nav_enabled"):
                return {"error": "导航已停止。"}
            with field.lock:
                if name in ("start_navigation", "resume_navigation"):
                    if field.revoked or field.pause_inflight or self.order <= field.pause_order:
                        return {"error": "暂停或停止指令已优先处理，此前的指令已作废。"}
                op = "start_occupied_recovery" if name == "start_navigation" and args.get("preserve_current_task") else name
                req = AgentMotion.Request(
                    operation=op, submitted_ns=self.stamp,
                    target=str(args.get("place_id") or args.get("task_id") or ""),
                )
                future = ros.motion.call_async(req)

        result = _wait(future, ros.timeout_s)
        if result is None:
            return {"error": "控制接口响应超时，执行结果待查询。"}
        if name == "start_navigation":
            return {"accepted": result.success, "task_id": result.task_id, "reject_reason": result.message}
        if name == "cancel_navigation":
            return {"canceled": result.success, "final_state": result.message}
        return {"success": result.success, "message": result.message}

    def _preview_route_with_retry(self, args):
        result = self._ros_backend().call("preview_route", args)
        if isinstance(result, dict) and result.get("error") in _TRANSIENT_PREVIEW_ERRORS:
            self.current()
            sleep(0.6)
            self.current()
            result = self._ros_backend().call("preview_route", args)
        return result


class WebAgent:
    def __init__(self, app):
        self.app = app
        self.chats = {}
        self.ros = None
        self._order_lock = Lock()
        self._issued = 0

    def issue_order(self):
        with self._order_lock:
            self._issued = max(self._issued + 1, time_ns() // 1000)
            return self._issued

    def interrupt(self, client, order):
        with self.app.control:
            chat = self.conversation(client)
            chat.interrupted_through = max(chat.interrupted_through, order)
            for issued, event in chat.active.items():
                if issued <= order:
                    event.set()

    def cancel_all_active_locked(self):
        for chat in self.chats.values():
            for event in chat.active.values():
                event.set()

    def conversation(self, client):
        key = client or "default"
        if key not in self.chats:
            idle = sorted((c.last_used, k) for k, c in self.chats.items() if not c.active)
            if len(self.chats) >= 64:
                if not idle:
                    raise RuntimeError("工作台对话繁忙。")
                del self.chats[idle[0][1]]
            self.chats[key] = Conversation()
        return self.chats[key]

    @contextmanager
    def request(self, client, data):
        cancel = Event()
        priority = urgent_pause(data["text"])
        with self.app.control:
            chat = self.conversation(client)
            if data["order"] <= max(chat.last_order, chat.interrupted_through):
                raise RuntimeError("指令已过期或已处理。")
            inherited_go = False
            if not priority:
                inherited_go = chat.pending_go_intent
                chat.pending_go_intent = False
            turn = Turn(self, client, data, cancel, chat=chat, inherited_go=inherited_go)
            chat.last_order = turn.order
            if priority or data.get("replace_active") is True:
                for event in chat.active.values():
                    event.set()
            chat.active[turn.order] = cancel
            chat.last_used = monotonic()
        try:
            yield chat, turn, priority
        finally:
            with self.app.control:
                chat.active.pop(turn.order, None)

    def reply(self, chat, turn, priority, data, progress, on_first_tool=None):
        app, text = self.app, data["text"]
        turn.progress = progress
        if priority:
            reloc = getattr(app, "relocalizer", None)
            reloc_stopped = False
            if reloc is not None and reloc.is_active():
                reloc.cancel("收到紧急停止指令，已停止自动重定位并解除底盘控制。")
                reloc_stopped = True
            with app.control:
                s = turn.state()
                active = bool(app.field and s.get("phase") == "ready" and s.get("nav_enabled"))
                if active:
                    epoch = app.field.configuration_epoch()
                    seq = app.field.begin_priority_pause(text, data.get("source", "text"), turn.order)
            if active:
                msg = app.field.priority_pause(seq, epoch=epoch)["message"]
                return "已紧急停止自动重定位并解除底盘控制。" if reloc_stopped else msg
            if reloc_stopped:
                return "已紧急停止自动重定位并解除底盘控制。"
            return "当前没有正在执行的导航任务。"

        with chat.lock:
            turn.current()
            model = app.model.snapshot()
            if model["phase"] == "idle":
                raise RuntimeError("模型未加载，请先点击「加载模型（语音 + Qwen）」按钮。")
            while True:
                turn.current()
                model = app.model.snapshot()
                if model["phase"] == "ready":
                    break
                if model["phase"] not in ("checking", "loading"):
                    raise RuntimeError(model["message"])
                turn.cancel.wait(0.15)

            from dog_nav_agent.agent import AgentCore
            from dog_nav_agent.llm import LLM, LLMError
            if chat.core is None:
                chat.core = AgentCore(turn, LLM(), {"max_tool_calls_per_turn": 8, "prefer_model_reply": True})
            elif chat.context != turn.session and turn.session[0] is not None:
                chat.core.reset_map_context()
            chat.context = turn.session
            chat.core.backend = turn

            with app.control:
                events = []
                if app.field and turn.session[0] and app.field.session == turn.session[0]:
                    with app.field.lock:
                        events = [e for e in app.field.events if e["seq"] > chat.event_seq and e.get("navigation_event")]
            for event in events:
                context = event["navigation_event"]
                detail = context["detail"]
                chat.core.handle_event(
                    context["type"], detail,
                    {"state": detail.get("state", context["type"]), "progress_text": event["text"]},
                )
                chat.event_seq = event["seq"]

            def forward(prefix):
                turn.current()
                try:
                    progress(prefix)
                except (BrokenPipeError, ConnectionResetError) as error:
                    turn.cancel.set()
                    raise Replaced("对话连接已关闭。") from error

            options = {"on_first_tool": on_first_tool} if on_first_tool else {}
            out = chat.core.user_turn(text, on_progress=forward, **options)
            with app.control:
                if app.field and turn.session[0] and app.field.session == turn.session[0]:
                    app.field.record_web_reply(text, data.get("source", "text"), turn.order, turn.stamp, out)
            turn.current()
            if out["llm_error"]:
                raise LLMError(out["llm_error"])
            return out["reply"]
