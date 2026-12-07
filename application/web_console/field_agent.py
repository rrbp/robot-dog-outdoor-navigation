"""ROS client for the unified Nav2 stack, executive, and base bridge."""

import json
import urllib.request
import uuid
from math import hypot, isfinite
from pathlib import Path as FilePath

from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import yaml
import threading
import time
from collections import deque
from contextlib import contextmanager, nullcontext

from dog_nav_interfaces.msg import BaseState, NavEvent
from dog_nav_interfaces.srv import AgentMotion, CancelNavigation, GetNavStatus, GetRobotState
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Path
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


FIELD_PATH_TOPIC = "/plan_smoothed"
LIFECYCLE = (
    "planner_server", "controller_server", "smoother_server",
    "behavior_server", "bt_navigator", "velocity_smoother",
)


class FieldAgent:
    def __init__(self, bridge):
        self.bridge = bridge
        self.node = node = bridge.node
        profile = FilePath(get_package_share_directory("outdoor_navigation")) / "config/lite3_field.yaml"
        limits = yaml.safe_load(profile.read_text())
        self.speed_max = float(limits["max_vx"])
        self.gear_max_vx = float(limits.get("max_gear_vx", 1.5))
        self.speed_gear = str(limits.get("speed_gear", "medium"))
        self.speed_vy, self.speed_wz = float(limits["max_vy"]), float(limits["max_wz"])
        self.speed_limit = None
        self.control_mode, self.control_mode_at = {}, 0.0
        self.mode_request = None
        self.lock = threading.Lock()
        self.configuration_lock = threading.Lock()
        self.arm_lock = threading.Lock()
        self.session_epoch = 0
        self.events = deque(maxlen=100)
        self.responses = deque(maxlen=100)
        self.pending_request_id = None
        self.pause_inflight = 0
        self.pause_order = 0
        self.reply_progress = None
        self.pending_user_seq = None
        self.seq = 0
        self.poll = {}
        self.session = self.frame = None
        self.start_ns = 0
        self.base = self.robot = self.path = self.pending = None
        self.task_progress = ""
        self.poll_at = self.poll_started = 0.0
        self.task_since_ns = 0
        self.inactive = LIFECYCLE
        self.authorized = self.saw_armed = False
        self.revoked = True
        self.publisher = node.create_publisher(String, "/agent/user_text", 10)
        self.web_trace = node.create_publisher(String, "/agent/tool_trace", 50)
        self.web_reply = node.create_publisher(String, "/agent/reply", 10)
        self.voice_publisher = node.create_publisher(String, "/agent/voice_text", 10)
        self.motion_client = node.create_client(AgentMotion, "/nav_executive/agent_motion")
        node.create_subscription(NavEvent, "/nav_executive/events", self._nav_event, 50)
        self.arm_client = node.create_client(Trigger, "/lite3_base_bridge/arm")
        self.disarm_client = node.create_client(Trigger, "/lite3_base_bridge/disarm")
        self.pause_client = node.create_client(Trigger, "/nav_executive/pause_navigation")
        self.resume_client = node.create_client(Trigger, "/nav_executive/resume_navigation")
        self.cancel_client = node.create_client(CancelNavigation, "/nav_executive/cancel_navigation")
        self.mode_client = node.create_client(SetBool, "/lite3_base_bridge/set_high_speed_mode")
        self.smoother_speed_set = node.create_client(SetParametersAtomically, "/velocity_smoother/set_parameters_atomically")
        self.bridge_speed_set = node.create_client(SetParametersAtomically, "/lite3_base_bridge/set_parameters_atomically")
        self.speed_get = node.create_client(GetParameters, "/controller_server/get_parameters")
        self.speed_set = node.create_client(SetParametersAtomically, "/controller_server/set_parameters_atomically")
        self.robot_client = node.create_client(GetRobotState, "/nav_executive/get_robot_state")
        self.status_client = node.create_client(GetNavStatus, "/nav_executive/get_nav_status")
        self.lifecycle = {name: node.create_client(GetState, f"/{name}/get_state") for name in LIFECYCLE}
        node.create_subscription(String, "/dog/control_mode", self._control_mode, 10)
        node.create_subscription(BaseState, "/dog/base_state", self._base, 10)
        node.create_subscription(String, "/agent/tool_trace", self._trace, 50)
        node.create_subscription(String, "/agent/reply_progress", self._progress, 10)
        node.create_subscription(Path, FIELD_PATH_TOPIC, self._plan, 10)
        node.create_timer(0.25, self._poll)

    def set_session(self, session_id, frame=None):
        with self.lock:
            if (session_id, frame) == (self.session, self.frame):
                return
            self.session, self.frame = session_id, frame
            self.session_epoch += 1
            self.pause_order = self.pause_inflight = 0
            self.speed_limit = None
            self.control_mode, self.control_mode_at = {}, 0.0
            mode_request, self.mode_request = self.mode_request, None
            self.start_ns = self.node.get_clock().now().nanoseconds
            self.base = self.robot = self.path = self.pending = None
            self.task_progress = ""
            self.poll_at = self.task_since_ns = 0
            self.inactive = LIFECYCLE
            self.authorized = self.saw_armed = False
            self.revoked = True
            self.events.clear()
            self.responses.clear()
            self.pending_user_seq = None
            for future in self.poll.values():
                future.cancel()
            self.poll.clear()
        if mode_request is not None and not mode_request.done():
            mode_request.cancel()

    def enable(self):
        """Enable motion dispatch on the already-running unified Nav2 stack without resetting telemetry."""
        with self.lock:
            if not self.session:
                raise RuntimeError("尚未加载地图会话。")
            self.session_epoch += 1
            self.revoked = False
            self.pause_order = 0
            self.pause_inflight = 0
            self.authorized = self.saw_armed = False
            self._event("system", "已开启导航授权。")

    def _event(self, kind, text, **metadata):
        self.seq += 1
        self.events.append({"seq": self.seq, "kind": kind, "text": text, **metadata})

    def record_web_reply(self, text, source, order, submitted_ns, out):
        stamp = self.node.get_clock().now().to_msg()
        trace = {
            **out, "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}, "kind": "user",
            "source": source, "user_text": text, "order": order, "submitted_ns": submitted_ns,
        }
        self.web_trace.publish(String(data=json.dumps(trace, ensure_ascii=False)))
        self.web_reply.publish(String(data=out["reply"]))
        with self.lock:
            self._event("user", text, source=source)
            self._event("agent", out["reply"])
            self.responses.append({"user_seq": order, "text": out["reply"], "llm_error": out.get("llm_error")})

    def _nav_event(self, msg):
        detail = json.loads(msg.detail_json or "{}")
        kind = msg.type
        announce_text = None
        if kind == "task_finished":
            state = detail.get("state", "")
            names = {
                "SUCCEEDED": "已到达目标", "ARRIVED": "已到达目标", "FAILED": "执行失败",
                "CANCELED": "已取消", "ABORTED": "执行中止",
            }
            text = "导航任务" + names.get(state, "结束（" + state + "）")
            if state in ("SUCCEEDED", "ARRIVED"):
                place = str(detail.get("place_id") or "").strip()
                announce_text = f"已到达{place}" if place else "已到达目标地点"
        elif kind == "task_paused":
            text = "导航任务已暂停"
        elif kind == "task_resumed":
            text = "导航任务已恢复"
        elif kind == "recovery":
            text = "导航正在尝试脱困或重新规划"
        elif kind == "localization_changed" and detail.get("to") in ("DEGRADED", "LOST"):
            text = "定位状态：" + detail["to"]
        else:
            return
        reason = detail.get("failure_reason") or detail.get("reason")
        if reason:
            text += "，原因：" + str(reason)
        with self.lock:
            if not self.session or msg.t.sec * 10**9 + msg.t.nanosec < self.start_ns:
                return
            context = {"type": kind, "detail": detail, "source": msg.source}
            self._event("system", text, navigation_event=context)
            trace = {
                "kind": "event", "stamp": {"sec": msg.t.sec, "nanosec": msg.t.nanosec},
                "event_context": context, "reply": text, "web_event": True,
            }
            self.web_trace.publish(String(data=json.dumps(trace, ensure_ascii=False)))
            self.web_reply.publish(String(data=text))
        if announce_text:
            self._announce_voice(announce_text)

    @staticmethod
    def _announce_voice(text):
        def _send():
            try:
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                body = json.dumps({"text": text}, ensure_ascii=False).encode("utf-8")
                req = urllib.request.Request(
                    "http://127.0.0.1:8781/announce",
                    data=body,
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with opener.open(req, timeout=2.0) as resp:
                    resp.read()
            except Exception:
                pass
        threading.Thread(target=_send, name="voice_announce", daemon=True).start()

    def _control_mode(self, msg):
        with self.lock:
            self.control_mode = json.loads(msg.data)
            self.control_mode_at = time.monotonic()

    def _base(self, msg):
        with self.lock:
            if not self.session:
                return
            self.base = msg
            if self.authorized:
                self.saw_armed |= msg.armed
                if not msg.armed and self.saw_armed:
                    self.authorized = False
                    self._event("system", "底盘已解除控制授权。" + (f" {msg.fault}" if msg.fault else ""))

    def _progress(self, msg):
        frame = json.loads(msg.data)
        with self.lock:
            if self.pending and self.pending_request_id and not self.revoked and frame.get("request_id") == self.pending_request_id:
                self.reply_progress = {"user_seq": self.pending_user_seq, "text": frame["text"]}

    def _trace(self, msg):
        with self.lock:
            if not self.session or self.revoked:
                return
            trace = json.loads(msg.data)
            if trace.get("web_event"):
                return
            if trace.get("kind") == "event":
                if trace.get("reply"):
                    self._event("agent", trace["reply"])
                return
            if not self.pending or trace.get("request_id") != self.pending_request_id:
                return
            stamp = trace["stamp"]
            stamp_ns = stamp["sec"] * 1_000_000_000 + stamp["nanosec"]
            text, sent_ns = self.pending
            if trace["kind"] == "user" and trace["user_text"] == text and stamp_ns >= sent_ns:
                self._event("agent", trace.get("reply", ""))
                self.responses.append({
                    "user_seq": self.pending_user_seq,
                    "text": trace.get("reply", ""),
                    "llm_error": trace.get("llm_error"),
                })
                self.pending = self.pending_user_seq = self.reply_progress = None

    def _poll(self):
        """Poll Nav2 lifecycle, controller speed, and executive state continuously while a map is loaded."""
        now = time.monotonic()
        with self.lock:
            if not self.session:
                return
            if self.poll:
                if now - self.poll_started < 1.0 and not all(f.done() for f in self.poll.values()):
                    return
                inactive = []
                for name in LIFECYCLE:
                    future = self.poll.get(name)
                    if not (future and future.done() and not future.cancelled() and not future.exception()
                            and future.result().current_state.id == State.PRIMARY_STATE_ACTIVE):
                        inactive.append(name)
                speed_future = self.poll.get("speed")
                if "controller_server" in inactive or speed_future is not None:
                    self.speed_limit = None
                if ("controller_server" not in inactive and speed_future and speed_future.done()
                        and not speed_future.cancelled() and not speed_future.exception()):
                    values = speed_future.result().values
                    if values and values[0].type == Parameter.Type.DOUBLE.value:
                        self.speed_limit = values[0].double_value
                future = self.poll.get("robot")
                robot = (future.result() if future and future.done()
                         and not future.cancelled() and not future.exception() else None)
                if (robot.active_task_id if robot else "") != (self.robot.active_task_id if self.robot else ""):
                    self.path = None
                    self.task_since_ns = self.node.get_clock().now().nanoseconds
                status_future = self.poll.get("task_status")
                self.task_progress = ""
                if (robot and robot.active_task_id and status_future and status_future.done()
                        and not status_future.cancelled() and not status_future.exception()):
                    result = status_future.result()
                    if (result.found and result.status.task_id == robot.active_task_id
                            and result.status.state in ("ACTIVE", "PAUSED")):
                        self.task_progress = result.status.progress_text
                self.robot, self.inactive, self.poll_at = robot, inactive, now
                for future in self.poll.values():
                    if not future.done():
                        future.cancel()
                self.poll.clear()
            if now - self.poll_started < 1.0:
                return
            self.poll_started = now
            for name, client in self.lifecycle.items():
                if client.service_is_ready():
                    self.poll[name] = client.call_async(GetState.Request())
            if self.speed_get.service_is_ready():
                self.poll["speed"] = self.speed_get.call_async(GetParameters.Request(names=["FollowPath.vx_max"]))
            if self.robot_client.service_is_ready():
                self.poll["robot"] = self.robot_client.call_async(GetRobotState.Request())
            if self.robot and self.robot.active_task_id and self.status_client.service_is_ready():
                self.poll["task_status"] = self.status_client.call_async(
                    GetNavStatus.Request(task_id=self.robot.active_task_id)
                )

    def _plan(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self.lock:
            if (not self.session or self.revoked or not self.robot or not self.robot.active_task_id
                    or msg.header.frame_id != self.frame or stamp <= max(self.start_ns, self.task_since_ns)):
                return
            publishers = self.node.get_publishers_info_by_topic(FIELD_PATH_TOPIC)
            if [(endpoint.node_namespace, endpoint.node_name) for endpoint in publishers] != [("/", "smoother_server")]:
                return
            self.path = [[pose.pose.position.x, pose.pose.position.y] for pose in msg.poses]

    def _readiness(self, *, require_enabled=True):
        if not self.session:
            return "尚未加载地图。"
        if require_enabled and self.revoked:
            return "导航未开启（待命状态，点击「开启导航」授权）。"
        if self.inactive or not self.robot:
            return "Nav2 导航栈等待定位激活中…"
        report = self.bridge.snapshot()
        if not report["current_pose"] or self.robot.localization_state != "OK" or not self.robot.has_pose:
            return "等待当前地图的有效定位。"
        if not self.base or not self.base.connected or not self.base.ready:
            return "底盘未连接或未站立就绪。"
        if (not self.motion_client.service_is_ready() or not self.arm_client.service_is_ready()
                or not self.disarm_client.service_is_ready() or not self.cancel_client.service_is_ready()):
            return "导航执行器或底盘控制接口尚未连接。"
        return ""

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            message = self._readiness(require_enabled=True)
            stack_ready = not self.inactive and self.robot is not None
            base_connected = bool(self.base and self.base.connected)
            base_ready = bool(self.base and self.base.connected and self.base.ready)
            armed = bool(self.base and self.base.armed)
            mode = self.control_mode if now - self.control_mode_at <= 1.5 else {}
            path = (self.path if not self.revoked and now - self.poll_at <= 2.5
                    and self.robot and self.robot.active_task_id else None)
            return {
                "ready": not message,
                "stack_ready": stack_ready,
                "inactive_nodes": list(self.inactive),
                "base_connected": base_connected,
                "base_ready": base_ready,
                "armed": armed,
                "events": list(self.events),
                "pending": self.pending is not None,
                "responses": list(self.responses),
                "path": path or [],
                "reply_progress": self.reply_progress if self.pending else None,
                "path_source": FIELD_PATH_TOPIC,
                "speed": {
                    "forward_m_s": self.speed_limit,
                    "max_m_s": mode.get("max_forward_m_s", self.gear_max_vx),
                    "min_m_s": 0.2,
                    "gear": mode.get("speed_gear", self.speed_gear),
                    "gear_label": mode.get("speed_gear_label", self._gear_label(self.speed_gear)),
                    "gait_state": mode.get("gait_state"),
                },
                "control_mode": mode,
                "message": message or self.task_progress or (
                    "Agent 正在处理。" if self.pending else
                    "导航已就绪且已授权。" if armed else "导航已开启，发送指令将自动接入底盘。"
                ),
            }

    def configuration_epoch(self):
        with self.lock:
            if not self.session:
                raise RuntimeError("尚未加载地图会话。")
            return self.session_epoch

    def _ensure_configuration(self, epoch, *, allow_standby=False):
        if not self.session or epoch != self.session_epoch:
            raise RuntimeError("地图会话已变化，操作已作废。")
        if not allow_standby and self.revoked:
            raise RuntimeError("导航尚未开启或已停止。")

    @contextmanager
    def _configuration_slot(self):
        if not self.configuration_lock.acquire(blocking=False):
            raise RuntimeError("已有速度、模式或授权操作正在进行。")
        try:
            yield
        finally:
            self.configuration_lock.release()

    def _call(self, client, request, timeout, *, epoch=None, allow_standby=False):
        try:
            if not client.wait_for_service(timeout_sec=0.3):
                return None, "服务未连接。"
            mode_call = client is self.mode_client
            with self.lock if epoch is not None else nullcontext():
                if epoch is not None:
                    self._ensure_configuration(epoch, allow_standby=allow_standby)
                future = client.call_async(request)
                if mode_call:
                    self.mode_request = future
            if mode_call:
                future.add_done_callback(lambda result: self._finish_mode_request(result, epoch))
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(timeout):
                if not mode_call:
                    future.cancel()
                return None, "服务响应超时，未确认执行结果。"
            if future.cancelled():
                return None, "服务请求未完成。"
            return future.result(), ""
        except Exception as error:
            return None, str(error)

    def _finish_mode_request(self, future, epoch):
        with self.lock:
            if self.session_epoch != epoch:
                return
            self.mode_request = None
            if future.cancelled() or future.exception() or not future.result().success:
                return
            self.control_mode_at = 0.0
            if self.revoked:
                self.disarm_client.call_async(Trigger.Request())

    def _controller_speed(self, epoch, *, allow_standby=True):
        response, error = self._call(
            self.speed_get,
            GetParameters.Request(names=[
                "FollowPath.vx_max", "FollowPath.vy_max", "FollowPath.wz_max",
                "FollowPath.time_steps", "FollowPath.model_dt",
            ]),
            2, epoch=epoch, allow_standby=allow_standby,
        )
        if not response or len(response.values) != 5:
            raise RuntimeError(error or "控制器速度参数未就绪。")
        old, vy, wz, steps, dt = response.values
        return old.double_value, vy.double_value, wz.double_value, steps.integer_value * dt.double_value

    def _parameters(self, client, parameters, epoch, *, allow_standby=True):
        request = SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in parameters.items()
        ])
        response, error = self._call(client, request, 2, epoch=epoch, allow_standby=allow_standby)
        if not response or not response.result.successful:
            raise RuntimeError(error or response.result.reason or "参数修改未确认。")

    @staticmethod
    def _gear_for_speed(value):
        if value <= 0.6 + 1e-9:
            return "low", 0.6
        if value <= 1.0 + 1e-9:
            return "medium", 1.0
        return "high", 1.5

    @staticmethod
    def _gear_label(gear):
        return {"low": "低速档", "medium": "中速档", "high": "高速档"}.get(gear, "中速档")

    def adjust_speed(self, *, action="set", target_m_s=None, gear=None, epoch=None):
        ladder = (0.2, 0.4, 0.6, 1.0, 1.3, 1.5)
        gear_defaults = {"low": 0.5, "medium": 1.0, "high": 1.3}
        with self.lock:
            mode = self.control_mode if time.monotonic() - self.control_mode_at <= 1.5 else {}
            ceiling = float(mode.get("max_forward_m_s", self.gear_max_vx))
            cur = self.speed_limit
            if epoch is None:
                epoch = self.session_epoch
        if cur is None:
            cur, _, _, _ = self._controller_speed(epoch, allow_standby=True)
        at_limit = False
        if action == "faster":
            nxt = next((v for v in ladder if v >= cur + 0.15 and v <= ceiling + 1e-9), None)
            if nxt is None:
                target = ceiling
                at_limit = abs(cur - ceiling) < 0.05
            else:
                target = nxt
        elif action == "slower":
            prv = next((v for v in reversed(ladder) if v <= cur - 0.15), None)
            if prv is None:
                target = 0.2
                at_limit = abs(cur - 0.2) < 0.05
            else:
                target = prv
        elif target_m_s is not None:
            target = round(max(0.2, min(ceiling, float(target_m_s))), 2)
        elif gear in gear_defaults:
            target = min(ceiling, gear_defaults[gear])
        else:
            raise ValueError("请指定调快、调慢、具体速度数值或低/中/高速挡位。")
        prev_gear = self._gear_for_speed(cur)[0]
        result = self.set_speed(target, epoch=epoch)
        result["previous_m_s"] = round(cur, 2)
        result["gear_changed"] = result["gear"] != prev_gear
        result["at_limit"] = at_limit
        return result

    def set_speed(self, value, *, epoch=None):
        value = round(float(value), 2)
        with self._configuration_slot():
            with self.lock:
                mode = self.control_mode if time.monotonic() - self.control_mode_at <= 1.5 else {}
                ceiling = float(mode.get("max_forward_m_s", self.gear_max_vx))
                if not isfinite(value) or not 0.2 <= value <= ceiling:
                    raise ValueError(f"当前模式前进速度上限应为 0.2～{ceiling:g} m/s")
                if epoch is None:
                    epoch = self.session_epoch
                self._ensure_configuration(epoch, allow_standby=True)
                if "controller_server" in self.inactive:
                    raise RuntimeError("请等待定位对齐、Nav2 控制器就绪后再调整速度。")
            old, vy, wz, horizon = self._controller_speed(epoch, allow_standby=True)
            prune = max(1.7, horizon * hypot(value, vy))
            gear, gear_cap = self._gear_for_speed(value)
            gear_label = self._gear_label(gear)
            bridge_params = {"max_vx": ceiling if mode.get("phase") == "fast" else gear_cap}
            if mode.get("phase", "normal") == "normal":
                bridge_params["speed_gear"] = gear
            bridge = (self.bridge_speed_set, bridge_params)
            controller = (self.speed_set, {
                "FollowPath.vx_max": value,
                "FollowPath.prune_distance": prune,
            })
            smoother = (self.smoother_speed_set, {"max_velocity": [value, vy, wz]})
            with self.lock:
                self._ensure_configuration(epoch, allow_standby=True)
                future = self.poll.pop("speed", None)
                if future:
                    future.cancel()
                self.speed_limit = None
            order = (bridge, smoother, controller) if value > old else (controller, smoother, bridge)
            for client, parameters in order:
                if client is self.bridge_speed_set and not client.service_is_ready():
                    continue
                self._parameters(client, parameters, epoch, allow_standby=True)
            with self.lock:
                self._ensure_configuration(epoch, allow_standby=True)
                self.speed_limit = value
                self.speed_gear = gear
                message = f"前进速度上限已设为 {value:g} m/s（{gear_label}）。"
                self._event("system", message)
                return {"success": True, "forward_m_s": value, "gear": gear, "gear_label": gear_label, "message": message}

    def set_high_speed_mode(self, enabled, *, epoch=None):
        if not isinstance(enabled, bool):
            raise ValueError("请选择普通或高速模式。")
        if epoch is None:
            epoch = self.configuration_epoch()
        with self._configuration_slot():
            with self.lock:
                self._ensure_configuration(epoch, allow_standby=True)
                if not self.robot:
                    raise RuntimeError("导航栈尚未就绪。")
                if self.robot.active_task_id or self.pending:
                    raise RuntimeError("请先结束导航任务，再切换底层模式。")
                mode = self.control_mode if time.monotonic() - self.control_mode_at <= 1.5 else {}
                if not mode.get("phase"):
                    raise RuntimeError("等待底盘模式反馈。")
                if enabled and mode.get("firmware") != "2.0.158":
                    raise RuntimeError("本机高速模式尚未启用验证。")
                self.authorized = self.saw_armed = False
            disarm, error = self._call(self.disarm_client, Trigger.Request(), 2, epoch=epoch, allow_standby=True)
            if not disarm or not disarm.success:
                raise RuntimeError(error or disarm.message)
            response, error = self._call(self.mode_client, SetBool.Request(data=enabled), 2, epoch=epoch, allow_standby=True)
            if not response or not response.success:
                raise RuntimeError(error or response.message)
            return {"success": True, "message": "模式切换请求已接受。"}

    def arm(self):
        with self._configuration_slot(), self.arm_lock:
            with self.lock:
                reason = self._readiness(require_enabled=True)
                if reason:
                    raise RuntimeError(reason)
                if self.robot.active_task_id or self.pending:
                    raise RuntimeError("存在未完成的任务，无需重复授权。")
                self.authorized = self.saw_armed = False
                epoch = self.session_epoch
            response, error = self._call(self.arm_client, Trigger.Request(), 2, epoch=epoch)
            with self.lock:
                self._ensure_configuration(epoch)
                self.authorized = bool(response and response.success)
                if self.authorized:
                    self._event("system", "底盘授权成功。")
                    return {"success": True, "message": response.message}
            self._call(self.disarm_client, Trigger.Request(), 2)
            raise RuntimeError(error or (response.message if response else "授权失败"))

    def begin_priority_pause(self, text, source, order):
        with self.lock:
            self._ensure_configuration(self.session_epoch, allow_standby=True)
            if order and order <= self.pause_order:
                raise RuntimeError("重复或过期的暂停指令。")
            self.pause_order = max(self.pause_order, order)
            self.pause_inflight += 1
            if self.pending:
                self.responses.append({"user_seq": self.pending_user_seq, "text": "本轮已被暂停或接管指令打断。"})
                self.pending = self.pending_request_id = self.pending_user_seq = self.reply_progress = None
            self._event("user", text, source=source)
            return self.seq

    def priority_pause(self, user_seq, *, epoch):
        try:
            result = self.pause(epoch=epoch)
            with self.lock:
                if self.session_epoch == epoch:
                    self._event("agent", result["message"])
                    self.responses.append({"user_seq": user_seq, "text": result["message"]})
            return {**result, "user_seq": user_seq}
        finally:
            with self.lock:
                if self.session_epoch == epoch:
                    self.pause_inflight -= 1

    def pause(self, value=None, *, epoch=None):
        with self.lock:
            epoch = self.session_epoch if epoch is None else epoch
            self.authorized = self.saw_armed = False
        response, error = self._call(self.pause_client, Trigger.Request(), 4, epoch=epoch, allow_standby=True)
        return {"success": bool(response and response.success), "message": response.message if response else error}

    def resume(self, value=None, *, epoch=None):
        with self._configuration_slot():
            with self.lock:
                epoch = self.session_epoch if epoch is None else epoch
                self._ensure_configuration(epoch)
            response, error = self._call(self.resume_client, Trigger.Request(), 8, epoch=epoch)
            with self.lock:
                stale = self.revoked or self.session_epoch != epoch
                self.authorized = bool(response and response.success and not stale)
                success = self.authorized
            if stale or response is None:
                self._call(self.pause_client, Trigger.Request(), 4)
            return {"success": success, "message": "恢复已被停止操作撤销。" if stale else response.message if response else error}

    def revoke(self):
        with self.lock:
            self.revoked = True
            self.authorized = self.saw_armed = False
            self.pending = self.path = None

    def stop(self):
        """Immediately disarm base bridge and cancel/pause any active Nav2 goal without tearing down the session."""
        self.revoke()
        with self.arm_lock:
            disarm_ok = True
            disarm_msg = "底盘桥未运行"
            if self.disarm_client.wait_for_service(timeout_sec=0.4):
                disarm, disarm_error = self._call(self.disarm_client, Trigger.Request(), 2.0)
                disarm_ok = bool(disarm and disarm.success)
                disarm_msg = disarm.message if disarm else disarm_error

            cancel_ok = True
            cancel_msg = "无活动导航任务"
            if self.cancel_client.wait_for_service(timeout_sec=0.4):
                cancel, cancel_error = self._call(self.cancel_client, CancelNavigation.Request(), 5.0)
                cancel_ok = bool(cancel and (cancel.canceled or cancel.final_state in ("", "SUCCEEDED", "FAILED", "CANCELED")))
                cancel_msg = cancel_error or (cancel.final_state if cancel else "取消超时")
            if not cancel_ok and self.pause_client.wait_for_service(timeout_sec=0.3):
                self._call(self.pause_client, Trigger.Request(), 2.0)

            success = disarm_ok and cancel_ok
            message = "已停止导航并解除底盘控制（可遥控接管）。" if success else f"停止未获完整确认（disarm={disarm_msg}, cancel={cancel_msg}），请核实底盘状态。"
            with self.lock:
                self._event("system", message)
            return {
                "success": success,
                "message": message,
                "disarm": {"success": disarm_ok, "message": disarm_msg},
                "cancel": {"success": cancel_ok, "message": cancel_msg},
            }
