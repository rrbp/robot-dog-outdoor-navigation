"""agent_core ROS node: text in, text out, event driven.

Input:  /agent/user_text (std_msgs/String) and, when run in a terminal, typed lines on stdin.
Output: /agent/reply and /agent/tool_trace (std_msgs/String), and stdout.
Events: /nav_executive/events; the LLM is called only for task_finished, recovery and
        localization_changed to DEGRADED/LOST (manual 4.4), with the status record attached by code.
The LLM being down never touches navigation: nav_executive / Nav2 run in other processes.

Run:  ros2 run dog_nav_agent agent_node --ros-args --params-file <agent_params.yaml>
"""
import json
import queue
import sys
import threading
import time

import rclpy
from dog_nav_interfaces.msg import NavEvent
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from dog_nav_agent.agent import AgentCore
from dog_nav_agent.backend_ros import RosBackend
from dog_nav_agent.llm import LLM, LLMError

LLM_EVENTS = {"task_paused", "task_resumed", "task_finished", "recovery"}
LLM_LOC_STATES = {"DEGRADED", "LOST"}


class AgentNode(Node):
    def __init__(self):
        super().__init__("agent_core")
        p = self.declare_parameter
        self.params = {"confirm_distance_m": p("confirm_distance_m", 300.0).value,
                       "max_tool_calls_per_turn": p("max_tool_calls_per_turn", 8).value,
                       "history_token_budget": p("history_token_budget", 4000).value,
                       "history_full_turns_min": p("history_full_turns_min", 2).value,
                       "history_max_turns": p("history_max_turns", 30).value}
        self.base_url = p("llm_base_url", "http://127.0.0.1:8000/v1").value
        self.llm_timeout = p("llm_timeout_s", 20.0).value
        cbg = ReentrantCallbackGroup()
        self.backend = RosBackend(self, cbg)
        self.reply_pub = self.create_publisher(String, "/agent/reply", 10)
        self.trace_pub = self.create_publisher(String, "/agent/tool_trace", 50)
        self.progress_pub = self.create_publisher(String, "/agent/reply_progress", 10)
        self.work = queue.Queue()          # one conversation step at a time, off the executor threads
        self._voice_seq = 0
        self.create_subscription(String, "/agent/user_text", lambda m: self.work.put(("user", (None, m.data, time.monotonic_ns()))), 10,
                                 callback_group=cbg)
        self.create_subscription(String, "/agent/voice_text", self.on_voice, 10, callback_group=cbg)
        self.create_subscription(NavEvent, "/nav_executive/events", self.on_event, 50, callback_group=cbg)
        self.agent = None
        threading.Thread(target=self.worker, daemon=True).start()

    def on_voice(self, message):
        try:
            data = json.loads(message.data)
            if isinstance(data["request_id"], str) and isinstance(data["text"], str):
                submitted = data.get("submitted_ns", time.monotonic_ns())
                if type(submitted) is int and 0 < submitted <= time.monotonic_ns():
                    self._voice_seq += 1
                    self.work.put(("user", (data["request_id"], data["text"], submitted, self._voice_seq)))
        except (KeyError, TypeError, ValueError):
            self.get_logger().warn("Invalid voice request")

    def on_event(self, m):
        detail = json.loads(m.detail_json or "{}")
        if m.type in LLM_EVENTS or (m.type == "localization_changed" and detail.get("to") in LLM_LOC_STATES):
            self.work.put(("event", (m.type, detail)))
        else:
            self.get_logger().info(f"event {m.type} {m.detail_json}")       # other events: log only

    def connect_llm(self):
        """Start-up dependency (manual 3): wait until the LLM server is healthy."""
        while rclpy.ok():
            try:
                llm = LLM(self.base_url, timeout_s=self.llm_timeout)
                if llm.healthy():
                    self.get_logger().info(f"LLM ready: {llm.model}")
                    return llm
            except LLMError as e:
                self.get_logger().warn(f"waiting for LLM at {self.base_url}: {e}")
            time.sleep(3.0)

    def say(self, text):
        self.reply_pub.publish(String(data=text))
        print(f"机器狗：{text}", flush=True)

    def worker(self):
        self.agent = AgentCore(self.backend, self.connect_llm(), self.params)
        own_cancel_at = 0.0
        while rclpy.ok():
            kind, payload = self.work.get()
            request_id = None
            if kind == "user":
                if len(payload) == 4:
                    request_id, payload, self.backend.submitted_ns, voice_seq = payload
                    if voice_seq < self._voice_seq:
                        self.get_logger().info(f"skip superseded queued voice turn seq={voice_seq} < {self._voice_seq}: {payload!r}")
                        continue
                else:
                    request_id, payload, self.backend.submitted_ns = payload
                def progress(text):
                    self.progress_pub.publish(String(data=json.dumps(
                        {"request_id": request_id, "text": text}, ensure_ascii=False)))
                out = self.agent.user_turn(payload, on_progress=progress if request_id else None)
                if any(c["name"] == "cancel_navigation" and (c["result"] or {}).get("canceled") for c in out["calls"]):
                    own_cancel_at = time.time()
                self.get_logger().info(f"user={payload!r} tools={[c['name'] for c in out['calls']]} "
                                       f"llm={out['llm_seconds']:.2f}s/{out['llm_calls']} calls "
                                       f"prompt={out['prompt_tokens']} history={self.agent.last_stats}")
            else:
                etype, detail = payload
                if etype == "task_finished" and detail.get("state") == "CANCELED" and time.time() - own_cancel_at < 30:
                    # the user asked for this cancel and was already answered; don't announce it twice
                    self.get_logger().info(f"event {etype} CANCELED after our own cancel: not announced")
                    continue
                status = self.backend.call("get_navigation_status", {"task_id": detail.get("task_id", "")})
                out = self.agent.handle_event(etype, detail, status)
                self.get_logger().info(f"event={etype} llm={out['llm_seconds']:.2f}s")
            stamp = self.get_clock().now().to_msg()
            trace = {"stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}, "kind": kind,
                     **out}
            if kind == "user":
                trace["user_text"] = payload
                if request_id:
                    trace["request_id"] = request_id
            else:
                trace["event_context"] = {"type": etype, "detail": detail, "status": status}
            self.trace_pub.publish(String(data=json.dumps(trace, ensure_ascii=False)))
            if out["llm_error"]:
                self.get_logger().warn(f"LLM error: {out['llm_error']}")
            if out["reply"]:
                self.say(out["reply"])


def main():
    rclpy.init()
    node = AgentNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        if sys.stdin.isatty():
            print("输入中文指令，回车发送（Ctrl-C 退出）", flush=True)
            for line in sys.stdin:
                if line.strip():
                    node.work.put(("user", (None, line.strip(), time.monotonic_ns())))
        else:
            while rclpy.ok():
                time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        # stop the executor before destroying the node; the other order aborted the process
        # (exit 250) when systemd stopped the service
        ex.shutdown(timeout_sec=3.0)
        spin.join(timeout=3.0)
        node.destroy_node()
        rclpy.try_shutdown()
