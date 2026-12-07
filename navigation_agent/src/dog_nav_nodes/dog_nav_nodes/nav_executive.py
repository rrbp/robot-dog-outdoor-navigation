"""nav_executive: the only node that talks to Nav2 (manual 2.2 decision 3, 4.3, 4.4).

Pre-checks, sends navigate_to_pose, turns Nav2 feedback into the status record and events, manages
road closures (Route Server DynamicEdgesScorer) and map-package switching. No navigation state machine
of its own: routing, tracking and recovery stay in Nav2's behaviour tree.

Frame map, metres, radians. Times in status fields come from the node clock (sim time in simulation).
"""
import collections
import itertools
from collections import deque
import json
import math
import os
import threading
import time

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from dog_nav_interfaces.msg import BaseState, LocalizationStatus, MapUpdateNotice, NavEvent, RoadSegment
from dog_nav_interfaces.srv import (AgentMotion, CancelNavigation, CloseRoad, FindRoad, GetNavStatus, GetRobotState,
                                    PreviewRoute, ReopenRoad, StartNavigation)
from dog_nav_map import map_package
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputeRoute, ComputePathToPose, NavigateToPose
from nav2_msgs.srv import DynamicEdges, SetRouteGraph
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dog_nav_nodes import geometry, roads
from dog_nav_nodes.tasks import TaskRecord

ACTIVE_MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
ROUTE_ERRORS = {400: "UNKNOWN", 401: "TF_ERROR", 402: "NO_VALID_GRAPH", 403: "INDETERMINANT_NODES_ON_GRAPH",
                404: "TIMEOUT", 405: "NO_VALID_ROUTE", 407: "INVALID_EDGE_SCORER_USE"}
STATUS_NAMES = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_CANCELED: "CANCELED",
                GoalStatus.STATUS_ABORTED: "ABORTED"}


def to_time_msg(sec):
    t = Time()
    t.sec = int(sec)
    t.nanosec = int((sec - int(sec)) * 1e9)
    return t


class NavExecutive(Node):
    def __init__(self):
        super().__init__("nav_executive")
        p = self.declare_parameter
        self.navigation_mode = p("navigation_mode", "route").value
        self.map_meta = p("map_meta", "").value
        if self.navigation_mode not in ("route", "grid"):
            raise ValueError("navigation_mode must be route or grid")
        self.map_root = p("map_root", "").value
        self.min_score = p("min_score", 0.6).value
        self.margin = p("ambiguity_margin", 0.1).value
        self.nominal_speed = p("nominal_speed", 0.8).value
        self.loc_timeout = p("loc_timeout_s", 2.0).value
        self.loc_lost_timeout = p("loc_lost_timeout_s", 5.0).value
        self.edge_max_dist = p("edge_match_max_dist_m", 3.0).value
        self.default_ttl_min = p("default_close_ttl_min", 120.0).value
        self.already_there_radius = p("already_there_radius_m", 1.0).value
        self.base_frame = p("robot_base_frame", "base_link").value
        battery_topic = p("battery_topic", "").value
        max_events = p("max_events", 50).value
        # route-graph edge classes the dog must never use (removed before Route Server sees the graph)
        self.forbidden_classes = list(p("forbidden_edge_classes", ["stairs"]).value)
        # robot base bridge state (dog_nav_base); empty in simulation = no base check
        base_state_topic = p("base_state_topic", "").value
        self.base_timeout = p("base_state_timeout_s", 1.0).value
        self.base_fault_grace = p("base_fault_grace_s", 0.5).value
        self.base_checked = bool(base_state_topic)
        self.auto_arm_on_goal = p("auto_arm_on_goal", False).value
        self.start_pending = False
        self.arm_request_pending = False

        self.lock = threading.RLock()
        self.cbg = ReentrantCallbackGroup()
        self.pkg = None                     # validated MapPackage in use
        self.segments = []                  # roads.build_segments of self.pkg
        self.pending_pkg = None             # validated package waiting for the task to finish
        self.tasks = {}                     # task_id -> TaskRecord
        self.active = None                  # TaskRecord with a live goal, or None
        self.goal_handle = None
        self.goal_request_pending = False
        self.goal_stamp = None
        self.control_epoch = 0
        self.operator_paused_ns = 0
        self.goal_generation = 0            # bumps on every send; stale results are ignored
        self.last_preview_edges = {}        # place_id -> edge ids of the latest successful preview
        self.closures = {}                  # edge_id -> {"expires_at": sec, "reason": str}
        self.events = collections.deque(maxlen=max_events)
        self.loc_msg = None
        self.loc_recv = None                # node-clock time of the last /localization/status
        self.loc_state = "UNKNOWN"
        self.lost_since = None
        self.battery_pct = None
        self.base_msg = None
        self.base_recv = None
        self.base_bad_since = None
        self.task_counter = itertools.count(1)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=self.cbg)
        self.route_client = ActionClient(self, ComputeRoute, "compute_route", callback_group=self.cbg)
        self.path_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose", callback_group=self.cbg)
        self.edges_client = self.create_client(DynamicEdges, "/route_server/DynamicEdgesScorer/adjust_edges",
                                               callback_group=self.cbg)
        self.graph_client = self.create_client(SetRouteGraph, "/route_server/set_route_graph",
                                               callback_group=self.cbg)
        self.event_pub = self.create_publisher(NavEvent, "~/events", 50)
        self.active_map_pub = self.create_publisher(String, "~/active_map", ACTIVE_MAP_QOS)

        self.create_subscription(LocalizationStatus, "/localization/status", self.on_localization, 10,
                                 callback_group=self.cbg)
        self.create_subscription(MapUpdateNotice, "/map_update_notice", self.on_map_notice, 10,
                                 callback_group=self.cbg)
        if base_state_topic:
            self.create_subscription(BaseState, base_state_topic, self.on_base_state, 10, callback_group=self.cbg)
        if battery_topic:
            self.create_subscription(BatteryState, battery_topic,
                                     lambda m: setattr(self, "battery_pct", m.percentage * 100.0), 10)
        srv = [(AgentMotion, "agent_motion", self.agent_motion),
               (FindRoad, "find_road", self.find_road), (GetRobotState, "get_robot_state", self.get_robot_state),
               (PreviewRoute, "preview_route", self.preview_route),
               (StartNavigation, "start_navigation", self.start_navigation),
               (GetNavStatus, "get_nav_status", self.get_nav_status),
               (CancelNavigation, "cancel_navigation", self.cancel_navigation),
               (CloseRoad, "close_road", self.close_road), (ReopenRoad, "reopen_road", self.reopen_road)]
        for typ, name, cb in srv:
            self.create_service(typ, "~/" + name, cb, callback_group=self.cbg)
        self.arm_client = self.create_client(Trigger, "/lite3_base_bridge/arm", callback_group=self.cbg)
        self.disarm_client = self.create_client(Trigger, "/lite3_base_bridge/disarm", callback_group=self.cbg)
        self.create_service(Trigger, "~/pause_navigation", self.pause_navigation, callback_group=self.cbg)
        self.create_service(Trigger, "~/resume_navigation", self.resume_navigation, callback_group=self.cbg)
        self.create_subscription(String, "/navigation/execution", self.execution_phase, 20, callback_group=self.cbg)
        self.create_timer(0.2, self.tick, callback_group=self.cbg)

        self.install_initial_map()

    # ---------------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        return future.result() if done.wait(timeout) else None

    def event(self, etype, source, detail):
        m = NavEvent()
        m.t = to_time_msg(self.now())
        m.type = etype
        m.source = source
        m.detail_json = json.dumps(detail, ensure_ascii=False)
        with self.lock:
            self.events.append(m)
        self.event_pub.publish(m)
        self.get_logger().info(f"event {etype} {m.detail_json}")

    def robot_pose(self):
        """(x, y, yaw) of base_link in map from TF, or None."""
        try:
            t = self.tf_buffer.lookup_transform("map", self.base_frame, rclpy.time.Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                geometry.yaw_from_quaternion(t.transform.rotation))

    def place(self, place_id):
        return self.pkg.place(place_id) if self.pkg else None

    def goal_pose(self, place):
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ap = place["approach_pose"]
        ps.pose.position.x, ps.pose.position.y = float(ap["x"]), float(ap["y"])
        yaw = float(ap.get("yaw", 0.0))
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return ps

    # ---------------------------------------------------------------- map packages
    def load_package(self, map_dir):
        try:
            pkg = (map_package.load_grid(self.map_meta) if self.navigation_mode == "grid"
                   else map_package.load(map_dir))
            return pkg, map_package.validate(pkg)
        except (OSError, ValueError, KeyError) as e:
            return None, [f"cannot read map package: {e}"]

    def install_initial_map(self):
        pkg, problems = self.load_package(os.path.join(self.map_root, "current"))
        if problems:
            self.get_logger().error(f"initial map package rejected: {problems}")
            return
        # route_server already loaded map_package.routable_graph(current, forbidden classes) at launch
        self.use_package(pkg)

    def use_package(self, pkg):
        with self.lock:
            self.pkg = pkg
            self.segments = roads.build_segments(pkg.nodes, pkg.edges) if self.navigation_mode == "route" else []
        self.active_map_pub.publish(String(data=pkg.map_dir))
        self.get_logger().info(f"using map {pkg.map_version} at {pkg.map_dir}")

    def switch_graph(self, pkg):
        """set_route_graph on Route Server, then adopt the package. Returns success."""
        if not self.graph_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("route_server/set_route_graph unavailable")
            return False
        req = SetRouteGraph.Request()
        try:
            req.graph_filepath, removed = map_package.routable_graph(pkg.map_dir, self.forbidden_classes)
        except (OSError, ValueError) as e:
            self.get_logger().error(f"cannot write the routable graph for {pkg.map_dir}: {e}")
            return False
        self.get_logger().info(f"route graph {req.graph_filepath}: forbidden {self.forbidden_classes}, "
                               f"{len(removed)} edges removed")
        res = self.wait(self.graph_client.call_async(req), 10.0)
        if res is None or not res.success:
            self.get_logger().error(f"set_route_graph failed for {req.graph_filepath}")
            return False
        self.use_package(pkg)
        self.event("map_updated", "/map_update_notice",
                   {"map_version": pkg.map_version, "accepted": True, "applied": True})
        return True

    def on_map_notice(self, msg):
        if self.navigation_mode == "grid":
            self.event("map_updated", "/map_update_notice", {"map_version": msg.map_version, "accepted": False, "applied": False, "problems": ["GRID_FIXED_MAP_UPDATE_UNSUPPORTED"]})
            return
        pkg, problems = self.load_package(msg.map_dir)
        if problems:
            self.get_logger().error(f"map update {msg.map_version} rejected: {problems}")
            self.event("map_updated", "/map_update_notice",
                       {"map_version": msg.map_version, "accepted": False, "problems": problems[:5]})
            return
        with self.lock:
            task = self.active
        if task is None:
            self.switch_graph(pkg)
            return
        region = [[p.x, p.y] for p in msg.changed_region.points]
        hits = region and self.route_hits_region(task.route_edges, region)
        if hits:
            # Switch now and re-send the same goal; Nav2 preempts the old goal, the task continues.
            if self.switch_graph(pkg):
                self.send_goal(task)
        else:
            with self.lock:
                self.pending_pkg = pkg
            self.get_logger().info(f"map {pkg.map_version} accepted, switching after task {task.task_id}")

    def route_hits_region(self, edge_ids, region):
        with self.lock:
            pkg = self.pkg
        for eid in edge_ids:
            e = pkg.edges.get(eid)
            if e is None:
                continue
            a, b = pkg.nodes[e["startid"]], pkg.nodes[e["endid"]]
            if geometry.segment_intersects_polygon((a["x"], a["y"]), (b["x"], b["y"]), region):
                return True
        return False

    # ---------------------------------------------------------------- localization & timers
    def on_localization(self, msg):
        with self.lock:
            self.loc_msg = msg
            self.loc_recv = self.now()

    def on_base_state(self, msg):
        with self.lock:
            self.base_msg = msg
            self.base_recv = self.now()

    def base_problem(self, now, require_armed=True):
        """Why the robot base cannot drive ("" = it can, or no base is checked). Caller holds the lock."""
        if not self.base_checked:
            return ""
        if self.base_recv is None or not 0 <= now - self.base_recv <= self.base_timeout:
            return "no base state"
        m = self.base_msg
        if not m.connected:
            return "base disconnected"
        if require_armed and not m.armed:
            return "base not armed" + (f" ({m.fault})" if m.fault else "")
        if not m.ready:
            return "robot not ready"
        return ""

    def arm_for_request(self, epoch):
        """Only called by an explicit navigation/resume request; cancel wins late replies."""
        if not self.base_checked:
            return True
        if not self.arm_client.wait_for_service(timeout_sec=1.0):
            return False
        expired = threading.Event()
        with self.lock:
            if epoch != self.control_epoch or self.arm_request_pending:
                return False
            self.arm_request_pending = True
        future = self.arm_client.call_async(Trigger.Request())
        revocation_started = False
        def revoke():
            nonlocal revocation_started
            with self.lock:
                if revocation_started:
                    return
                revocation_started = True
                self.arm_request_pending = True
                revocation = self.disarm_client.call_async(Trigger.Request())
                def revoked(reply):
                    with self.lock:
                        self.arm_request_pending = False
                revocation.add_done_callback(revoked)
        def replied(reply):
            with self.lock:
                if expired.is_set() or epoch != self.control_epoch:
                    revoke()
                else:
                    self.arm_request_pending = False
        future.add_done_callback(replied)
        result = self.wait(future, 2.)
        if result is None:
            with self.lock:
                expired.set()
                # Keep new requests waiting until the late arm has been revoked.
                if future.done():
                    revoke()
            return False
        with self.lock:
            if epoch != self.control_epoch:
                revoke()
                return False
        return bool(result.success)

    def current_localization_state(self, now):
        """Read the latest assessment at request time, including its watchdog age."""
        fresh = self.loc_recv is not None and 0 <= now - self.loc_recv <= self.loc_timeout
        return self.loc_msg.state if fresh else "UNKNOWN"

    def tick(self):
        now = self.now()
        with self.lock:
            state = self.current_localization_state(now)
            changed = state != self.loc_state
            old, self.loc_state = self.loc_state, state
            self.lost_since = (self.lost_since or now) if state == "LOST" else None
            task = self.active if self.active and self.active.state != "PAUSED" else None
            lost_too_long = (task is not None and self.lost_since is not None
                             and now - self.lost_since > self.loc_lost_timeout and not task.cancel_reason)
            if lost_too_long:
                task.cancel_reason = "LOCALIZATION_LOST"
            base_problem = self.base_problem(now)
            self.base_bad_since = (self.base_bad_since or now) if base_problem else None
            base_fault = (task is not None and self.base_bad_since is not None and not task.cancel_reason
                          and now - self.base_bad_since > self.base_fault_grace)
            if base_fault:
                task.cancel_reason = "PAUSE_BASE_FAULT"
                task.pause(self.now(), base_problem)
            expired = [eid for eid, c in self.closures.items() if c["expires_at"] <= now]
        if changed:
            self.event("localization_changed", "/localization/status", {"from": old, "to": state})
        if lost_too_long and self.goal_handle is not None:
            self.get_logger().warn(f"localization LOST > {self.loc_lost_timeout}s, canceling {task.task_id}")
            self.goal_handle.cancel_goal_async()
        if base_fault:
            self.event("task_paused", "/dog/base_state", {"task_id": task.task_id, "reason": base_problem})
        if base_fault and self.goal_handle is not None:
            self.get_logger().error(f"robot base: {base_problem}, canceling {task.task_id}")
            self.goal_handle.cancel_goal_async()
        if expired:
            self.open_edges(expired, "ttl_expired")

    # ---------------------------------------------------------------- Nav2 goal handling
    def send_goal(self, task):
        """Send (or re-send) navigate_to_pose for task. Returns True when Nav2 accepted it."""
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            return False
        with self.lock:
            if self.active is not task or task.is_final or task.cancel_reason:
                return False
            self.goal_generation += 1
            gen = self.goal_generation
        goal = NavigateToPose.Goal()
        goal.pose = self.goal_pose(self.place(task.place_id))
        with self.lock:
            self.goal_stamp = goal.pose.header.stamp
            self.goal_request_pending = True
            task.phase = "PLANNING"
            task.has_feedback = False
        future = self.nav_client.send_goal_async(
            goal, feedback_callback=lambda fb: self.on_feedback(task, gen, fb.feedback))
        timed_out = threading.Event()
        def accepted(reply):
            handle = reply.result()
            with self.lock:
                self.goal_request_pending = False
                stale = gen != self.goal_generation or task.is_final or bool(task.cancel_reason) or timed_out.is_set()
                if handle.accepted and gen == self.goal_generation and not task.is_final:
                    self.goal_handle = handle
            if handle.accepted:
                handle.get_result_async().add_done_callback(lambda f: self.on_result(task, gen, f.result()))
                if stale:
                    handle.cancel_goal_async()
        future.add_done_callback(accepted)
        handle = self.wait(future, 5.0)
        if handle is None:
            timed_out.set()
            with self.lock:
                task.cancel_reason = "GOAL_RESPONSE_TIMEOUT"
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
            return False
        return bool(handle.accepted and not task.cancel_reason)

    def on_feedback(self, task, gen, fb):
        with self.lock:
            if gen != self.goal_generation or task.is_final:
                return
            pkg = self.pkg
            if task.phase != "FOLLOWING" or task.state == "PAUSED":
                return
        p = fb.current_pose.pose
        yaw = geometry.yaw_from_quaternion(p.orientation)
        eid = (geometry.match_edge(p.position.x, p.position.y, yaw, pkg.nodes, pkg.edges, self.edge_max_dist)
               if self.navigation_mode == "route" else None)
        name = pkg.edges[eid]["metadata"].get("name", "") if eid is not None else ""
        with self.lock:
            if self.active is not task or gen != self.goal_generation or task.phase != "FOLLOWING" or task.cancel_reason:
                return
            events = task.feedback(fb.navigation_time.sec + fb.navigation_time.nanosec * 1e-9,
                                   float(fb.distance_remaining),
                                   fb.estimated_time_remaining.sec + fb.estimated_time_remaining.nanosec * 1e-9,
                                   int(fb.number_of_recoveries), eid, name)
        for etype, detail in events:
            self.event(etype, "navigate_to_pose/feedback", detail)

    def on_result(self, task, gen, wrapped):
        with self.lock:
            if gen != self.goal_generation or task.is_final:
                return              # superseded by a re-sent goal
            if task.cancel_reason.startswith("PAUSE_"):
                self.goal_handle = None
                return
            status = STATUS_NAMES.get(wrapped.status, "ABORTED")
            etype, detail = task.finished(status, int(wrapped.result.error_code), wrapped.result.error_msg,
                                          self.now())
            self.active = None
            self.goal_handle = None
            pending, self.pending_pkg = self.pending_pkg, None
        self.event(etype, "navigate_to_pose/result", detail)
        if pending is not None:
            self.switch_graph(pending)

    def execution_phase(self, message):
        detail = json.loads(message.data)
        with self.lock:
            if not self.active or self.active.state == "PAUSED" or self.goal_stamp is None:
                return
            if (detail["goal_sec"], detail["goal_nanosec"]) != (self.goal_stamp.sec, self.goal_stamp.nanosec):
                return
            self.active.phase = detail["phase"]
            if detail["phase"] != "FOLLOWING":
                self.active.has_feedback = False

    def agent_motion(self, req, res):
        # Web, Agent and executive run on the same field computer. Capturing
        # epoch with the arrival-time check covers RPCs delivered out of order.
        with self.lock:
            if not self.operator_paused_ns < req.submitted_ns <= time.monotonic_ns():
                res.message = "SUPERSEDED_BY_OPERATOR"
                return res
            epoch = self.control_epoch
        if req.operation == "start_or_replace":
            result = self.start_navigation(StartNavigation.Request(place_id=req.target),
                                           StartNavigation.Response(), expected_epoch=epoch,
                                           replace_current_task=True)
            res.success, res.task_id, res.message = result.accepted, result.task_id, result.reject_reason
        elif req.operation == "start_occupied_recovery":
            result = self.start_navigation(StartNavigation.Request(place_id=req.target),
                                           StartNavigation.Response(), expected_epoch=epoch,
                                           preserve_current_task=True)
            res.success, res.task_id, res.message = result.accepted, result.task_id, result.reject_reason
        elif req.operation == "start_navigation":
            result = self.start_navigation(StartNavigation.Request(place_id=req.target),
                                           StartNavigation.Response(), expected_epoch=epoch)
            res.success, res.task_id, res.message = result.accepted, result.task_id, result.reject_reason
        elif req.operation == "resume_navigation":
            result = self.resume_navigation(Trigger.Request(), Trigger.Response(), expected_epoch=epoch)
            res.success, res.message = result.success, result.message
        elif req.operation == "pause_navigation":
            result = self.pause_navigation(Trigger.Request(), Trigger.Response(), expected_epoch=epoch)
            res.success, res.message = result.success, result.message
        elif req.operation == "cancel_navigation":
            result = self.cancel_navigation(CancelNavigation.Request(task_id=req.target),
                                            CancelNavigation.Response(), expected_epoch=epoch)
            res.success, res.message = result.canceled, result.final_state
        else:
            res.message = "UNKNOWN_OPERATION"
        return res

    def pause_navigation(self, req, res, expected_epoch=None):
        with self.lock:
            if expected_epoch is not None and expected_epoch != self.control_epoch:
                res.message = "暂停请求已被后续操作取代。"
                return res
            self.operator_paused_ns = time.monotonic_ns()
            self.control_epoch += 1
            task, handle = self.active, self.goal_handle
            if task:
                task.cancel_reason = "PAUSE_OPERATOR"
                task.pause(self.now(), "operator_takeover")
        # Release autonomous ownership before the operator moves the robot.
        result = self.wait(self.disarm_client.call_async(Trigger.Request()), 2.) if self.base_checked else None
        if handle is not None:
            self.wait(handle.cancel_goal_async(), 2.)
        res.success = not self.base_checked or bool(result and result.success)
        res.message = "已暂停自动导航并解除底盘授权；目标保留，可遥控调整后继续。" if res.success else "暂停已请求，底盘解除授权尚未确认。"
        if res.success and task is None:
            res.message = "底盘已解除自动控制授权，当前没有需要保留的导航目标。"
        self.event("task_paused", "pause_navigation", {"task_id": task.task_id if task else "", "reason": "operator_takeover", "disarmed": res.success})
        return res

    def resume_navigation(self, req, res, expected_epoch=None):
        with self.lock:
            if (getattr(self, "resume_pending", False) or self.start_pending or self.arm_request_pending):
                res.message = "恢复请求正在处理。"
                return res
            self.resume_pending = True
        try:
            return self._resume_navigation(req, res, expected_epoch=expected_epoch)
        finally:
            with self.lock:
                self.resume_pending = False

    def _resume_navigation(self, req, res, expected_epoch=None):
        with self.lock:
            task = self.active
            epoch = self.control_epoch
            if expected_epoch is not None and expected_epoch != epoch:
                res.message = "恢复请求已被后续操作取代。"
                return res
            latest = list(self.tasks.values())[-1] if self.tasks else None
            retry = latest if task is None and latest and latest.state in ("FAILED", "CANCELED") else None
        if retry is not None:
            response = self._start_navigation(StartNavigation.Request(place_id=retry.place_id), StartNavigation.Response(), expected_epoch=epoch)
            res.success = response.accepted
            res.message = ("已从当前位置重新规划原目标。" if response.accepted else
                           "重新导航未接受：" + response.reject_reason)
            self.event("task_retried", "resume_navigation", {"previous_task_id": retry.task_id,
                       "task_id": response.task_id, "accepted": response.accepted})
            return res
        self.wait_paused_goal_cancellation(task, epoch)
        with self.lock:
            if epoch != self.control_epoch or self.active is not task:
                res.message = "恢复被停止操作打断。"
                return res
            if task and task.state == "ACTIVE" and task.phase == "WAITING_OBSTACLE" and not task.cancel_reason:
                res.success = True
                res.message = task.fields(self.now())["progress_text"]
                return res
            if not task or task.state != "PAUSED":
                res.message = "没有可继续的任务。" if not latest else ("最近任务已到达目标。" if latest.state == "SUCCEEDED" else "当前任务正在执行。")
                return res
            if self.goal_handle is not None or self.goal_request_pending:
                res.message = "旧导航仍在取消，请稍后继续。"
                return res
            if self.current_localization_state(self.now()) != "OK" or self.robot_pose() is None:
                res.message = "当前位置尚未就绪。"
                return res
            if self.base_problem(self.now(), require_armed=False):
                res.message = "底盘尚未就绪。"
                return res
        # This service is invoked only by explicit operator Continue, never heartbeat.
        armed = self.arm_for_request(epoch)
        with self.lock:
            interrupted = epoch != self.control_epoch or self.active is not task
            state_changed = (self.current_localization_state(self.now()) != "OK"
                             or self.robot_pose() is None
                             or bool(self.base_problem(self.now(), require_armed=False)))
            if interrupted or not armed or state_changed:
                if self.base_checked:
                    self.disarm_client.call_async(Trigger.Request())
                res.message = "恢复被停止操作打断，或底盘未确认授权。"
                return res
            task.cancel_reason = ""
            task._set_state("ACTIVE", self.now())
            task.phase, task.has_feedback = "PLANNING", False
            self.base_bad_since = None
        res.success = self.send_goal(task)
        if not res.success:
            with self.lock:
                task.cancel_reason = "PAUSE_RESUME_REJECTED"
                task.pause(self.now(), "resume_rejected")
            if self.base_checked:
                self.disarm_client.call_async(Trigger.Request())
        res.message = "恢复请求已接受，正在从当前位置重新规划。" if res.success else "恢复未完成，任务保持暂停。"
        self.event("task_resumed", "resume_navigation", {"task_id": task.task_id, "accepted": res.success})
        return res

    # ---------------------------------------------------------------- services
    def find_road(self, req, res):
        if self.navigation_mode == "grid":
            res.error = "UNSUPPORTED_IN_GRID_MODE"
            return res
        with self.lock:
            segments = list(self.segments)
        for s, score in roads.match_segments(req.query, segments, self.min_score, self.margin):
            m = RoadSegment()
            m.edge_ids = s["edge_ids"]
            m.name = s["name"]
            m.road_class = s["road_class"]
            m.start_node_name, m.end_node_name = s["end_node_names"]
            m.score = float(score)
            res.segments.append(m)
        res.multiple_segments = len(res.segments) > 1
        return res

    def get_robot_state(self, req, res):
        with self.lock:
            pkg = self.pkg
            res.localization_state = self.loc_state
            res.active_task_id = self.active.task_id if self.active else ""
            res.map_version = pkg.map_version if pkg else ""
            if self.battery_pct is not None:
                res.has_battery, res.battery_pct = True, float(self.battery_pct)
        # RTAB-Map can publish map->odom before it has matched the saved map.
        if res.localization_state != "OK":
            return res
        pose = self.robot_pose()
        if pose is None:
            return res
        x, y, yaw = pose
        res.has_pose = True
        res.pose.x, res.pose.y, res.pose.theta = x, y, yaw
        if pkg and pkg.nodes:
            nid = min(pkg.nodes, key=lambda n: (pkg.nodes[n]["x"] - x) ** 2 + (pkg.nodes[n]["y"] - y) ** 2)
            res.has_nearest_node = True
            res.nearest_node_id = nid
            res.nearest_node_name = pkg.nodes[nid]["metadata"].get("name", "")
        if pkg:
            for pl in pkg.places:
                poly = pl.get("area_polygon")
                if poly and len(poly) >= 3 and geometry.point_in_polygon(x, y, poly):
                    res.has_at_place, res.at_place_id, res.at_place_name = True, pl["place_id"], pl["name"]
                    break
        return res

    def preview_route(self, req, res):
        if self.navigation_mode == "grid":
            return self.preview_grid(req, res)
        with self.lock:
            pkg = self.pkg
            res.closed_edges_in_effect = sorted(self.closures)
        place = self.place(req.place_id)
        if pkg is None:
            res.error = "GRAPH_NOT_LOADED"
            return res
        if place is None:
            res.error = "UNKNOWN_PLACE"
            return res
        if not self.route_client.wait_for_server(timeout_sec=2.0):
            res.error = "ROUTE_SERVER_UNAVAILABLE"
            return res
        goal = ComputeRoute.Goal()
        goal.goal = self.goal_pose(place)
        goal.use_poses = True                     # start = robot pose from TF
        handle = self.wait(self.route_client.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            res.error = "ROUTE_REQUEST_REJECTED"
            return res
        wrapped = self.wait(handle.get_result_async(), 10.0)
        if wrapped is None:
            res.error = "ROUTE_TIMEOUT"
            return res
        r = wrapped.result
        if r.error_code != 0 or wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            res.error = f"ROUTE_{ROUTE_ERRORS.get(r.error_code, r.error_code)}"
            pose = self.robot_pose()
            if res.error == "ROUTE_NO_VALID_ROUTE" and pose is not None:
                x, y, _ = pose
                start = min(pkg.nodes, key=lambda n: (pkg.nodes[n]["x"] - x) ** 2 + (pkg.nodes[n]["y"] - y) ** 2)
                if roads.only_via_forbidden(pkg.edges, start, place["approach_node_id"], self.forbidden_classes,
                                            res.closed_edges_in_effect):
                    res.error = roads.FORBIDDEN_ONLY_ERROR
            return res
        res.node_ids = [n.nodeid for n in r.route.nodes]
        res.edge_ids = [e.edgeid for e in r.route.edges]
        for eid in res.edge_ids:
            meta = pkg.edges[eid]["metadata"]
            length = float(meta.get("length_m", 0.0))
            res.length_m += length
            res.est_duration_s += length / (self.nominal_speed * float(meta.get("speed_limit", 100)) / 100.0)
        with self.lock:
            self.last_preview_edges[req.place_id] = list(res.edge_ids)
        return res

    def preview_grid(self, req, res):
        place = self.place(req.place_id)
        if self.pkg is None:
            res.error = "MAP_NOT_LOADED"
        elif place is None:
            res.error = "UNKNOWN_PLACE"
        elif not place.get("approach_pose"):
            res.error = "TARGET_NOT_READY"
        elif not self.path_client.wait_for_server(timeout_sec=2.0):
            res.error = "PLANNER_SERVER_UNAVAILABLE"
        else:
            goal = ComputePathToPose.Goal()
            goal.goal = self.goal_pose(place)
            goal.use_start = False
            handle = self.wait(self.path_client.send_goal_async(goal), 5.0)
            if handle is None or not handle.accepted:
                res.error = "PATH_REQUEST_REJECTED"
                return res
            wrapped = self.wait(handle.get_result_async(), 10.0)
            if wrapped is None:
                handle.cancel_goal_async()
                res.error = "PATH_TIMEOUT"
            elif wrapped.status != GoalStatus.STATUS_SUCCEEDED or wrapped.result.error_code:
                code = wrapped.result.error_code
                res.error = "PATH_FAILED_" + str(code)
                if code in (206, 207):
                    pose = self.robot_pose()
                    ap = place.get("approach_pose") if place else None
                    if pose is not None and ap and self._static_grid_reachable((pose[0], pose[1]), (float(ap["x"]), float(ap["y"]))):
                        res.error = f"PATH_FAILED_{code}_DYNAMIC"
            else:
                poses = wrapped.result.path.poses
                if not poses:
                    res.error = "PATH_EMPTY"
                    return res
                res.length_m = sum(math.hypot(b.pose.position.x-a.pose.position.x,
                                             b.pose.position.y-a.pose.position.y)
                                   for a, b in zip(poses, poses[1:]))
                res.est_duration_s = res.length_m / self.nominal_speed
        return res

    def _static_grid_reachable(self, start_xy, goal_xy, max_radius_m=1.2):
        """Fast 8-connected BFS on static nav_grid free cells to distinguish dynamic blocking from static disconnect."""
        pkg = getattr(self, "pkg", None)
        g = getattr(pkg, "grid", None) if pkg is not None else None
        if not g or not g.get("cells"):
            return False
        w, h, res = g["width"], g["height"], g["resolution"]
        ox, oy = g["origin"][0], g["origin"][1]
        cells = g["cells"]
        negate = g["negate"]
        free_thr = g["free_thresh"]

        def is_free(col, row_b):
            if not (0 <= col < w and 0 <= row_b < h):
                return False
            pixel = cells[(h - 1 - row_b) * w + col]
            p = (pixel if negate else 255 - pixel) / 255.0
            return p < free_thr

        def nearest_free(xy):
            c0 = math.floor((xy[0] - ox) / res)
            r0 = math.floor((xy[1] - oy) / res)
            if is_free(c0, r0):
                return (c0, r0)
            max_r = max(1, int(math.ceil(max_radius_m / res)))
            best, best_d2 = None, 1e18
            for dr in range(-max_r, max_r + 1):
                for dc in range(-max_r, max_r + 1):
                    d2 = dr * dr + dc * dc
                    if d2 <= max_r * max_r and d2 < best_d2 and is_free(c0 + dc, r0 + dr):
                        best, best_d2 = (c0 + dc, r0 + dr), d2
            return best

        s = nearest_free(start_xy)
        t_cell = nearest_free(goal_xy)
        if s is None or t_cell is None:
            return False
        if s == t_cell:
            return True
        visited = bytearray(w * h)
        visited[s[1] * w + s[0]] = 1
        q = deque([s])
        tc, tr = t_cell
        while q:
            c, r = q.popleft()
            for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nc, nr = c + dc, r + dr
                if 0 <= nc < w and 0 <= nr < h:
                    idx = nr * w + nc
                    if not visited[idx]:
                        if nc == tc and nr == tr:
                            return True
                        if is_free(nc, nr):
                            visited[idx] = 1
                            q.append((nc, nr))
        return False

    def start_navigation(self, req, res, expected_epoch=None, preserve_current_task=False, replace_current_task=False):
        with self.lock:
            if self.start_pending or getattr(self, "resume_pending", False) or self.arm_request_pending:
                res.reject_reason = "NAVIGATION_REQUEST_PENDING"
                return res
            self.start_pending = True
        try:
            if replace_current_task:
                return self._start_navigation(req, res, expected_epoch=expected_epoch, replace_current_task=True)
            if preserve_current_task:
                return self._start_navigation(req, res, expected_epoch=expected_epoch, preserve_current_task=True)
            return self._start_navigation(req, res, expected_epoch=expected_epoch)
        finally:
            with self.lock:
                self.start_pending = False

    def wait_paused_goal_cancellation(self, task, epoch):
        """Absorb the normal cancel acknowledgement delay in the explicit request."""
        deadline = time.monotonic() + 2.
        while task is not None and task.state == "PAUSED":
            with self.lock:
                if (epoch != self.control_epoch or self.active is not task
                        or not (self.goal_handle is not None or self.goal_request_pending)):
                    return
            if time.monotonic() >= deadline:
                return
            time.sleep(.02)

    def _start_navigation(self, req, res, expected_epoch=None, preserve_current_task=False, replace_current_task=False):
        cancel_handle = None
        cancel_task = None
        with self.lock:
            pending_task = self.active
            if preserve_current_task and pending_task is not None:
                res.reject_reason = "TASK_ALREADY_ACTIVE"
                return res
            pending_epoch = self.control_epoch if expected_epoch is None else expected_epoch
            if replace_current_task and pending_task is not None:
                if pending_epoch != self.control_epoch:
                    res.reject_reason = "STOPPED_DURING_REQUEST"
                    return res
                self.control_epoch += 1
                pending_epoch = self.control_epoch
                pending_task.cancel_reason = "USER_CANCEL"
                cancel_task = pending_task
                cancel_handle = getattr(self, "goal_handle", None)
                if pending_task.state == "PAUSED" and cancel_handle is None and not getattr(self, "goal_request_pending", False):
                    if hasattr(pending_task, "finished"):
                        pending_task.finished("CANCELED", 0, "", self.now())
                    else:
                        pending_task.state = "CANCELED"
                    self.active = None
                    pending_task = None
                    cancel_task = None
        if cancel_task is not None:
            if cancel_handle is not None:
                self.wait(cancel_handle.cancel_goal_async(), 3.0)
            deadline = time.monotonic() + 3.0
            while not getattr(cancel_task, "is_final", True) and time.monotonic() < deadline:
                with self.lock:
                    if pending_epoch != self.control_epoch:
                        res.reject_reason = "STOPPED_DURING_REQUEST"
                        return res
                time.sleep(0.02)
            with self.lock:
                if self.active is cancel_task and getattr(cancel_task, "is_final", True):
                    if cancel_task.state != "CANCELED":
                        if hasattr(cancel_task, "finished"):
                            cancel_task.finished("CANCELED", 0, "", self.now())
                        else:
                            cancel_task.state = "CANCELED"
                    self.active = None
                    pending_task = None
        self.wait_paused_goal_cancellation(pending_task, pending_epoch)
        place = self.place(req.place_id)
        pose = self.robot_pose()
        with self.lock:
            previous = self.active
            epoch = pending_epoch
            if epoch != self.control_epoch:
                res.reject_reason = "STOPPED_DURING_REQUEST"
                return res
            if self.pkg is None:                   # without a map every place would look unknown
                res.reject_reason = "MAP_NOT_LOADED" if self.navigation_mode == "grid" else "GRAPH_NOT_LOADED"
            elif place is None:
                res.reject_reason = "UNKNOWN_PLACE"
            elif not place.get("approach_pose"):
                res.reject_reason = "TARGET_NOT_READY"
            elif previous is not None and (preserve_current_task or previous.state != "PAUSED"):
                res.reject_reason = "TASK_ALREADY_ACTIVE"
            elif previous is not None and (self.goal_handle is not None or self.goal_request_pending
                                           or getattr(self, "resume_pending", False)):
                res.reject_reason = "PAUSED_GOAL_CANCEL_PENDING"
            elif self.current_localization_state(self.now()) != "OK" or pose is None:
                res.reject_reason = "LOCALIZATION_NOT_OK"
            elif (bp_msg := self.base_problem(self.now(), require_armed=not self.auto_arm_on_goal)):
                res.reject_reason = f"BASE_NOT_READY ({bp_msg})"
            elif pose is not None and self.already_at(place, pose):
                res.reject_reason = "ALREADY_THERE"
            if res.reject_reason:
                return res
        # A valid explicit goal authorizes the field bridge; status queries never do.
        if self.auto_arm_on_goal and self.base_checked and not self.arm_for_request(epoch):
            res.reject_reason = "BASE_ARM_FAILED"
            return res
        with self.lock:
            if epoch != self.control_epoch or self.active is not previous:
                if self.auto_arm_on_goal and self.base_checked:
                    self.disarm_client.call_async(Trigger.Request())
                res.reject_reason = "STOPPED_DURING_REQUEST"
                return res
            if (self.current_localization_state(self.now()) != "OK" or self.robot_pose() is None
                    or self.base_problem(self.now(), require_armed=not self.auto_arm_on_goal)):
                if self.auto_arm_on_goal and self.base_checked:
                    self.disarm_client.call_async(Trigger.Request())
                res.reject_reason = "STATE_CHANGED_DURING_REQUEST"
                return res
            self.base_bad_since = None
            task = TaskRecord(time.strftime("task-%Y%m%d-%H%M%S-") + str(next(self.task_counter)),
                              place["place_id"], place["name"], self.now())
            task.route_edges = self.last_preview_edges.get(place["place_id"], [])
            self.tasks[task.task_id] = task
            self.active = task                     # reserve before releasing the lock
        res.task_id = task.task_id
        if self.send_goal(task):
            res.accepted = True
            if previous is not None:
                with self.lock:
                    previous.cancel_reason = "REPLACED_BY_NEW_GOAL"
                    etype, detail = previous.finished("CANCELED", 0, "", self.now())
                detail["replaced_by_task_id"] = task.task_id
                self.event(etype, "start_navigation", detail)
            self.event("task_accepted", "navigate_to_pose", {"task_id": task.task_id, "place_id": task.place_id})
        else:
            with self.lock:
                if task.is_final:
                    if previous is not None:
                        previous.cancel_reason = "REPLACED_BY_NEW_GOAL"
                        previous.finished("CANCELED", 0, "", self.now())
                    res.reject_reason = "CANCELED_DURING_ACCEPTANCE" if task.state == "CANCELED" else task.failure_reason
                    return res
                if task.state == "PAUSED":
                    if previous is not None:
                        previous.cancel_reason = "REPLACED_BY_NEW_GOAL"
                        previous.finished("CANCELED", 0, "", self.now())
                    res.reject_reason = "PAUSED_DURING_ACCEPTANCE"
                    return res
                task.rejected(self.now())
                if self.active is task:
                    self.active = previous
                res.reject_reason = "NAV2_GOAL_REJECTED"
            self.event("task_finished", "navigate_to_pose",
                       {"task_id": task.task_id, "place_id": task.place_id, "state": task.state,
                        "failure_reason": task.failure_reason})
        return res

    def already_at(self, place, pose):
        x, y, _ = pose
        poly = place.get("area_polygon")
        if self.navigation_mode == "route" and poly and geometry.point_in_polygon(x, y, poly):
            return True
        ap = place["approach_pose"]
        return ((x - ap["x"]) ** 2 + (y - ap["y"]) ** 2) ** 0.5 <= self.already_there_radius

    def get_nav_status(self, req, res):
        with self.lock:
            task = self.tasks.get(req.task_id)
            if task is None and not req.task_id and self.tasks:   # empty id: active, else latest task
                task = self.active or list(self.tasks.values())[-1]
            res.found = task is not None
            if task is None:
                return res
            f = task.fields(self.now())
            s = res.status
            for k, v in f.items():
                if k != "state_since":
                    setattr(s, k, v)
            s.state_since = to_time_msg(f["state_since"])
            s.localization_state = self.loc_state
            s.closed_edges_active = sorted(self.closures)
            s.events = list(self.events)
        return res

    def cancel_navigation(self, req, res, expected_epoch=None):
        with self.lock:
            if expected_epoch is not None and expected_epoch != self.control_epoch:
                return res
            # empty task_id = the active task (agent_core may cancel "当前任务" without knowing its id)
            task = self.tasks.get(req.task_id) if req.task_id else self.active
            live = task is not None and task is self.active
            self.control_epoch += 1
            if live:
                task.cancel_reason = "USER_CANCEL"
                if task.state == "PAUSED" and self.goal_handle is None and not self.goal_request_pending:
                    task.finished("CANCELED", 0, "", self.now())
                    self.active = None
                    res.canceled, res.final_state = True, "CANCELED"
                    return res
            handle = self.goal_handle if live else None
        if not live:
            res.final_state = task.state if task else ""
            return res
        if handle is not None:
            self.wait(handle.cancel_goal_async(), 5.0)
        deadline = time.time() + 5.0
        while not task.is_final and time.time() < deadline:
            time.sleep(0.05)
        res.canceled = task.state == "CANCELED"
        res.final_state = task.state
        return res

    def close_road(self, req, res):
        if self.navigation_mode == "grid":
            res.error = "UNSUPPORTED_IN_GRID_MODE"
            return res
        with self.lock:
            pkg = self.pkg
        edge_ids = list(req.edge_ids)
        if pkg is None or not edge_ids or any(e not in pkg.edges for e in edge_ids):
            return res
        ttl = req.ttl_min if req.ttl_min > 0 else self.default_ttl_min
        out = self.call_edges(closed=edge_ids)
        res.applied = bool(out)
        if not res.applied:
            return res
        expires = self.now() + ttl * 60.0
        with self.lock:
            for e in edge_ids:
                self.closures[e] = {"expires_at": expires, "reason": req.reason}
            task = self.active
        res.expires_at = to_time_msg(expires)
        self.event("road_closed", "close_road", {"edge_ids": edge_ids, "reason": req.reason, "ttl_min": ttl})
        if task is not None:                      # make the BT re-plan with the new closure
            self.send_goal(task)
        return res

    def reopen_road(self, req, res):
        if self.navigation_mode == "grid":
            res.error = "UNSUPPORTED_IN_GRID_MODE"
            return res
        with self.lock:
            ids = [e for e in req.edge_ids if e in self.closures]
        if not ids:
            return res
        res.applied = self.open_edges(ids, "reopen_road")
        if res.applied:
            res.reopened_edge_ids = ids
        return res

    def open_edges(self, edge_ids, source):
        ok = bool(self.call_edges(opened=edge_ids))
        if ok:
            with self.lock:
                for e in edge_ids:
                    self.closures.pop(e, None)
            self.event("road_reopened", source, {"edge_ids": list(edge_ids)})
        return ok

    def call_edges(self, closed=(), opened=()):
        if not self.edges_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("DynamicEdgesScorer/adjust_edges unavailable")
            return False
        req = DynamicEdges.Request()
        req.closed_edges, req.opened_edges = list(closed), list(opened)
        res = self.wait(self.edges_client.call_async(req), 5.0)
        return res is not None and res.success


def main():
    rclpy.init()
    node = NavExecutive()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
