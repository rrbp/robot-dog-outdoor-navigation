"""Voice/chat cold-start auto-relocalization controller for pure-v2 BTC SLAM.

Reuses the EXACT same normal navigation local stack during cold start:
  - planar_navigation (nav_odom -> nav_base + /navigation/odom)
  - local_traversability_25d (LiDAR + RGB-D 2.5D terrain & obstacle grid)
  - Nav2 controller_server (Omni MPPI + local_costmap + CAD footprint + critics)
  - Nav2 velocity_smoother (normal navigation speed/accel limits -> /grid_nav/cmd_vel)

Anti-blind-reverse rule:
  - Because RGB-D is forward-facing and JT128 has a near-field rear low-ground
    blind zone, exploration targets are strictly restricted to the forward
    sensor FoV ([-75 deg, +75 deg]) and capped to contiguous 2.5D
    confirmed_free ground (when available), never treating unseen rear blind
    zones as open space.
  - If the entire forward [-75 deg, +75 deg] sector is blocked, the robot
    rotates in place (vx=0, vy=0) by ~75 deg so the forward camera + LiDAR
    scan the new direction before Nav2 /follow_path walks forward.

Hardware safety invariants:
- Arms the unified stack's lite3_base_bridge only while active, and ALWAYS
  cancels any active /follow_path goal, sends zero velocity, and disarms in a
  finally block before returning or handing off to global Nav2 navigation.
- Immediately aborts on operator cancel, voice urgent_pause, remote takeover,
  or base fault.
"""
import json
import math
from pathlib import Path
import threading
import time
import urllib.request

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as NavPath
import numpy as np
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger


CMD_VEL_TOPIC = "/grid_nav/cmd_vel"
LEG_DWELL_S = 1.0            # brief pause between legs for BTC 1 Hz double-lock tick
MAX_EXPLORE_LEGS = 5
MAX_CONSECUTIVE_TURNS = 4    # 4 x 75 deg = 300 deg scan if forward sector is blocked
LEG_TARGET_M = 3.2           # single leg covers BTC's >= 2.0 m double-lock travel
MIN_LEG_DIST_M = 0.85
MAX_TOTAL_DIST_M = 12.0
MAX_TOTAL_TIME_S = 65.0
LOCAL_NAV_READY_TIMEOUT_S = 8.0
NAV_READY_TIMEOUT_S = 15.0
PATH_SPACING_M = 0.15
CORRIDOR_HALF_WIDTH_M = 0.40
OBS_STANDOFF_M = 0.55
FORWARD_FOV_DEG = 75         # strictly within forward RGB-D + unobstructed LiDAR FoV
FREE_BIN_STEP_M = 0.50       # bin size for contiguous confirmed_free ground check
MIN_FREE_PTS_PER_BIN = 3     # minimum confirmed_free cells per 0.5 m x 0.8 m bin
TURN_STEP_RAD = math.radians(75.0)
TURN_WZ = 0.55               # rad/s in-place yaw scan when forward sector is blocked
TURN_SETTLE_S = 0.45         # let 2.5D traversability confirm obstacles in new heading


def _norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _announce_voice(text: str) -> None:
    if not text:
        return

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

    threading.Thread(target=_send, name="reloc_announce", daemon=True).start()


def choose_local_target(
    robot_xy: tuple[float, float],
    robot_yaw: float,
    obstacle_pts: np.ndarray | None,
    free_pts: np.ndarray | None,
    visited: list[tuple[float, float]],
    *,
    max_dist_m: float = LEG_TARGET_M,
    min_dist_m: float = MIN_LEG_DIST_M,
    max_fov_deg: int = FORWARD_FOV_DEG,
) -> tuple[float, float, float, float] | None:
    """Pick an open forward-FoV exploration target in nav_odom from live 2.5D traversability.

    Strictly searches within [-max_fov_deg, +max_fov_deg] around robot_yaw so
    the robot never treats the unseen rear low-ground blind zone as open space
    and never induces long blind reverse trajectories. When confirmed_free
    points are present, clear_dist is also capped to contiguous confirmed_free
    ground bins.

    Returns (target_x, target_y, global_heading_rad, dist_m), or None if the
    forward sector is blocked (caller should turn in place to inspect a new
    direction before moving).
    """
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    obs_rel = None
    if obstacle_pts is not None and len(obstacle_pts) > 0:
        obs_rel = obstacle_pts[:, :2] - np.array([rx, ry], dtype=np.float32)
    free_rel = None
    if free_pts is not None and len(free_pts) > 0:
        free_rel = free_pts[:, :2] - np.array([rx, ry], dtype=np.float32)

    best = None
    best_score = -1e9
    for deg in range(-max_fov_deg, max_fov_deg + 1, 15):
        alpha = math.radians(deg)
        theta = _norm_angle(robot_yaw + alpha)
        c, s = math.cos(-theta), math.sin(-theta)

        clear_dist = max_dist_m
        if obs_rel is not None:
            along = c * obs_rel[:, 0] - s * obs_rel[:, 1]
            lat = s * obs_rel[:, 0] + c * obs_rel[:, 1]
            hits = along[
                (along >= 0.25)
                & (along <= max_dist_m + OBS_STANDOFF_M)
                & (np.abs(lat) <= CORRIDOR_HALF_WIDTH_M)
            ]
            if len(hits) > 0:
                clear_dist = min(clear_dist, max(0.0, float(np.min(hits)) - OBS_STANDOFF_M))

        if clear_dist < min_dist_m:
            continue

        free_bonus = 0.0
        if free_rel is not None:
            fa = c * free_rel[:, 0] - s * free_rel[:, 1]
            fl = s * free_rel[:, 0] + c * free_rel[:, 1]
            in_corridor = (fa >= 0.45) & (fa <= clear_dist) & (np.abs(fl) <= CORRIDOR_HALF_WIDTH_M)
            fa_corr = fa[in_corridor]
            # Cap clear_dist to contiguous confirmed_free ground bins so blind voids never look open.
            verified_dist = 0.45
            d_edge = 0.45
            while d_edge + 1e-6 < clear_dist:
                d_next = min(clear_dist, d_edge + FREE_BIN_STEP_M)
                in_bin = fa_corr[(fa_corr >= d_edge) & (fa_corr < d_next)]
                if len(in_bin) < MIN_FREE_PTS_PER_BIN:
                    break
                verified_dist = min(d_next, float(np.max(in_bin)))
                d_edge = d_next
            clear_dist = min(clear_dist, verified_dist)
            if clear_dist < min_dist_m:
                continue
            free_bonus = min(1.5, int(np.count_nonzero(fa_corr <= clear_dist)) * 0.02)

        tx = rx + clear_dist * math.cos(theta)
        ty = ry + clear_dist * math.sin(theta)
        revisit_penalty = 0.0
        for vx, vy in visited:
            d_vis = math.hypot(tx - vx, ty - vy)
            if d_vis < 1.8:
                revisit_penalty += (1.8 - d_vis) * 1.2

        # Prefer longer clear forward paths (>= 2 m for BTC double-lock) and unvisited areas.
        turn_penalty = 0.45 * abs(alpha)
        score = clear_dist * 1.5 + free_bonus - turn_penalty - revisit_penalty
        if score > best_score:
            best_score = score
            best = (tx, ty, theta, clear_dist)

    return best


def choose_turn_direction(
    robot_xy: tuple[float, float],
    robot_yaw: float,
    obstacle_pts: np.ndarray | None,
    free_pts: np.ndarray | None,
    preferred_sign: float = 1.0,
) -> float:
    """Pick +1.0 (turn left) or -1.0 (turn right) when the forward sector is blocked."""
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    c, s = math.cos(-robot_yaw), math.sin(-robot_yaw)
    score_left = 0.0
    score_right = 0.0
    if free_pts is not None and len(free_pts) > 0:
        rel = free_pts[:, :2] - np.array([rx, ry], dtype=np.float32)
        fx = c * rel[:, 0] - s * rel[:, 1]
        fy = s * rel[:, 0] + c * rel[:, 1]
        near = (np.hypot(fx, fy) >= 0.5) & (np.hypot(fx, fy) <= 3.5)
        score_left += float(np.count_nonzero(near & (fy > 0.3))) * 0.05
        score_right += float(np.count_nonzero(near & (fy < -0.3))) * 0.05
    if obstacle_pts is not None and len(obstacle_pts) > 0:
        rel = obstacle_pts[:, :2] - np.array([rx, ry], dtype=np.float32)
        fx = c * rel[:, 0] - s * rel[:, 1]
        fy = s * rel[:, 0] + c * rel[:, 1]
        near = (np.hypot(fx, fy) >= 0.4) & (np.hypot(fx, fy) <= 2.2)
        score_left -= float(np.count_nonzero(near & (fy > 0.25))) * 0.10
        score_right -= float(np.count_nonzero(near & (fy < -0.25))) * 0.10
    if abs(score_left - score_right) < 0.2:
        return 1.0 if preferred_sign >= 0 else -1.0
    return 1.0 if score_left > score_right else -1.0


class AutoRelocalizer:
    def __init__(self, root: Path, bridge, workflow, *, field=None, allow_motion: bool = True):
        self.root = Path(root)
        self.bridge = bridge
        self.workflow = workflow
        self.field = field
        self.allow_motion = allow_motion
        self.node = bridge.node
        self.lock = threading.Lock()
        self.run_lock = threading.Lock()
        self.cancel_event = threading.Event()
        self._external_cancel = None
        self._active_goal_handle = None
        self.active = False
        self.stage = "idle"
        self.message = ""
        self.started_at = 0.0
        self.last_result = None

        # Live nav_odom state & 2.5D traversability clouds (exact same topics used by Nav2)
        self._data_lock = threading.Lock()
        self._latest_nav_odom = None       # (monotonic_ts, (x, y), yaw)
        self._latest_free = None           # (monotonic_ts, Nx3 float32)
        self._latest_persistent = None     # (monotonic_ts, Nx3 float32)
        self._latest_dynamic = None        # (monotonic_ts, Nx3 float32)
        self._latest_base = None           # (monotonic_ts, BaseState)

        self.cmd_pub = self.node.create_publisher(Twist, CMD_VEL_TOPIC, 10)
        self.follow_path_cli = ActionClient(self.node, FollowPath, "/follow_path")
        self.arm_cli = self.node.create_client(Trigger, "/lite3_base_bridge/arm")
        self.disarm_cli = self.node.create_client(Trigger, "/lite3_base_bridge/disarm")

        self.node.create_subscription(Odometry, "/navigation/odom", self._on_nav_odom, 10)
        self.node.create_subscription(
            PointCloud2, "/navigation/traversability/confirmed_free",
            lambda m: self._on_trav_cloud("free", m), qos_profile_sensor_data,
        )
        self.node.create_subscription(
            PointCloud2, "/navigation/traversability/persistent_obstacles",
            lambda m: self._on_trav_cloud("persistent", m), qos_profile_sensor_data,
        )
        self.node.create_subscription(
            PointCloud2, "/navigation/traversability/dynamic_obstacles",
            lambda m: self._on_trav_cloud("dynamic", m), qos_profile_sensor_data,
        )
        try:
            from dog_nav_interfaces.msg import BaseState
            self.node.create_subscription(BaseState, "/dog/base_state", self._on_base, 10)
        except Exception:
            pass

    def _on_nav_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        try:
            yaw = float(Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("ZYX")[0])
            with self._data_lock:
                self._latest_nav_odom = (time.monotonic(), (float(p.x), float(p.y)), yaw)
        except Exception:
            pass

    def _on_trav_cloud(self, kind: str, msg: PointCloud2) -> None:
        # Decode only while relocalization is actively running so idle CPU overhead is zero.
        if not self.active:
            return
        try:
            pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True).reshape(-1, 3)
            arr = pts.astype(np.float32, copy=False)
            now = time.monotonic()
            with self._data_lock:
                if kind == "free":
                    self._latest_free = (now, arr)
                elif kind == "persistent":
                    self._latest_persistent = (now, arr)
                elif kind == "dynamic":
                    self._latest_dynamic = (now, arr)
        except Exception:
            pass

    def _on_base(self, msg) -> None:
        with self._data_lock:
            self._latest_base = (time.monotonic(), msg)

    def is_active(self) -> bool:
        with self.lock:
            return self.active

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "active": self.active,
                "stage": self.stage,
                "message": self.message,
                "allow_motion": self.allow_motion,
                "last_result": self.last_result,
            }

    def _cancel_active_goal(self) -> None:
        with self.lock:
            gh = self._active_goal_handle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass

    def cancel(self, reason: str = "用户取消了自动重定位。") -> dict:
        with self.lock:
            was_active = self.active
            if was_active:
                self.message = reason
        self.cancel_event.set()
        if was_active:
            self._cancel_active_goal()
            self._publish_zero(4)
            try:
                self._call_ros(self.disarm_cli, Trigger.Request(), 1.0)
            except Exception:
                pass
        return {"canceled": was_active, "message": reason if was_active else "当前没有正在进行的自动重定位。"}

    def _set_stage(self, stage: str, message: str, progress_cb=None) -> None:
        with self.lock:
            self.stage = stage
            self.message = message
        if progress_cb:
            try:
                progress_cb(message)
            except Exception:
                pass

    def is_localized(self) -> bool:
        """True once BTC Stage A Double-Lock confirms STAGE_B_TRACKING (OK + valid TF pose)."""
        snap = self.bridge.snapshot()
        loc = snap.get("localization") or {}
        return loc.get("navigation_state") == "OK" and bool(snap.get("current_pose"))

    def is_nav_ready(self) -> bool:
        """True once full Nav2 lifecycle stack is active and nav_executive sees localization OK."""
        if self.field is None:
            return True
        f = self.field.snapshot()
        if not f.get("stack_ready"):
            return False
        robot = getattr(self.field, "robot", None)
        if robot is not None:
            if getattr(robot, "localization_state", None) not in (None, "", "OK"):
                return False
            if getattr(robot, "has_pose", True) is False:
                return False
        return True

    def wait_nav_ready(self, timeout_s: float = NAV_READY_TIMEOUT_S, progress_cb=None, external_cancel=None) -> str:
        """Wait for full Nav2 lifecycle activation without moving the robot.

        Returns 'ready' | 'canceled' | 'lost' | 'timeout'.
        """
        prev_ext = self._external_cancel
        if not self.is_active():
            self.cancel_event.clear()
        if external_cancel is not None:
            self._external_cancel = external_cancel
        try:
            if self.is_nav_ready():
                return "ready"
            self._set_stage("activating_nav", "BTC 定位已锁定，正在等待 Nav2 导航栈激活…", progress_cb)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if self._is_canceled():
                    return "canceled"
                if not self.is_localized():
                    return "lost"
                if self.is_nav_ready():
                    return "ready"
                time.sleep(0.1)
            return "ready" if self.is_nav_ready() else "timeout"
        finally:
            self._external_cancel = prev_ext

    def _btc_progress_suffix(self) -> str:
        snap = self.bridge.snapshot()
        travel = snap.get("travel_m")
        hits = snap.get("double_lock_hits")
        parts = []
        if isinstance(travel, (int, float)) and travel > 0.05:
            parts.append(f"BTC 已累计 {travel:.1f} m")
        if isinstance(hits, int) and hits > 0:
            parts.append(f"双锁 {hits}/2")
        return f"（{'，'.join(parts)}）" if parts else ""

    def _call_ros(self, client, req, timeout_s: float = 2.0):
        if not client.wait_for_service(timeout_sec=min(1.5, timeout_s)):
            return None
        fut = client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            return None
        try:
            return fut.result()
        except Exception:
            return None

    def _wait_future(self, fut, timeout_s: float):
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if done.wait(0.05):
                try:
                    return fut.result()
                except Exception:
                    return None
            if self._is_canceled():
                return None
        return None

    def _publish_zero(self, repeats: int = 4) -> None:
        msg = Twist()
        for _ in range(repeats):
            self.cmd_pub.publish(msg)
            time.sleep(0.03)

    def _is_canceled(self) -> bool:
        return self.cancel_event.is_set() or (self._external_cancel is not None and self._external_cancel.is_set())

    def _sleep_watching(self, duration_s: float) -> str:
        """Sleep up to duration_s, returning 'localized' | 'canceled' | 'timeout'."""
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            if self._is_canceled():
                return "canceled"
            if self.is_localized():
                return "localized"
            time.sleep(0.08)
        return "localized" if self.is_localized() else "timeout"

    def _arm_base(self) -> None:
        if not self.arm_cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("底盘控制服务 /lite3_base_bridge/arm 未连接，请检查机器人状态。")
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            if self._is_canceled():
                raise InterruptedError("重定位已取消。")
            with self._data_lock:
                base = self._latest_base
            if base is not None and time.monotonic() - base[0] <= 1.0 and base[1].connected:
                if not base[1].ready:
                    raise RuntimeError(
                        f"机器狗当前未处于可自主行走站立状态（basic_state={base[1].basic_state}），请先站立并切到可接管状态。"
                    )
                res = self._call_ros(self.arm_cli, Trigger.Request(), 2.0)
                if res and res.success:
                    return
            time.sleep(0.1)
        raise RuntimeError("等待底盘就绪或授权超时，请检查机器狗站立与遥控器状态。")

    def _stop_and_disarm(self) -> None:
        self._cancel_active_goal()
        with self.lock:
            self._active_goal_handle = None
        self._publish_zero(5)
        try:
            self._call_ros(self.disarm_cli, Trigger.Request(), 1.5)
        except Exception:
            pass

    def _base_healthy(self) -> tuple[bool, str]:
        with self._data_lock:
            base = self._latest_base
        if base is None or time.monotonic() - base[0] > 0.8:
            return False, "底盘状态反馈超时"
        st = base[1]
        if st.fault:
            return False, f"底盘触发安全保护（{st.fault}）"
        if not st.ready:
            return False, "检测到遥控器接管或底盘退出站立状态"
        return True, ""

    def _wait_local_nav_ready(self, timeout_s: float = LOCAL_NAV_READY_TIMEOUT_S) -> bool:
        """Wait for /follow_path (Nav2 controller_server) and fresh /navigation/odom."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._is_canceled():
                return False
            with self._data_lock:
                odom = self._latest_nav_odom
            odom_ok = odom is not None and (time.monotonic() - odom[0] <= 1.0)
            if odom_ok and self.follow_path_cli.server_is_ready():
                return True
            time.sleep(0.1)
        return False

    def _get_traversability_clouds(self) -> tuple[np.ndarray | None, np.ndarray | None]:
        """Return (combined_obstacles_Nx3, confirmed_free_Nx3) from live 2.5D traversability."""
        now = time.monotonic()
        with self._data_lock:
            free = self._latest_free
            pers = self._latest_persistent
            dyn = self._latest_dynamic
        obs_list = []
        if pers is not None and now - pers[0] <= 2.5 and len(pers[1]) > 0:
            obs_list.append(pers[1])
        if dyn is not None and now - dyn[0] <= 1.5 and len(dyn[1]) > 0:
            obs_list.append(dyn[1])
        obs_pts = np.vstack(obs_list) if obs_list else None
        free_pts = free[1] if (free is not None and now - free[0] <= 2.5 and len(free[1]) > 0) else None
        return obs_pts, free_pts

    def _rotate_in_place(self, delta_rad: float, timeout_s: float = 6.0) -> str:
        """Pure in-place yaw turn (vx=0, vy=0) so forward camera + LiDAR inspect a new sector before walking."""
        with self._data_lock:
            odom = self._latest_nav_odom
        if odom is None:
            return "fault:缺少 /navigation/odom 反馈"
        prev_yaw = odom[2]
        accumulated = 0.0
        sign = 1.0 if delta_rad >= 0 else -1.0
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._is_canceled():
                self._publish_zero(4)
                return "canceled"
            if self.is_localized():
                self._publish_zero(4)
                return "localized"
            ok, reason = self._base_healthy()
            if not ok:
                self._publish_zero(4)
                return f"fault:{reason}"
            with self._data_lock:
                cur_odom = self._latest_nav_odom
            if cur_odom is None or time.monotonic() - cur_odom[0] > 1.0:
                self._publish_zero(4)
                return "fault:缺少 /navigation/odom 反馈"
            cur_yaw = cur_odom[2]
            accumulated += _norm_angle(cur_yaw - prev_yaw)
            prev_yaw = cur_yaw
            remaining = abs(delta_rad) - abs(accumulated)
            if remaining <= 0.10:
                break
            tw = Twist()
            tw.angular.z = sign * min(TURN_WZ, max(0.38, remaining * 1.2))
            self.cmd_pub.publish(tw)
            time.sleep(0.05)
        self._publish_zero(4)
        return "done"

    def _build_local_path(self, start_xy: tuple[float, float], target_xy: tuple[float, float], heading: float) -> NavPath:
        sx, sy = start_xy
        tx, ty = target_xy
        dist = math.hypot(tx - sx, ty - sy)
        steps = max(2, int(math.ceil(dist / PATH_SPACING_M)))
        stamp = self.node.get_clock().now().to_msg()
        path = NavPath()
        path.header.stamp = stamp
        path.header.frame_id = "nav_odom"
        qz = math.sin(heading * 0.5)
        qw = math.cos(heading * 0.5)
        for i in range(steps + 1):
            frac = i / steps
            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = "nav_odom"
            ps.pose.position.x = sx + (tx - sx) * frac
            ps.pose.position.y = sy + (ty - sy) * frac
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            path.poses.append(ps)
        return path

    def _follow_local_path(self, path: NavPath, timeout_s: float = 18.0) -> tuple[str, float]:
        """Execute a forward-FoV local path via Nav2 controller_server (/follow_path).

        Returns ('localized' | 'done' | 'aborted' | 'canceled' | 'fault:<msg>', moved_m).
        """
        with self._data_lock:
            odom = self._latest_nav_odom
        if odom is None:
            return "fault:缺少 /navigation/odom 反馈", 0.0
        start_xy = odom[1]
        moved = 0.0

        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "general_goal_checker"

        send_fut = self.follow_path_cli.send_goal_async(goal)
        goal_handle = self._wait_future(send_fut, 2.0)
        if self._is_canceled():
            def _cancel_late(f):
                try:
                    gh = f.result()
                    if gh is not None and gh.accepted:
                        gh.cancel_goal_async()
                except Exception:
                    pass
            send_fut.add_done_callback(_cancel_late)
            return "canceled", 0.0
        if goal_handle is None or not goal_handle.accepted:
            return "aborted", 0.0

        with self.lock:
            self._active_goal_handle = goal_handle
        res_fut = goal_handle.get_result_async()
        done_ev = threading.Event()
        res_fut.add_done_callback(lambda _: done_ev.set())

        deadline = time.monotonic() + timeout_s
        try:
            while time.monotonic() < deadline:
                with self._data_lock:
                    cur_odom = self._latest_nav_odom
                if cur_odom is not None:
                    moved = math.hypot(cur_odom[1][0] - start_xy[0], cur_odom[1][1] - start_xy[1])

                if self._is_canceled():
                    goal_handle.cancel_goal_async()
                    return "canceled", moved
                if self.is_localized():
                    goal_handle.cancel_goal_async()
                    return "localized", moved
                ok, reason = self._base_healthy()
                if not ok:
                    goal_handle.cancel_goal_async()
                    return f"fault:{reason}", moved
                if done_ev.wait(0.05):
                    try:
                        wrapped = res_fut.result()
                        status = wrapped.status
                    except Exception:
                        status = GoalStatus.STATUS_ABORTED
                    if self.is_localized():
                        return "localized", moved
                    if status == GoalStatus.STATUS_SUCCEEDED:
                        return "done", moved
                    return "aborted", moved

            goal_handle.cancel_goal_async()
            return "aborted", moved
        finally:
            with self.lock:
                if self._active_goal_handle is goal_handle:
                    self._active_goal_handle = None

    def run(
        self,
        *,
        force_reset: bool = False,
        wait_nav_ready: bool = True,
        progress_cb=None,
        announce: bool = False,
        start_announce: str | None = None,
        success_announce: str | None = None,
        external_cancel=None,
    ) -> dict:
        """Run BTC cold-start auto-relocalization using the normal Nav2 local controller."""
        if not self.run_lock.acquire(blocking=False):
            return {"success": False, "localized": False, "nav_ready": False, "error": "自动重定位正在进行中，请稍候或先取消。"}
        self.cancel_event.clear()
        self._external_cancel = external_cancel
        try:
            state = self.workflow.snapshot()
            if state.get("mode") != "localization" or state.get("phase") != "ready":
                return {
                    "success": False,
                    "localized": False,
                    "nav_ready": False,
                    "error": "尚未加载导航地图，请先在地图库选择地图并点击「加载地图」。",
                }
            inp_phase = (state.get("inputs") or {}).get("phase")
            if inp_phase not in ("running", "external"):
                return {
                    "success": False,
                    "localized": False,
                    "nav_ready": False,
                    "error": "传感器输入尚未就绪，无法执行自动重定位。",
                }

            if self.is_localized() and not force_reset:
                nav_ready = self.is_nav_ready()
                if wait_nav_ready and not nav_ready:
                    w = self.wait_nav_ready(NAV_READY_TIMEOUT_S, progress_cb=progress_cb, external_cancel=external_cancel)
                    if w == "canceled":
                        return self._finish(False, "canceled", "已取消自动重定位。", False, nav_ready=False)
                    nav_ready = self.is_nav_ready()
                return {
                    "success": True,
                    "localized": True,
                    "nav_ready": nav_ready,
                    "stage": "already_localized",
                    "message": "当前已经完成定位，可以直接告诉我目的地。",
                }

            if force_reset:
                # Reset BTC directly via /localization/clear without revoking nav_enabled.
                self._set_stage("resetting", "正在重置 BTC 定位并重新搜索…", progress_cb)
                self.bridge.clear_localization()
                t_reset = time.monotonic()
                while time.monotonic() - t_reset < 2.5:
                    if not self.is_localized():
                        break
                    time.sleep(0.1)

            self.cancel_event.clear()
            with self.lock:
                self.active = True
                self.started_at = time.monotonic()
                self.stage = "starting"
                self.message = "正在启动 BTC 自动重定位…"

            if announce:
                _announce_voice(start_announce or "开始自动重定位，我会按正常导航避障规则移动寻找位置。")

            t_start = time.monotonic()
            total_dist = 0.0
            locked = False

            if not locked:
                if not self.allow_motion:
                    return self._finish(
                        False, "motion_disabled",
                        "当前尚未锁定地图位置，且未开启自主运动重定位权限，请手动移动机器狗至少 2 米完成 BTC 定位。",
                        False, nav_ready=False,
                    )

                # Drive forward-FoV legs via Nav2 controller_server (/follow_path) + local_costmap + velocity_smoother.
                try:
                    self._set_stage("waiting_controller", "正在等待局部导航控制器就绪…", progress_cb)
                    if not self._wait_local_nav_ready(LOCAL_NAV_READY_TIMEOUT_S):
                        if self._is_canceled():
                            return self._finish(False, "canceled", "已停止自动重定位。", False, nav_ready=False)
                        return self._finish(
                            False, "controller_unavailable",
                            "局部导航控制器（Nav2 FollowPath）尚未就绪，暂无法自主移动定位。",
                            announce, nav_ready=False,
                        )

                    self._set_stage("arming_base", "正在接入底盘控制…", progress_cb)
                    self._arm_base()

                    visited: list[tuple[float, float]] = []
                    leg = 0
                    consecutive_turns = 0
                    turn_sign = 1.0
                    while leg < MAX_EXPLORE_LEGS:
                        if self._is_canceled():
                            return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                        if self.is_localized():
                            locked = True
                            break
                        if time.monotonic() - t_start > MAX_TOTAL_TIME_S:
                            return self._finish(
                                False, "timeout",
                                "自动重定位超时，已安全停车，请用遥控器移至特征明显区域后重试。",
                                announce, nav_ready=False, travel_m=total_dist,
                            )
                        if total_dist >= MAX_TOTAL_DIST_M:
                            break

                        with self._data_lock:
                            odom = self._latest_nav_odom
                        if odom is None or time.monotonic() - odom[0] > 1.0:
                            return self._finish(
                                False, "no_odom",
                                "缺少有效里程计反馈，已停止自动重定位并解除底盘控制。",
                                announce, nav_ready=False, travel_m=total_dist,
                            )

                        rxy, ryaw = odom[1], odom[2]
                        obs_pts, free_pts = self._get_traversability_clouds()
                        remaining_budget = max(MIN_LEG_DIST_M, min(LEG_TARGET_M, MAX_TOTAL_DIST_M - total_dist))
                        choice = choose_local_target(
                            rxy, ryaw, obs_pts, free_pts, visited,
                            max_dist_m=remaining_budget,
                            min_dist_m=MIN_LEG_DIST_M,
                        )
                        if choice is None:
                            if consecutive_turns >= MAX_CONSECUTIVE_TURNS:
                                return self._finish(
                                    False, "blocked",
                                    "环视四周暂无可通行开阔方向，已安全停车，请用遥控器移至开阔区域后重试。",
                                    announce, nav_ready=False, travel_m=total_dist,
                                )
                            if consecutive_turns == 0:
                                turn_sign = choose_turn_direction(rxy, ryaw, obs_pts, free_pts, preferred_sign=turn_sign)
                            consecutive_turns += 1
                            self._set_stage(
                                "turn_to_inspect",
                                f"正前方视野受阻，正在原地转向观察新方向（第 {consecutive_turns}/{MAX_CONSECUTIVE_TURNS} 次）…",
                                progress_cb,
                            )
                            t_res = self._rotate_in_place(turn_sign * TURN_STEP_RAD)
                            if t_res == "localized":
                                locked = True
                                break
                            if t_res == "canceled":
                                return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                            if t_res.startswith("fault:"):
                                return self._finish(
                                    False, "safety_stop",
                                    f"自动重定位已暂停：{t_res[6:]}。",
                                    announce, nav_ready=False, travel_m=total_dist,
                                )
                            s_res = self._sleep_watching(TURN_SETTLE_S)
                            if s_res == "localized":
                                locked = True
                                break
                            if s_res == "canceled":
                                return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                            continue

                        consecutive_turns = 0
                        leg += 1
                        visited.append(rxy)
                        tx, ty, theta, leg_dist = choice
                        path = self._build_local_path(rxy, (tx, ty), theta)
                        self._set_stage(
                            "nav_relocalizing",
                            f"正在按导航避障规则向前移动寻找位置（第 {leg}/{MAX_EXPLORE_LEGS} 段，目标 {leg_dist:.1f} m）{self._btc_progress_suffix()}…",
                            progress_cb,
                        )
                        res_status, moved = self._follow_local_path(path)
                        total_dist += moved
                        if res_status == "localized":
                            locked = True
                            break
                        if res_status == "canceled":
                            return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                        if res_status.startswith("fault:"):
                            return self._finish(
                                False, "safety_stop",
                                f"自动重定位已暂停：{res_status[6:]}。",
                                announce, nav_ready=False, travel_m=total_dist,
                            )
                        # If Nav2 aborted (e.g., forward path blocked mid-leg), turn in place before trying next leg.
                        if res_status == "aborted" and moved < 0.5:
                            consecutive_turns += 1
                            with self._data_lock:
                                cur_odom = self._latest_nav_odom
                            if cur_odom is not None:
                                obs2, free2 = self._get_traversability_clouds()
                                turn_sign = choose_turn_direction(cur_odom[1], cur_odom[2], obs2, free2, preferred_sign=turn_sign)
                            t_res = self._rotate_in_place(turn_sign * TURN_STEP_RAD)
                            if t_res == "localized":
                                locked = True
                                break
                            if t_res == "canceled":
                                return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                            if t_res.startswith("fault:"):
                                return self._finish(
                                    False, "safety_stop",
                                    f"自动重定位已暂停：{t_res[6:]}。",
                                    announce, nav_ready=False, travel_m=total_dist,
                                )
                            s_res = self._sleep_watching(TURN_SETTLE_S)
                            if s_res == "localized":
                                locked = True
                                break
                            if s_res == "canceled":
                                return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                            continue

                        self._set_stage(
                            "btc_checking",
                            f"正在等待 BTC 双锁确认（第 {leg}/{MAX_EXPLORE_LEGS} 段结束）{self._btc_progress_suffix()}…",
                            progress_cb,
                        )
                        dwell = self._sleep_watching(LEG_DWELL_S)
                        if dwell == "localized":
                            locked = True
                            break
                        if dwell == "canceled":
                            return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                except InterruptedError:
                    return self._finish(False, "canceled", "已停止自动重定位并解除底盘控制。", False, nav_ready=False)
                except Exception as exc:
                    return self._finish(False, "error", f"自动重定位未能完成：{exc}", False, nav_ready=False)
                finally:
                    self._stop_and_disarm()

            if not locked:
                return self._finish(
                    False, "not_found",
                    f"已自主移动约 {total_dist:.1f} 米，但暂未匹配到地图，已安全停车，请用遥控器移至特征明显区域后重试。",
                    announce, nav_ready=False, travel_m=total_dist,
                )

            # Stage 2: BTC locked and chassis disarmed; wait for global Nav2 activation (planner/bt_navigator).
            nav_ready = self.is_nav_ready()
            if wait_nav_ready and not nav_ready:
                w_nav = self.wait_nav_ready(NAV_READY_TIMEOUT_S, progress_cb=progress_cb, external_cancel=external_cancel)
                if w_nav == "canceled":
                    return self._finish(False, "canceled", "定位已锁定，但后续任务已取消。", False, nav_ready=False, travel_m=total_dist)
                nav_ready = self.is_nav_ready()

            msg = success_announce or (
                "已找到当前位置，定位完成，可以开始导航了。"
                if nav_ready
                else "已找到当前位置，BTC 定位已锁定，正在激活全局导航栈，请稍候片刻。"
            )
            return self._finish(True, "btc_locked", msg, announce, nav_ready=nav_ready, travel_m=total_dist)
        finally:
            self._external_cancel = None
            with self.lock:
                self.active = False
            self.run_lock.release()

    def _finish(
        self,
        success: bool,
        stage: str,
        message: str,
        announce: bool,
        *,
        nav_ready: bool = False,
        travel_m: float = 0.0,
        detail: str = "",
    ) -> dict:
        result = {
            "success": success,
            "localized": success,
            "nav_ready": nav_ready,
            "stage": stage,
            "travel_m": round(float(travel_m), 2),
            "message": message,
        }
        if detail:
            result["detail"] = detail
        with self.lock:
            self.stage = "done" if success else stage
            self.message = message
            self.last_result = result
        if announce and message:
            _announce_voice(message)
        return result
