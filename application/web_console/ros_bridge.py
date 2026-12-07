"""Web-only ROS adapter: BTC localization/mapping telemetry, /map verification, traversability overlay, and planning."""

import json
import math
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class Bridge:
    def __init__(self, use_sim_time=False):
        self.lock = threading.Lock()
        self.context = (None, None, None, None)
        self.staging_dir = None
        self.generation = 0
        self.pose = None
        self.localization = None
        self.mapping_status = None
        self.static_map = None
        self.static_map_sub = None
        self.trav_clouds = {}
        self._last_odom_mono = None
        self.use_sim_time = use_sim_time

        self.ros_context = Context()
        rclpy.init(context=self.ros_context)
        self.node = rclpy.create_node("web_console", context=self.ros_context, parameter_overrides=[
            Parameter("use_sim_time", value=use_sim_time),
        ])

        # RELIABLE + VOLATILE matches both VOLATILE and TRANSIENT_LOCAL publishers in ROS 2 DDS.
        status_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.node.create_subscription(String, "/localization/state", self._health, status_qos)
        self.node.create_subscription(String, "/mapping/status", self._mapping_status, status_qos)
        self.node.create_subscription(PoseWithCovarianceStamped, "/localization/pose", self._pose, 10)
        self.node.create_subscription(Odometry, "/lio/odom", self._odom, 10)
        self.node.create_subscription(Odometry, "/odom", self._odom, 10)
        for key, topic in (
            ("free", "/navigation/traversability/confirmed_free"),
            ("persistent", "/navigation/traversability/persistent_obstacles"),
            ("dynamic", "/navigation/traversability/dynamic_obstacles"),
        ):
            self.node.create_subscription(
                PointCloud2, topic, lambda msg, k=key: self._trav(k, msg), qos_profile_sensor_data
            )

        self.mapping_finalizer = self.node.create_client(Trigger, "/mapping/finalize")
        self.localization_clear_client = self.node.create_client(Trigger, "/localization/clear")
        self.planner = ActionClient(self.node, ComputePathToPose, "/compute_path_to_pose")
        self.tf_buffer = Buffer(node=self.node)
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.executor = SingleThreadedExecutor(context=self.ros_context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def set_context(self, session_id, map_version, frame, mode, staging_dir=None):
        context = (session_id, map_version, frame, mode)
        staging_path = Path(staging_dir) if staging_dir else None
        with self.lock:
            if context == self.context and staging_path == self.staging_dir:
                return
            self.context = context
            self.staging_dir = staging_path
            self.generation += 1
            self.pose = None
            self.localization = None
            self.mapping_status = None
            self.static_map = None
            self.trav_clouds.clear()
            self.tf_buffer.clear()
            if self.static_map_sub is not None:
                self.node.destroy_subscription(self.static_map_sub)
                self.static_map_sub = None
            generation = self.generation
            if mode == "localization":
                self.static_map_sub = self.node.create_subscription(
                    OccupancyGrid, "/map", lambda msg: self._static_map(msg, generation),
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )

    def reset_static_map_watch(self):
        """Re-subscribe to /map before restarting map_server so a stale cached grid is never accepted."""
        with self.lock:
            self.static_map = None
            if self.static_map_sub is not None:
                self.node.destroy_subscription(self.static_map_sub)
                self.static_map_sub = None
            if self.context[3] == "localization":
                generation = self.generation
                self.static_map_sub = self.node.create_subscription(
                    OccupancyGrid, "/map", lambda msg: self._static_map(msg, generation),
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )

    def has_static_map(self, expected_frame=None):
        with self.lock:
            if self.static_map is None:
                return False
            if expected_frame and self.static_map.get("frame") != expected_frame:
                return False
            return self.static_map.get("width", 0) > 0 and self.static_map.get("height", 0) > 0

    def finalize_mapping(self, closing, process, log, timeout_s=60.0):
        deadline = time.monotonic() + float(timeout_s)
        while not self.mapping_finalizer.service_is_ready():
            if closing.wait(0.25) or process.poll() is not None:
                raise RuntimeError(f"建图封版服务在完成前已退出，候选目录已保留。日志：{log}")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"等待 /mapping/finalize 服务就绪超时（{timeout_s:.0f}s）。日志：{log}")
        pending = self.mapping_finalizer.call_async(Trigger.Request())
        completed = threading.Event()
        pending.add_done_callback(lambda _: completed.set())
        while not completed.wait(0.25):
            if closing.is_set() or process.poll() is not None:
                pending.cancel()
                raise RuntimeError(f"建图封版被中断，候选目录已保留。日志：{log}")
            if time.monotonic() >= deadline:
                pending.cancel()
                raise TimeoutError(f"调用 /mapping/finalize 超时（{timeout_s:.0f}s），候选目录已保留。日志：{log}")
        response = pending.result()
        if not response.success:
            raise RuntimeError(response.message or "建图封版返回失败。")
        return response.message

    def clear_localization(self, timeout_s=5.0):
        with self.lock:
            session, _, _, mode = self.context
            if not session or mode != "localization":
                raise RuntimeError("当前未处于定位会话，无法重新定位。")
        if not self.localization_clear_client.wait_for_service(timeout_sec=min(2.0, timeout_s)):
            raise RuntimeError("BTC 定位节点 /localization/clear 服务未连接。")
        pending = self.localization_clear_client.call_async(Trigger.Request())
        deadline = time.monotonic() + float(timeout_s)
        response = self._wait(pending, deadline)
        if not response.success:
            raise RuntimeError(response.message or "BTC 重新定位失败。")
        self.invalidate_pose()
        return response.message

    def _odom(self, _message):
        with self.lock:
            self._last_odom_mono = time.monotonic()

    def reset_odom_watch(self):
        with self.lock:
            self._last_odom_mono = None

    def odom_age_s(self):
        with self.lock:
            if self._last_odom_mono is None:
                return None
            return max(0.0, time.monotonic() - self._last_odom_mono)

    def invalidate_pose(self):
        with self.lock:
            self.pose = None
            self.localization = None
            self.tf_buffer.clear()

    def _read_live_preview_meta(self, staging_dir, frame):
        if staging_dir is None:
            return None
        meta_path = staging_dir / "live_preview.json"
        png_path = staging_dir / "live_preview.png"
        if not meta_path.is_file() or not png_path.is_file():
            return None
        try:
            raw = json.loads(meta_path.read_text(encoding="utf-8"))
            seq = int(raw["seq"])
            origin = [float(v) for v in raw["origin"]]
            resolution = float(raw["resolution"])
            width = int(raw["width"])
            height = int(raw["height"])
            if width <= 0 or height <= 0 or resolution <= 0 or len(origin) < 2:
                return None
            if len(origin) == 2:
                origin.append(0.0)
            return {
                "seq": seq,
                "origin": origin[:3],
                "resolution": resolution,
                "width": width,
                "height": height,
                "frame": frame or "map",
                "image": f"/api/v1/live-map.png?seq={seq}",
            }
        except (OSError, ValueError, TypeError, KeyError):
            return None

    def live_map_png(self, seq=None):
        with self.lock:
            staging_dir = self.staging_dir
            mode = self.context[3]
            frame = self.context[2]
        if mode != "mapping" or staging_dir is None:
            return None
        meta = self._read_live_preview_meta(staging_dir, frame)
        png_path = staging_dir / "live_preview.png"
        if not png_path.is_file():
            return None
        try:
            data = png_path.read_bytes()
        except OSError:
            return None
        if not data:
            return None
        return data, meta

    def snapshot(self):
        with self.lock:
            localization = dict(self.localization) if isinstance(self.localization, dict) else None
            mapping_status = dict(self.mapping_status) if isinstance(self.mapping_status, dict) else None
            mode = self.context[3]
            frame = self.context[2]
            staging_dir = self.staging_dir
            live_meta = self._read_live_preview_meta(staging_dir, frame) if mode == "mapping" else None

            current_pose = None
            building = (
                mode == "mapping"
                and (mapping_status is None or mapping_status.get("phase") != "continue_waiting_lock")
                and live_meta is not None
            )
            localized = localization is not None and localization.get("navigation_state") == "OK"
            if (building or localized) and frame:
                try:
                    transform = self.tf_buffer.lookup_transform(frame, "base_link", Time())
                except TransformException:
                    pass
                else:
                    stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
                    p = transform.transform.translation
                    current_pose = {
                        "x": p.x, "y": p.y, "yaw": yaw_of(transform.transform.rotation),
                        "frame": frame, "stamp": stamp,
                    }

            stage = None
            double_lock_hits = None
            travel_m = None
            ov30 = None
            rmse = None
            deg_lambda_min = None
            active_tiles = None
            if localization is not None:
                stage = localization.get("stage")
                double_lock_hits = localization.get("double_lock_hits")
                travel_m = localization.get("travel_m")
                ov30 = localization.get("ov30")
                rmse = localization.get("rmse")
                deg_lambda_min = localization.get("deg_lambda_min")
                active_tiles = localization.get("active_tiles")
            elif mapping_status is not None:
                stage = mapping_status.get("phase")
                double_lock_hits = mapping_status.get("double_lock_hits")
                travel_m = mapping_status.get("travel_m")

            return {
                "pose": self.pose,
                "current_pose": current_pose,
                "localization": localization,
                "stage": stage,
                "double_lock_hits": double_lock_hits,
                "travel_m": travel_m,
                "ov30": ov30,
                "rmse": rmse,
                "deg_lambda_min": deg_lambda_min,
                "active_tiles": active_tiles,
                "mapping_status": mapping_status,
                "live_map_meta": live_meta,
                "mapping_grid": live_meta,
                "static_map": self.static_map,
                "map_ready": self.static_map is not None,
            }

    def _static_map(self, message, generation):
        info = message.info
        if not info.width or not info.height:
            return
        with self.lock:
            if generation != self.generation or self.context[3] != "localization":
                return
            frame = message.header.frame_id or self.context[2]
            self.static_map = {
                "width": int(info.width),
                "height": int(info.height),
                "resolution": round(float(info.resolution), 4),
                "frame": frame,
                "received_at": time.time(),
            }

    def _health(self, message):
        try:
            report = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(report, dict):
            return
        with self.lock:
            session, _, _, mode = self.context
            if session and mode == "localization":
                self.localization = report
                if report.get("navigation_state") != "OK":
                    self.pose = None

    def _mapping_status(self, message):
        try:
            report = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(report, dict):
            return
        with self.lock:
            session, _, _, mode = self.context
            if session and mode == "mapping":
                self.mapping_status = report

    def _pose(self, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        with self.lock:
            session, _, frame, mode = self.context
            if session and mode == "localization" and message.header.frame_id == frame:
                pose = message.pose.pose
                self.pose = {
                    "x": pose.position.x, "y": pose.position.y, "yaw": yaw_of(pose.orientation),
                    "frame": frame, "stamp": stamp_ns / 1e9,
                }

    def _trav(self, key, message):
        with self.lock:
            self.trav_clouds[key] = (message, time.monotonic())

    def traversability_png(self, max_age_s=2.5, res=0.10):
        """Rasterize latest 2.5D traversability clouds into a compact map-frame BGRA PNG."""
        now = time.monotonic()
        with self.lock:
            frame = self.context[2]
            if not frame:
                return None
            items = {k: v[0] for k, v in self.trav_clouds.items() if now - v[1] <= max_age_s}
        if not items:
            return None

        clouds_map = {}
        tf_cache = {}
        for key, msg in items.items():
            pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y"), skip_nans=True)
            if pts.size == 0:
                clouds_map[key] = np.empty((0, 2), dtype=np.float64)
                continue
            pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
            src_frame = msg.header.frame_id or frame
            if src_frame == frame:
                clouds_map[key] = pts
                continue
            if src_frame not in tf_cache:
                try:
                    t = self.tf_buffer.lookup_transform(frame, src_frame, Time()).transform
                except TransformException:
                    tf_cache[src_frame] = None
                else:
                    yaw = yaw_of(t.rotation)
                    tf_cache[src_frame] = (
                        float(t.translation.x),
                        float(t.translation.y),
                        math.cos(yaw),
                        math.sin(yaw),
                    )
            tf_val = tf_cache[src_frame]
            if tf_val is None:
                continue
            tx, ty, c, s = tf_val
            xm = c * pts[:, 0] - s * pts[:, 1] + tx
            ym = s * pts[:, 0] + c * pts[:, 1] + ty
            clouds_map[key] = np.column_stack((xm, ym))

        non_empty = [arr for arr in clouds_map.values() if len(arr) > 0]
        if not non_empty:
            return None
        all_xy = np.vstack(non_empty)
        ix0 = int(math.floor(float(all_xy[:, 0].min()) / res))
        iy0 = int(math.floor(float(all_xy[:, 1].min()) / res))
        ix1 = int(math.floor(float(all_xy[:, 0].max()) / res))
        iy1 = int(math.floor(float(all_xy[:, 1].max()) / res))
        w = min(max(1, ix1 - ix0 + 1), 320)
        h = min(max(1, iy1 - iy0 + 1), 320)
        ox = ix0 * res
        oy = iy0 * res

        img = np.zeros((h, w, 4), dtype=np.uint8)
        palette = (
            ("free", (90, 200, 60, 115)),        # semi-transparent green (BGRA)
            ("dynamic", (35, 155, 245, 225)),    # orange (BGRA)
            ("persistent", (45, 45, 230, 225)),  # red (BGRA)
        )
        counts = {}
        for key, color in palette:
            arr = clouds_map.get(key)
            counts[key] = int(len(arr)) if arr is not None else 0
            if arr is None or len(arr) == 0:
                continue
            col = np.floor((arr[:, 0] - ox) / res).astype(np.int32)
            row = (h - 1) - np.floor((arr[:, 1] - oy) / res).astype(np.int32)
            ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)
            img[row[ok], col[ok]] = color

        ok, buf = cv2.imencode(".png", img)
        if not ok:
            return None
        meta = {
            "ox": round(ox, 4), "oy": round(oy, 4), "res": res, "w": w, "h": h,
            "frame": frame, "free": counts["free"], "persistent": counts["persistent"], "dynamic": counts["dynamic"],
        }
        return buf.tobytes(), meta

    def plan(self, start, goal, frame):
        with self.lock:
            generation = self.generation
            if not self.context[0] or frame != self.context[2]:
                raise RuntimeError("当前地图坐标系已变更。")
        if not self.planner.wait_for_server(timeout_sec=2):
            raise RuntimeError("Nav2 路径规划器尚未就绪（请等待定位对齐后自动激活）。")
        request = ComputePathToPose.Goal()
        request.planner_id = "GridBased"
        request.use_start = True
        for field, point in (("start", start), ("goal", goal)):
            pose = PoseStamped()
            pose.header.frame_id = frame
            pose.header.stamp = self.node.get_clock().now().to_msg()
            pose.pose.position.x = float(point["x"])
            pose.pose.position.y = float(point["y"])
            yaw = point.get("yaw", 0.0)
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            setattr(request, field, pose)

        deadline = time.monotonic() + 12
        with self.lock:
            if generation != self.generation:
                raise RuntimeError("规划期间会话或地图发生变化。")
            pending = self.planner.send_goal_async(request)
        handle = self._wait(pending, deadline)
        if not handle.accepted:
            raise RuntimeError("Nav2 拒绝了路径规划请求。")
        try:
            wrapped = self._wait(handle.get_result_async(), deadline)
        except TimeoutError:
            handle.cancel_goal_async()
            raise
        result = wrapped.result
        with self.lock:
            if generation != self.generation:
                raise RuntimeError("规划期间会话或地图发生变化。")
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or result.error_code or not result.path.poses:
            raise RuntimeError(f"Nav2 未找到路径：{result.error_msg or result.error_code}。")
        if result.path.header.frame_id != frame:
            raise RuntimeError("Nav2 返回的路径坐标系与当前地图不一致。")
        path = [[pose.pose.position.x, pose.pose.position.y] for pose in result.path.poses]
        return {"path": path, "distance_m": sum(math.dist(a, b) for a, b in zip(path, path[1:]))}

    @staticmethod
    def _wait(future, deadline):
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(max(0, deadline - time.monotonic())):
            raise TimeoutError("ROS 服务或动作请求超时。")
        return future.result()

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.planner.destroy()
        self.node.destroy_node()
        self.ros_context.try_shutdown()
