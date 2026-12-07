"""Live ROS 2 node for 2.5D rolling dual-sensor traversability mapping (v5).

Fuses LiDAR and aligned RGB-D depth into a 10 m x 10 m (0.10 m) rolling grid
in ``nav_odom`` XY + gravity-leveled Z using event-driven immediate processing
and publication for minimal perception-to-Nav2 latency.
"""
from __future__ import annotations

import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Transform
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from outdoor_navigation.planar_geometry import yaw as rotation_yaw
from outdoor_navigation.planar_navigation import rot, vector
from outdoor_navigation.terrain_fusion import depth_metres, project_depth, validate_depth
from outdoor_navigation.traversability_25d_core import Traversability25DGrid


def transform_to_hybrid(
    points: np.ndarray,
    map_rotation,
    map_translation: np.ndarray,
    nav_rotation,
    nav_translation: np.ndarray,
    odom_rotation=None,
    odom_translation: np.ndarray | None = None,
) -> np.ndarray:
    """Transform sensor points into nav_odom XY + continuous gravity-leveled odom Z."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(pts) == 0:
        return np.empty((0, 3), dtype=np.float64)
    p_map = pts @ map_rotation.as_matrix().T + map_translation
    xy_nav = (p_map - nav_translation) @ nav_rotation.inv().as_matrix()[:2, :].T
    out = np.empty_like(p_map)
    out[:, :2] = xy_nav
    if odom_rotation is not None and odom_translation is not None:
        rz = odom_rotation.as_matrix()[2, :]
        out[:, 2] = pts @ rz + float(odom_translation[2])
    else:
        out[:, 2] = p_map[:, 2]
    return out


class LocalTraversability25D(Node):
    """Event-driven ROS 2 wrapper around Traversability25DGrid (v5)."""

    def __init__(self) -> None:
        super().__init__('local_traversability_25d')

        # v5 10 m x 10 m @ 0.10 m dual-sensor 4-state parameters
        grid_size_m = float(self.declare_parameter('grid_size_m', 10.0).value)
        resolution = float(self.declare_parameter('resolution', 0.10).value)
        max_slope_deg = float(self.declare_parameter('max_slope_deg', 22.0).value)
        slope_window_radius = int(self.declare_parameter('slope_window_radius', 1).value)
        slope_min_cells = int(self.declare_parameter('slope_min_cells', 5).value)
        step_height_m = float(self.declare_parameter('step_height_m', 0.10).value)
        dyn_min_z = float(self.declare_parameter('dyn_min_z', 0.15).value)
        dyn_max_z = float(self.declare_parameter('dyn_max_z', 0.70).value)
        dyn_min_points = int(self.declare_parameter('dyn_min_points', 3).value)
        dyn_ttl_s = float(self.declare_parameter('dyn_ttl_s', 0.50).value)
        rgbd_dyn_promote_s = float(self.declare_parameter('rgbd_dyn_promote_s', 2.0).value)
        ground_confirm_frames = int(self.declare_parameter('ground_confirm_frames', 2).value)
        obstacle_confirm_frames = int(self.declare_parameter('obstacle_confirm_frames', 2).value)
        obs_confirm_ttl_s = float(self.declare_parameter('obs_confirm_ttl_s', 0.35).value)
        lidar_verify_el_deg = float(self.declare_parameter('lidar_verify_el_deg', -2.0).value)
        sphere_bin_deg = float(self.declare_parameter('sphere_bin_deg', 1.5).value)
        lidar_match_tol_m = float(self.declare_parameter('lidar_match_tol_m', 0.30).value)
        lidar_fresh_ttl_s = float(self.declare_parameter('lidar_fresh_ttl_s', 0.50).value)
        lidar_range_min = float(self.declare_parameter('lidar_range_min', 0.45).value)
        lidar_range_max = float(self.declare_parameter('lidar_range_max', 8.0).value)
        rgbd_range_min = float(self.declare_parameter('rgbd_range_min', 0.25).value)
        rgbd_range_max = float(self.declare_parameter('rgbd_range_max', 4.2).value)
        ground_alpha = float(self.declare_parameter('ground_alpha', 0.35).value)
        max_ground_spread_m = float(self.declare_parameter('max_ground_spread_m', 0.08).value)
        nominal_lidar_height_m = float(self.declare_parameter('nominal_lidar_height_m', 0.44).value)
        body_front_m = float(self.declare_parameter('body_front_m', 0.26).value)
        body_rear_m = float(self.declare_parameter('body_rear_m', 0.48).value)
        body_half_width_m = float(self.declare_parameter('body_half_width_m', 0.24).value)

        # I/O and event-driven low-latency timing parameters
        self.depth_stride = int(self.declare_parameter('depth_stride', 2).value)
        self.lidar_frame = str(self.declare_parameter('lidar_frame', 'lidar').value)
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self.odom_frame = str(self.declare_parameter('odom_frame', 'odom').value)
        self.nav_odom_frame = str(self.declare_parameter('nav_odom_frame', 'nav_odom').value)
        self.nav_base_frame = str(self.declare_parameter('nav_base_frame', 'nav_base').value)
        self.tf_pending_timeout_s = float(self.declare_parameter('tf_pending_timeout_s', 0.5).value)
        self.max_tf_extrap_s = float(self.declare_parameter('max_tf_extrap_s', 0.15).value)
        max_publish_rate_hz = float(self.declare_parameter('max_publish_rate_hz', 25.0).value)
        self._min_pub_interval_s = 1.0 / max(max_publish_rate_hz, 1.0)
        self._last_pub_mono = 0.0

        lidar_topic = str(self.declare_parameter('lidar_topic', '/sensors/lidar/points').value)
        depth_topic = str(
            self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw').value
        )
        info_topic = str(self.declare_parameter('camera_info_topic', '/camera/color/camera_info').value)

        self.grid = Traversability25DGrid(
            grid_size_m=grid_size_m,
            resolution=resolution,
            lidar_range_min=lidar_range_min,
            lidar_range_max=lidar_range_max,
            rgbd_range_min=rgbd_range_min,
            rgbd_range_max=rgbd_range_max,
            body_front_m=body_front_m,
            body_rear_m=body_rear_m,
            body_half_width_m=body_half_width_m,
            lidar_verify_el_deg=lidar_verify_el_deg,
            sphere_bin_deg=sphere_bin_deg,
            lidar_match_tol_m=lidar_match_tol_m,
            lidar_fresh_ttl_s=lidar_fresh_ttl_s,
            nominal_lidar_height_m=nominal_lidar_height_m,
            ground_alpha=ground_alpha,
            ground_confirm_frames=ground_confirm_frames,
            obstacle_confirm_frames=obstacle_confirm_frames,
            obs_confirm_ttl_s=obs_confirm_ttl_s,
            max_ground_spread_m=max_ground_spread_m,
            max_slope_deg=max_slope_deg,
            slope_window_radius=slope_window_radius,
            slope_min_cells=slope_min_cells,
            step_height_m=step_height_m,
            dyn_min_z=dyn_min_z,
            dyn_max_z=dyn_max_z,
            dyn_min_points=dyn_min_points,
            dyn_ttl_s=dyn_ttl_s,
            rgbd_dyn_promote_s=rgbd_dyn_promote_s,
        )

        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)

        self.pending: dict[str, tuple[object, float]] = {}
        self.camera_info: CameraInfo | None = None
        self.waiting_tf = {'lidar': 0, 'rgbd': 0}
        self.expired_tf = {'lidar': 0, 'rgbd': 0}
        self.fallback_tf = {'lidar': 0, 'rgbd': 0}
        self.processed_frames = {'lidar': 0, 'rgbd': 0}
        self.rejected_depth_frames = 0
        self.last_stamp_msg = None
        self.last_stamp_ns: int | None = None

        # Publishers
        self.pub_free = self.create_publisher(
            PointCloud2, '/navigation/traversability/confirmed_free', qos_profile_sensor_data
        )
        self.pub_persistent = self.create_publisher(
            PointCloud2, '/navigation/traversability/persistent_obstacles', qos_profile_sensor_data
        )
        self.pub_dyn = self.create_publisher(
            PointCloud2, '/navigation/traversability/dynamic_obstacles', qos_profile_sensor_data
        )
        self.pub_diag = self.create_publisher(
            String, '/navigation/traversability/diagnostics', 10
        )

        # Subscriptions
        self.create_subscription(
            PointCloud2,
            lidar_topic,
            lambda msg: self._receive('lidar', msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            depth_topic,
            lambda msg: self._receive('rgbd', msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            info_topic,
            self._receive_info,
            qos_profile_sensor_data,
        )

        # Fast 10 ms retry for TF-pending frames + 10 Hz idle heartbeat for dynamic fade
        self.create_timer(0.01, self._process_pending)
        self.create_timer(0.10, self._publish_heartbeat)

    def _receive(self, source: str, msg) -> None:
        self.pending[source] = (msg, time.monotonic())
        # Event-driven immediate processing when TF is already available
        self._process_pending()

    def _receive_info(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def _lookup_transforms(self, source: str, sensor_frame: str, stamp: Time):
        try:
            return (
                self.buffer.lookup_transform(self.map_frame, sensor_frame, stamp).transform,
                self.buffer.lookup_transform(self.map_frame, self.nav_odom_frame, stamp).transform,
                self.buffer.lookup_transform(self.map_frame, self.nav_base_frame, stamp).transform,
                self.buffer.lookup_transform(self.odom_frame, sensor_frame, stamp).transform,
                self.buffer.lookup_transform(self.odom_frame, self.lidar_frame, stamp).transform,
            )
        except TransformException:
            if self.max_tf_extrap_s > 0.0:
                try:
                    latest = Time()
                    st_sensor = self.buffer.lookup_transform(self.map_frame, sensor_frame, latest)
                    st_nav = self.buffer.lookup_transform(self.map_frame, self.nav_odom_frame, latest)
                    st_base = self.buffer.lookup_transform(self.map_frame, self.nav_base_frame, latest)
                    st_odom_sensor = self.buffer.lookup_transform(self.odom_frame, sensor_frame, latest)
                    st_odom_lidar = self.buffer.lookup_transform(self.odom_frame, self.lidar_frame, latest)
                    req_ns = stamp.nanoseconds
                    max_dt_ns = int(round(self.max_tf_extrap_s * 1e9))
                    for ts in (st_sensor, st_nav, st_base, st_odom_sensor, st_odom_lidar):
                        tf_ns = Time.from_msg(ts.header.stamp).nanoseconds
                        if tf_ns > 0 and abs(req_ns - tf_ns) > max_dt_ns:
                            raise TransformException('bounded latest map TF exceeded max_tf_extrap_s')
                    self.fallback_tf[source] += 1
                    return (
                        st_sensor.transform,
                        st_nav.transform,
                        st_base.transform,
                        st_odom_sensor.transform,
                        st_odom_lidar.transform,
                    )
                except TransformException:
                    pass
            # Cold start / post-clear fallback (Stage A before map->odom exists): planar_navigation publishes
            # nav_odom->nav_base using PlanarProjection.reference (identity on cold start, or preserved yaw
            # after /localization/clear). Recover exact R_nav_odom from nav_odom->nav_base vs odom->base_link.
            if not self.buffer.can_transform(self.nav_odom_frame, self.nav_base_frame, Time()):
                raise
            try:
                t_odom_sensor = self.buffer.lookup_transform(self.odom_frame, sensor_frame, stamp).transform
                t_odom_base = self.buffer.lookup_transform(self.odom_frame, 'base_link', stamp).transform
                t_odom_lidar = self.buffer.lookup_transform(self.odom_frame, self.lidar_frame, stamp).transform
                t_nav_base = self.buffer.lookup_transform(self.nav_odom_frame, self.nav_base_frame, stamp).transform
            except TransformException:
                if self.max_tf_extrap_s <= 0.0:
                    raise
                latest = Time()
                st_os = self.buffer.lookup_transform(self.odom_frame, sensor_frame, latest)
                st_ob = self.buffer.lookup_transform(self.odom_frame, 'base_link', latest)
                st_ol = self.buffer.lookup_transform(self.odom_frame, self.lidar_frame, latest)
                st_nb = self.buffer.lookup_transform(self.nav_odom_frame, self.nav_base_frame, latest)
                req_ns = stamp.nanoseconds
                max_dt_ns = int(round(self.max_tf_extrap_s * 1e9))
                for ts in (st_os, st_ob, st_ol, st_nb):
                    tf_ns = Time.from_msg(ts.header.stamp).nanoseconds
                    if tf_ns > 0 and abs(req_ns - tf_ns) > max_dt_ns:
                        raise
                self.fallback_tf[source] += 1
                t_odom_sensor = st_os.transform
                t_odom_base = st_ob.transform
                t_odom_lidar = st_ol.transform
                t_nav_base = st_nb.transform
            delta_yaw = rotation_yaw(rot(t_nav_base.rotation)) - rotation_yaw(rot(t_odom_base.rotation))
            t_odom_nav = Transform()
            t_odom_nav.rotation.z = float(np.sin(-0.5 * delta_yaw))
            t_odom_nav.rotation.w = float(np.cos(-0.5 * delta_yaw))
            return (t_odom_sensor, t_odom_nav, t_odom_base, t_odom_sensor, t_odom_lidar)

    def _process_pending(self) -> None:
        if not self.pending:
            return
        now_mono = time.monotonic()
        updated = False
        for source, (msg, recv_mono) in tuple(self.pending.items()):
            if source == 'rgbd' and self.camera_info is None:
                continue

            stamp = Time.from_msg(msg.header.stamp)
            if source == 'rgbd':
                try:
                    validate_depth(msg, self.camera_info, self.depth_stride)
                except ValueError as err:
                    del self.pending[source]
                    self.rejected_depth_frames += 1
                    self.get_logger().warning(
                        f'Skipping invalid aligned depth frame: {err}',
                        throttle_duration_sec=5.0,
                    )
                    continue

            try:
                t_map_sensor, t_map_nav, t_map_base, t_odom_sensor, t_odom_lidar = self._lookup_transforms(
                    source, msg.header.frame_id, stamp
                )
            except TransformException as err:
                self.waiting_tf[source] += 1
                pending_age = now_mono - recv_mono
                if pending_age > self.tf_pending_timeout_s:
                    del self.pending[source]
                    self.expired_tf[source] += 1
                    self.get_logger().warning(
                        f'Dropped {source} frame after {pending_age:.2f}s waiting for TF: {err}',
                        throttle_duration_sec=5.0,
                    )
                else:
                    self.get_logger().warning(
                        f'Waiting for TF on {source} frame ({msg.header.frame_id}): {err}',
                        throttle_duration_sec=5.0,
                    )
                continue

            del self.pending[source]

            if source == 'lidar':
                raw_pts = point_cloud2.read_points_numpy(
                    msg, field_names=('x', 'y', 'z'), skip_nans=True
                ).reshape(-1, 3)
            else:
                depth = depth_metres(msg, self.camera_info, self.depth_stride)
                raw_pts = project_depth(depth, self.camera_info, self.depth_stride)

            r_map_sensor = rot(t_map_sensor.rotation)
            p_map_sensor = vector(t_map_sensor.translation)
            r_map_nav = rot(t_map_nav.rotation)
            p_map_nav = vector(t_map_nav.translation)
            r_map_base = rot(t_map_base.rotation)
            p_map_base = vector(t_map_base.translation)
            r_odom_sensor = rot(t_odom_sensor.rotation)
            p_odom_sensor = vector(t_odom_sensor.translation)
            lidar_origin_z = float(t_odom_lidar.translation.z)

            hybrid_pts = transform_to_hybrid(
                raw_pts,
                r_map_sensor,
                p_map_sensor,
                r_map_nav,
                p_map_nav,
                r_odom_sensor,
                p_odom_sensor,
            )

            r_nav_map = r_map_nav.inv()
            sensor_nav = r_nav_map.apply(p_map_sensor - p_map_nav)
            sensor_origin = (float(sensor_nav[0]), float(sensor_nav[1]), float(p_odom_sensor[2]))

            robot_nav = r_nav_map.apply(p_map_base - p_map_nav)
            robot_xy = (float(robot_nav[0]), float(robot_nav[1]))
            robot_yaw = rotation_yaw(r_nav_map * r_map_base)

            stamp_ns = stamp.nanoseconds
            self.grid.update(
                source=source,
                points=hybrid_pts,
                robot_xy=robot_xy,
                robot_yaw=robot_yaw,
                lidar_origin_z=lidar_origin_z,
                now_ns=stamp_ns,
                sensor_origin=sensor_origin,
            )
            self.processed_frames[source] += 1
            if self.last_stamp_ns is None or stamp_ns >= self.last_stamp_ns:
                self.last_stamp_ns = stamp_ns
                self.last_stamp_msg = msg.header.stamp
            updated = True

        if updated and (time.monotonic() - self._last_pub_mono) >= self._min_pub_interval_s:
            self._publish()

    def _publish_heartbeat(self) -> None:
        if self.last_stamp_ns is not None and (time.monotonic() - self._last_pub_mono) >= 0.095:
            self._publish()

    def _publish(self) -> None:
        if self.last_stamp_ns is None or self.last_stamp_msg is None:
            return
        self._last_pub_mono = time.monotonic()

        now_ns = self.last_stamp_ns
        header = Header(stamp=self.last_stamp_msg, frame_id=self.nav_odom_frame)

        free_pts = self.grid.confirmed_free_points(now_ns)
        pers_pts = self.grid.persistent_obstacle_points(now_ns)
        dyn_pts = self.grid.dynamic_obstacle_points(now_ns)

        self.pub_free.publish(point_cloud2.create_cloud_xyz32(header, free_pts))
        self.pub_persistent.publish(point_cloud2.create_cloud_xyz32(header, pers_pts))
        self.pub_dyn.publish(point_cloud2.create_cloud_xyz32(header, dyn_pts))

        diag = self.grid.diagnostics(now_ns)
        diag.update(
            stamp_s=round(now_ns * 1e-9, 6),
            processed_frames=dict(self.processed_frames),
            waiting_tf=dict(self.waiting_tf),
            expired_tf=dict(self.expired_tf),
            fallback_tf=dict(self.fallback_tf),
            rejected_depth_frames=self.rejected_depth_frames,
        )
        self.pub_diag.publish(String(data=json.dumps(diag)))


def main() -> None:
    rclpy.init()
    node = LocalTraversability25D()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
