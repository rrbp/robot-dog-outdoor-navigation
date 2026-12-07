"""lite3_base_bridge: Nav2 /cmd_vel -> Lite3 jy_exe high-level UDP; jy_exe state -> /odom, TF, /dog/base_state.

The only program on the navigation side that sends motion packets to the robot. Safety rules are in
bridge_core.BridgeCore; this node only moves bytes and messages. Starts DISARMED: nothing is sent until
an operator calls ~/arm (std_srvs/Trigger); ~/disarm or shutdown sends zero velocity + MANUAL.

Robot side requirement: jy_exe must send its state to this computer, i.e. ~/jy_exe/conf/network.toml on
the motion host lists this computer's address (ips/ports) - see docs/lite3_base_bridge.md.

Run:  ros2 run dog_nav_base lite3_base_bridge --ros-args --params-file config/lite3_base.yaml
"""
import json
import math
import socket
import threading
import time

import rclpy
from dog_nav_interfaces.msg import BaseState
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from dog_nav_base import lite3_protocol as P
from dog_nav_base.bridge_core import (
    CONTROL, DISARMED, FAST_FIRMWARE, GEAR_MAX_VX, NORMAL_MAX_VX, SPEED_GEARS, BridgeCore,
)

PARAMS = {   # name: default (all in config/lite3_base.yaml)
    "robot_ip": "192.168.1.120", "command_port": P.COMMAND_PORT, "state_listen_ip": "0.0.0.0",
    "state_listen_port": P.STATE_PORT, "send_rate_hz": 20.0, "heartbeat_rate_hz": 4.0,
    "cmd_timeout_s": 0.15, "state_timeout_s": 0.2, "idle_release_s": 1.0, "deadband": 0.005,
    "max_vx": 0.3, "max_reverse_vx": 0.1, "max_vy": 0.0, "max_wz": 0.4, "max_vy_measured": 0.15,
    "measured_speed_margin": 0.2, "max_tilt_deg": 10.0, "ready_basic_state": 6,
    "measured_vx_limit": 0.5, "measured_vy_limit": 0.35, "measured_wz_limit": 0.6,
    "measured_wz_trip_margin": 0.05, "measured_wz_confirm_s": 0.020,
    "fast_measured_vx_limit": 1.8,
    "forward_sign": 1, "lateral_sign": 1, "yaw_sign": -1,
    "cmd_vel_topic": "/cmd_vel", "odom_topic": "/odom", "publish_odom_tf": True,
    "odom_frame": "odom", "base_frame": "base_link", "state_topic": "/dog/base_state",
    "battery_topic": "/dog/battery",
    "fast_firmware": "", "fast_max_vx": 1.6, "fast_settle_s": 0.4,
    "fast_transition_timeout_s": 8.0,
    "speed_gear": "medium", "enable_speed_gears": False, "sync_gear_on_control": False,
}


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Lite3BaseBridge(Node):
    def __init__(self):
        super().__init__("lite3_base_bridge")
        self.p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        if self.p["fast_firmware"] not in ("", FAST_FIRMWARE):
            raise ValueError("Unknown stock fast-mode firmware.")
        timeout = self.p["fast_transition_timeout_s"]
        if (not 1.0 < self.p["fast_max_vx"] <= 1.6 or not math.isfinite(timeout)
                or not 0.0 < self.p["fast_settle_s"] < timeout):
            raise ValueError("Invalid fast-mode ceiling or transition timing.")
        if self.p["speed_gear"] not in SPEED_GEARS:
            raise ValueError("speed_gear must be one of: low, medium, high.")
        startup_ceiling = GEAR_MAX_VX if self.p["enable_speed_gears"] else NORMAL_MAX_VX
        if not 0.0 < self.p["max_vx"] <= startup_ceiling:
            raise ValueError(f"The startup forward limit must be in (0, {startup_ceiling:g}] m/s.")
        for name in ("measured_vx_limit", "measured_vy_limit", "measured_wz_limit", "fast_measured_vx_limit",
                     "measured_wz_trip_margin", "measured_wz_confirm_s"):
            if not math.isfinite(self.p[name]) or self.p[name] <= 0.0:
                raise ValueError(f"{name} must be a positive finite telemetry threshold.")
        self.core = BridgeCore(self.p)
        self.lock = threading.Lock()
        self.add_on_set_parameters_callback(self.check_parameters)
        self.add_post_set_parameters_callback(self.apply_parameters)
        self.target = (self.p["robot_ip"], int(self.p["command_port"]))
        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.state_sock.bind((self.p["state_listen_ip"], int(self.p["state_listen_port"])))
        self.state_sock.settimeout(0.2)
        self.bad_packets = 0
        self.odom_pub = self.create_publisher(Odometry, self.p["odom_topic"], 20)
        self.state_pub = self.create_publisher(BaseState, self.p["state_topic"], 10)
        self.battery_pub = self.create_publisher(BatteryState, self.p["battery_topic"], 10)
        self.control_mode_pub = self.create_publisher(String, "/dog/control_mode", 10)
        self.tf = TransformBroadcaster(self) if self.p["publish_odom_tf"] else None
        self.create_subscription(Twist, self.p["cmd_vel_topic"], self.on_cmd, 10)
        self.create_service(Trigger, "~/arm", self.on_arm)
        self.create_service(Trigger, "~/disarm", self.on_disarm)
        self.create_service(SetBool, "~/set_high_speed_mode", self.on_fast_mode)
        self.create_timer(1.0 / self.p["send_rate_hz"], self.on_tick)
        self.create_timer(0.1, self.publish_base_state)
        self.running = True
        threading.Thread(target=self.receive_loop, daemon=True).start()
        self.get_logger().info(f"DISARMED; commands to {self.target}, state on "
                               f"{self.p['state_listen_ip']}:{self.p['state_listen_port']}")

    @staticmethod
    def now():
        return time.monotonic()

    def send(self, packets):
        for b in packets:
            try:
                self.cmd_sock.sendto(b, self.target)
            except OSError as e:
                self.get_logger().error(f"send to {self.target} failed: {e}", throttle_duration_sec=2.0)

    # ------------------------------------------------------------------ inputs
    def receive_loop(self):
        while self.running and rclpy.ok():
            try:
                data, addr = self.state_sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                return
            if addr[0] != self.p["robot_ip"] or len(data) != P.STATE_SIZE:
                continue                       # other codes (joints, IMU-only) and other senders are ignored
            try:
                st = P.decode_state(data)
            except ValueError:
                self.bad_packets += 1
                continue
            now = self.now()
            with self.lock:
                self.core.on_state(st, now)
            self.publish_odom(st)

    def on_cmd(self, msg):
        with self.lock:
            self.core.on_cmd(msg.linear.x, msg.angular.z, self.now(), vy=msg.linear.y)

    def check_parameters(self, parameters):
        with self.lock:
            target_gear = self.core.speed_gear
            phase = self.core.phase
            now = self.now()
            fast_ceiling = self.core.max_forward(now)
        for param in parameters:
            if param.name == "idle_release_s":
                return SetParametersResult(successful=False, reason="Idle control policy is startup-only.")
            if param.name.startswith(("fast_", "measured_")) or param.name in (
                "max_vy_measured", "enable_speed_gears", "sync_gear_on_control"
            ):
                return SetParametersResult(successful=False, reason="Mode and measured-speed settings are startup-only.")
            if param.name == "speed_gear":
                if param.value not in SPEED_GEARS:
                    return SetParametersResult(successful=False, reason="speed_gear must be low, medium, or high.")
                target_gear = param.value
        for param in parameters:
            if param.name == "max_vx":
                ceiling = (fast_ceiling if phase == "fast"
                           else max(SPEED_GEARS[target_gear]["max_vx"],
                                    GEAR_MAX_VX if self.p["enable_speed_gears"] else NORMAL_MAX_VX))
                if not 0.0 < param.value <= ceiling:
                    return SetParametersResult(successful=False, reason=f"Forward ceiling is {ceiling:g} m/s.")
        return SetParametersResult(successful=True)

    def apply_parameters(self, parameters):
        packets = []
        changed_gear = None
        with self.lock:
            now = self.now()
            for param in parameters:
                if param.name == "max_vx":
                    self.p[param.name] = param.value
                elif param.name == "speed_gear":
                    self.p[param.name] = param.value
                    packets += self.core.set_speed_gear(param.value, now)
                    changed_gear = param.value
        if packets:
            self.send(packets)
        if changed_gear is not None:
            self.get_logger().info(
                f"speed_gear -> {changed_gear} ({SPEED_GEARS[changed_gear]['label']}), "
                f"udp_sent={len(packets)}"
            )

    def on_fast_mode(self, req, res):
        with self.lock:
            try:
                packets = self.core.request_fast(req.data, self.now())
            except RuntimeError as error:
                res.message = str(error)
                return res
            phase = self.core.phase
        self.send(packets)
        res.success = True
        res.message = f"Request accepted; phase={phase}. Read /dog/control_mode for observed state."
        return res

    def on_arm(self, req, res):
        with self.lock:
            now = self.now()
            self.core.arm(now)
            problem = self.core.problem(now) if self.core.state is not None else "NO_STATE"
            armed = self.core.mode != DISARMED
        res.success = armed
        if not armed:
            res.message = problem or "Fast-mode takeover requires stationary feedback."
            return res
        res.message = "armed" + (f" (robot not ready yet: {problem})" if problem else "")
        self.get_logger().warn(res.message)
        return res

    def on_disarm(self, req, res):
        with self.lock:
            packets = self.core.disarm()
        self.send(packets)
        res.success, res.message = True, "disarmed"
        self.get_logger().warn("disarmed")
        return res

    # ------------------------------------------------------------------ output
    def on_tick(self):
        with self.lock:
            before = self.core.mode
            yaw_trip = self.core.yaw_trip
            packets = self.core.tick(self.now())
            after, fault = self.core.mode, self.core.fault
        self.send(packets)
        if before != after:
            # rclpy caches severity per call site; keep INFO and ERROR on separate lines.
            if after == DISARMED and fault:
                detail = ""
                if fault == "OVERSPEED" and yaw_trip is not None:
                    detail = f" measured_wz={yaw_trip[0]:+.4f}rad/s over_for={yaw_trip[1]:.4f}s"
                self.get_logger().error(f"{before} -> {after} fault={fault}{detail}")
            else:
                self.get_logger().info(f"{before} -> {after}")

    def publish_odom(self, st):
        stamp = self.get_clock().now().to_msg()
        yaw = math.radians(st.rpy_deg[2])
        q = quat_from_yaw(yaw)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, self.p["odom_frame"], self.p["base_frame"]
        o.pose.pose.position.x, o.pose.pose.position.y = st.position_world[0], st.position_world[1]
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.twist.twist.linear.x, o.twist.twist.linear.y = st.body_velocity[0], st.body_velocity[1]
        o.twist.twist.angular.z = st.angular_velocity[2]
        self.odom_pub.publish(o)
        if self.tf:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.p["odom_frame"], self.p["base_frame"]
            t.transform.translation.x, t.transform.translation.y = st.position_world[0], st.position_world[1]
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf.sendTransform(t)

    def publish_base_state(self):
        now = self.now()
        with self.lock:
            c = self.core
            m = BaseState()
            m.stamp = self.get_clock().now().to_msg()
            m.connected = c.connected(now)
            m.armed = c.mode != DISARMED
            m.in_control = c.mode == CONTROL
            m.ready = c.state is not None and c.ready(now)
            m.fault = c.fault
            m.cmd_vx, m.cmd_vy, m.cmd_wz = c.sent
            st = c.state
            ceiling = c.max_forward(now)
            control_mode = {
                "phase": c.phase, "firmware": self.p["fast_firmware"],
                "max_forward_m_s": ceiling,
                "forward_limit_m_s": min(c.forward_limit(), ceiling),
                "speed_gear": c.speed_gear,
                "speed_gear_label": SPEED_GEARS[c.speed_gear]["label"],
                "speed_gears_enabled": bool(self.p["enable_speed_gears"]),
                "gait_state": st.gait_state if st is not None else None,
                "basic_state": st.basic_state if st is not None else None,
                "motion_state": st.motion_state if st is not None else None,
                "policy_state": st.policy_state if st is not None else None,
                "fault": c.fault,
                "measured_velocity_limits": dict(zip(("vx_m_s", "vy_m_s", "wz_rad_s"), c.measured_limits(now))),
            }
        self.control_mode_pub.publish(String(data=json.dumps(control_mode)))
        if st is not None:
            m.basic_state, m.gait_state, m.motion_state = st.basic_state, st.gait_state, st.motion_state
            m.battery_pct = st.battery_level
            m.roll_deg, m.pitch_deg, m.yaw_deg = st.rpy_deg
            m.vx, m.vy, m.wz = st.body_velocity[0], st.body_velocity[1], st.angular_velocity[2]
            if m.connected and st.battery_level >= 0:
                b = BatteryState()
                b.header.stamp = m.stamp
                b.percentage = float(st.battery_level) / 100.0
                b.present = True
                self.battery_pub.publish(b)
        else:
            m.battery_pct = -1.0
        self.state_pub.publish(m)

    def shutdown(self):
        """Zero velocity + MANUAL if in control, then stop the receiver."""
        with self.lock:
            packets = self.core.disarm()
        self.send(packets)
        self.running = False
        self.state_sock.close()


def main():
    rclpy.init()
    node = Lite3BaseBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
