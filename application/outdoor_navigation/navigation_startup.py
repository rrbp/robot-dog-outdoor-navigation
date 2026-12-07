"""Start Nav2 once localization health and map TF are available."""
import json
from pathlib import Path
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from dog_nav_interfaces.msg import LocalizationStatus
from nav2_msgs.srv import ManageLifecycleNodes
from tf2_ros import Buffer, TransformListener


class NavigationStartup(Node):
    def __init__(self):
        super().__init__("navigation_startup")
        self.status_file = self.declare_parameter("startup_status_file", "").value
        self.last_report = None
        self.localized = False
        self.status_received_ns = None
        self.local_requested = False
        self.local_ready = False
        self.requested = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.local_client = self.create_client(ManageLifecycleNodes, "/lifecycle_manager_local/manage_nodes")
        self.client = self.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
        self.create_subscription(LocalizationStatus, "/localization/status", self.status, 10)
        self.timer = self.create_timer(0.2, self.tick)
        self.get_logger().info("Waiting for usable localization and map->base_link before starting Nav2")
        self.report("waiting_localization")

    def status(self, message):
        self.localized = message.state == "OK"
        self.status_received_ns = self.get_clock().now().nanoseconds

    def report(self, phase, message=""):
        report = {"phase": phase, "message": message}
        if self.status_file and report != self.last_report:
            # The parent can read a complete outcome even if this node exits.
            path = Path(self.status_file)
            temporary = path.with_suffix(".tmp")
            temporary.write_text(json.dumps(report), encoding="utf-8")
            temporary.replace(path)
            self.last_report = report

    def _local_started(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.local_requested = False
            self.get_logger().warning(f"Local Nav2 lifecycle STARTUP error (will retry): {error}")
            return
        if response.success:
            self.local_ready = True
            self.get_logger().info("Local Nav2 (controller_server + velocity_smoother) active in nav_odom")
        else:
            self.local_requested = False
            self.get_logger().warning("Local Nav2 lifecycle STARTUP returned success=false; will retry")

    def tick(self):
        # Stage A: activate odom-only local controller + velocity_smoother as soon as nav_odom->nav_base is live.
        if not self.local_requested and self.local_client.service_is_ready():
            if self.buffer.can_transform("nav_odom", "nav_base", Time()):
                self.local_requested = True
                req = ManageLifecycleNodes.Request()
                req.command = ManageLifecycleNodes.Request.STARTUP
                try:
                    self.local_client.call_async(req).add_done_callback(self._local_started)
                except RuntimeError as error:
                    self.local_requested = False
                    self.get_logger().warning(f"Failed calling lifecycle_manager_local: {error}")

        if self.requested:
            return
        fresh = (self.status_received_ns is not None and
                 0 <= self.get_clock().now().nanoseconds - self.status_received_ns <= 1_000_000_000)
        if not self.localized or not fresh or not self.buffer.can_transform("map", "nav_base", Time()):
            self.report("waiting_localization")
            return
        if self.local_requested and not self.local_ready:
            self.report("waiting_service")
            return
        if not self.client.service_is_ready():
            self.report("waiting_service")
            return
        self.requested = True
        self.timer.cancel()
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        self.report("starting")
        try:
            future = self.client.call_async(request)
        except RuntimeError as error:
            self.failed(str(error))
            return
        future.add_done_callback(self.started)

    def started(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.failed(str(error))
            return
        if response.success:
            if self.status_file:
                from outdoor_navigation.parameter_snapshot import ParameterSnapshot
                self.parameter_snapshot = ParameterSnapshot(
                    self, Path(self.status_file).with_name("nav2_runtime_parameters.yaml"))
            self.report("ready")
            self.get_logger().info("Nav2 startup succeeded after native localization became available")
        else:
            self.failed("Nav2 lifecycle manager returned success=false for STARTUP")

    def failed(self, message):
        self.report("failed", message)
        self.get_logger().error(f"Nav2 lifecycle STARTUP failed: {message}; inspect native server logs")


def main():
    # Shut down on the executor thread after the current ROS callback finishes.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = NavigationStartup()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
