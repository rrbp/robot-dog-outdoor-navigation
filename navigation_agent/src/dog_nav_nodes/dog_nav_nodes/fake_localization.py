"""Stand-in for the mapping module's /localization/status during development.

Publishes at 5 Hz. Change the state while running:
  ros2 param set /fake_localization state LOST        (OK / DEGRADED / LOST)
  ros2 param set /fake_localization publish false     (stop publishing -> nav_executive sees UNKNOWN)
"""
import rclpy
from dog_nav_interfaces.msg import LocalizationStatus
from rclpy.node import Node


class FakeLocalization(Node):
    def __init__(self):
        super().__init__("fake_localization")
        self.declare_parameter("state", "OK")
        self.declare_parameter("score", 1.0)
        self.declare_parameter("publish", True)
        self.pub = self.create_publisher(LocalizationStatus, "/localization/status", 10)
        self.create_timer(0.2, self.tick)

    def tick(self):
        if not self.get_parameter("publish").value:
            return
        m = LocalizationStatus()
        m.stamp = self.get_clock().now().to_msg()
        m.state = self.get_parameter("state").value
        m.score = float(self.get_parameter("score").value)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = FakeLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
