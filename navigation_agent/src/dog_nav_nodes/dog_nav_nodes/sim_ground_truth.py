"""Simulation only: publish map->odom from Gazebo's true robot pose (stand-in for the mapping module's TF).

Input:  /model/<URDF robot name>/pose (tf2_msgs/TFMessage, bridged from Gazebo PosePublisher gz.msgs.Pose_V):
        the robot model's true pose in the Gazebo world.
        TF odom->base_link from the simulated wheel odometry.
Output: TF map->odom = T_map_base(true) * inverse(T_odom_base(odometry)), so map->base_link equals the
        true pose and wheel-odometry drift is removed, as a real localization module would.
Frame map = Gazebo world shifted by (world_to_map_x, world_to_map_y): map = world + offset (metres).
The robot model's origin and base_link share x, y and yaw (they differ only in height).
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from dog_nav_nodes.geometry import yaw_from_quaternion


def compose(a, b):
    """2-D pose composition a*b, poses as (x, y, yaw)."""
    ax, ay, ath = a
    bx, by, bth = b
    return (ax + math.cos(ath) * bx - math.sin(ath) * by, ay + math.sin(ath) * bx + math.cos(ath) * by, ath + bth)


def inverse(a):
    x, y, th = a
    return (-math.cos(th) * x - math.sin(th) * y, math.sin(th) * x - math.cos(th) * y, -th)


class SimGroundTruth(Node):
    def __init__(self):
        super().__init__("sim_ground_truth")
        self.model = self.declare_parameter("model_name", "nav2_turtlebot4").value
        self.off_x = self.declare_parameter("world_to_map_x", 8.0).value
        self.off_y = self.declare_parameter("world_to_map_y", 0.0).value
        self.base_frame = self.declare_parameter("robot_base_frame", "base_link").value
        self.true_pose = None
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.br = tf2_ros.TransformBroadcaster(self)
        topic = self.declare_parameter("poses_topic", "/model/turtlebot4/pose").value
        self.create_subscription(TFMessage, topic, self.on_poses, 10)
        self.create_timer(0.02, self.publish)

    def on_poses(self, msg):
        # PosePublisher with only the model pose sends exactly one transform; the bridge may drop its name
        for t in msg.transforms:
            if t.child_frame_id == self.model or len(msg.transforms) == 1:
                tr = t.transform
                self.true_pose = (tr.translation.x + self.off_x, tr.translation.y + self.off_y,
                                  yaw_from_quaternion(tr.rotation))

    def publish(self):
        if self.true_pose is None:
            return
        try:
            t = self.buf.lookup_transform("odom", self.base_frame, rclpy.time.Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return
        odom_base = (t.transform.translation.x, t.transform.translation.y, yaw_from_quaternion(t.transform.rotation))
        x, y, th = compose(self.true_pose, inverse(odom_base))
        m = TransformStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.child_frame_id = "odom"
        m.transform.translation.x, m.transform.translation.y = x, y
        m.transform.rotation.z, m.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.br.sendTransform(m)


def main():
    rclpy.init()
    node = SimGroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
