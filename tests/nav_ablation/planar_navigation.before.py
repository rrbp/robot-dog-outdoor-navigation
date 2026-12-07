"""Nav2-only TF and cloud adapter. Never publishes actuator commands."""
from collections import deque
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from scipy.spatial.transform import Rotation
from outdoor_navigation.planar_geometry import PlanarProjection, project_cloud


def vector(p):
    return np.array([p.x, p.y, p.z])


def rot(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


class PlanarNavigation(Node):
    def __init__(self):
        super().__init__('planar_navigation')
        self.projection = PlanarProjection(self.declare_parameter('velocity_window_s', .2).value)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/navigation/odom', 10)
        self.diagnostics = self.create_publisher(String, '/navigation/projection', 10)
        self.pending = deque(maxlen=100)
        self.last_diag = 0.
        self.last_odom_ns = -1
        self.create_subscription(Odometry, '/lio/odom', lambda m: self.pending.append(('odom', m)), 20)
        self.cloud_publishers = {}
        for source, target in [('/navigation/obstacles', '/navigation/planar_obstacles'),
                               ('/sensors/lidar/points', '/navigation/planar_clearing'),
                               ('/navigation/terrain_obstacles', '/navigation/planar_terrain')]:
            self.cloud_publishers[source] = self.create_publisher(PointCloud2, target, 5)
            self.create_subscription(PointCloud2, source, lambda m, s=source: self.pending.append((s, m)), qos_profile_sensor_data)
        self.create_timer(.01, self.process)

    def tf(self, stamp, parent, child, xy, angle):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = map(float, xy)
        t.transform.rotation.z, t.transform.rotation.w = np.sin(angle/2), np.cos(angle/2)
        return t

    def process(self):
        waiting = []
        while self.pending:
            source, m = self.pending.popleft()
            try:
                if source == 'odom':
                    self.odometry(m)
                else:
                    self.cloud(source, m)
            except TransformException:
                # Independent TF delivery may trail the sensor message. Preserve
                # its stamp and retry; expire with an explicit diagnostic.
                age = (self.get_clock().now()-Time.from_msg(m.header.stamp)).nanoseconds*1e-9
                if age < 2.:
                    waiting.append((source, m))
                else:
                    self.get_logger().warning(f'No projection TF for {source} at {m.header.stamp.sec}.{m.header.stamp.nanosec}')
        self.pending.extend(waiting)

    def odometry(self, m):
        stamp = Time.from_msg(m.header.stamp)
        if stamp.nanoseconds <= self.last_odom_ns:
            return  # A late TF retry must not replace newer controller odometry.
        t = self.buffer.lookup_transform('map', m.header.frame_id, stamp).transform
        lidar = self.buffer.lookup_transform('map', 'lidar', stamp).transform
        p, v = m.pose.pose, m.twist.twist
        seconds = m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        result = self.projection.project(seconds, vector(p.position), rot(p.orientation), rot(t.rotation),
                                         vector(t.translation), vector(v.linear), vector(v.angular))
        correction = self.tf(m.header.stamp, 'map', 'nav_odom', result['correction_xy'], result['correction_yaw'])
        body = self.tf(m.header.stamp, 'nav_odom', 'nav_base', result['position'], result['yaw'])
        # All sources use the projected lidar origin for planar range/raytracing.
        self.broadcaster.sendTransform([correction, body,
            self.tf(m.header.stamp, 'map', 'nav_lidar', vector(lidar.translation)[:2], 0.)])
        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = m.header.stamp, 'nav_odom', 'nav_base'
        out.pose.pose.position.x, out.pose.pose.position.y = map(float, result['position'])
        out.pose.pose.orientation = body.transform.rotation
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.angular.z = map(float, result['twist'])
        self.odom_pub.publish(out)
        self.last_odom_ns = stamp.nanoseconds
        if seconds-self.last_diag > .2:
            self.last_diag = seconds
            self.diagnostics.publish(String(data=json.dumps(dict(source_stamp=seconds,
                map_xyz=result['map_position'].tolist(), nav_xy=result['position'].tolist(),
                map_to_nav_xy=result['correction_xy'].tolist(), map_to_nav_yaw=result['correction_yaw'],
                filtered_twist=result['twist'].tolist()))))

    def cloud(self, source, m):
        stamp = Time.from_msg(m.header.stamp)
        full = self.buffer.lookup_transform('map', m.header.frame_id, stamp).transform
        planar = self.buffer.lookup_transform('map', 'nav_odom', stamp).transform
        points = point_cloud2.read_points_numpy(m, field_names=('x','y','z'), skip_nans=True).reshape(-1,3).astype(float)
        points = project_cloud(points, rot(full.rotation), vector(full.translation), rot(planar.rotation), vector(planar.translation))
        self.cloud_publishers[source].publish(point_cloud2.create_cloud_xyz32(Header(stamp=m.header.stamp, frame_id='nav_odom'), points))


def main():
    rclpy.init()
    node = PlanarNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
