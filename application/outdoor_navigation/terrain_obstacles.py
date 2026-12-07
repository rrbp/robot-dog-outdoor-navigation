"""Live LiDAR/RGBD step detection and source-owned observed-surface memory."""
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Image, CameraInfo
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener, TransformException
from outdoor_navigation.planar_navigation import vector, rot
from outdoor_navigation.terrain_fusion import TerrainMemory, depth_metres, project_depth, validate_depth


class TerrainObstacles(Node):
    def __init__(self):
        super().__init__('terrain_obstacles')
        resolution = self.declare_parameter('cell_size', .05).value
        threshold = self.declare_parameter('step_height', .06).value
        upper = self.declare_parameter('upper_height', .30).value
        self.depth_stride = self.declare_parameter('depth_stride', 2).value
        self.lidar_frame = self.declare_parameter('lidar_frame', 'lidar').value
        depth_topic = self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/color/camera_info').value
        self.memory = TerrainMemory(resolution, threshold, upper)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.pending = {}
        self.camera_info = None
        self.waiting_tf = {'lidar': 0, 'rgbd': 0}
        self.rejected_depth_frames = 0
        self.pub = self.create_publisher(PointCloud2, '/navigation/terrain_obstacles', 5)
        self.source_pubs = {name: self.create_publisher(PointCloud2, '/navigation/terrain_obstacles/'+name, 5)
                            for name in ('lidar', 'rgbd')}
        self.diagnostics = self.create_publisher(String, '/navigation/terrain_diagnostics', 10)
        self.create_subscription(PointCloud2, '/sensors/lidar/points',
                                 lambda message: self.receive('lidar', message), qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic,
                                 lambda message: self.receive('rgbd', message), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, self.receive_info, qos_profile_sensor_data)
        self.create_timer(.02, self.process)

    def receive(self, source, message):
        self.pending[source] = message

    def receive_info(self, message):
        self.camera_info = message

    def process(self):
        for source, message in tuple(self.pending.items()):
            if source == 'rgbd' and self.camera_info is None:
                continue
            stamp = Time.from_msg(message.header.stamp)
            if source == 'rgbd':
                try:
                    validate_depth(message, self.camera_info, self.depth_stride)
                except ValueError as error:
                    del self.pending[source]
                    self.rejected_depth_frames += 1
                    self.get_logger().warning(f'Skipping invalid aligned depth frame: {error}',
                                              throttle_duration_sec=5.)
                    self.diagnostics.publish(String(data=json.dumps({
                        'source': source, 'source_stamp': stamp.nanoseconds/1e9,
                        'status': 'rejected_frame', 'reason': str(error),
                        'rejected_depth_frames': self.rejected_depth_frames})))
                    continue
            try:
                transform = self.buffer.lookup_transform('odom', message.header.frame_id, stamp).transform
                lidar = self.buffer.lookup_transform('odom', self.lidar_frame, stamp).transform
            except TransformException:
                self.waiting_tf[source] += 1
                continue
            del self.pending[source]
            started = time.perf_counter()
            orientation = rot(transform.rotation)
            position = vector(transform.translation)
            cleared = 0
            if source == 'lidar':
                points = point_cloud2.read_points_numpy(message, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
            else:
                depth = depth_metres(message, self.camera_info, self.depth_stride)
                cleared = self.memory.clear_rgbd_free_space(
                    depth, self.camera_info.k, orientation.as_matrix(), position, stamp.nanoseconds)
                points = project_depth(depth, self.camera_info, self.depth_stride)
            world = orientation.apply(points) + position
            lidar_origin = vector(lidar.translation)
            if source == 'lidar':
                cleared = self.memory.clear_lidar_free_space(world, lidar_origin, stamp.nanoseconds)
            result = self.memory.observe(source, world, lidar_origin, stamp_ns=stamp.nanoseconds)
            header = Header(stamp=message.header.stamp, frame_id='odom')
            self.pub.publish(point_cloud2.create_cloud_xyz32(header, self.memory.points()))
            self.source_pubs[source].publish(point_cloud2.create_cloud_xyz32(header, self.memory.points(source)))
            if source == 'lidar' and cleared:
                self.source_pubs['rgbd'].publish(point_cloud2.create_cloud_xyz32(header, self.memory.points('rgbd')))
            result.update(source=source, source_stamp=stamp.nanoseconds/1e9, input_points=len(points),
                          status='processed', rejected_depth_frames=self.rejected_depth_frames, rgbd_ray_cleared=cleared,
                          waiting_tf=self.waiting_tf[source], processing_ms=(time.perf_counter()-started)*1000)
            self.diagnostics.publish(String(data=json.dumps(result)))


def main():
    rclpy.init()
    node = TerrainObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
