"""Retain measured layers; derive only where the necessary cells were observed."""
from copy import deepcopy

import numpy as np
import rclpy
from grid_map_msgs.msg import GridMap
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud, read_points_numpy
from tf2_ros import Buffer, TransformListener


def derive_layers(elevation, valid, resolution):
    """Slope needs all four axial neighbours; step difference uses observed pairs."""
    height = np.where(valid, elevation, np.nan)
    dx = np.full_like(height, np.nan)
    dy = np.full_like(height, np.nan)
    # 同一行/列相隔两个格中心，例如2×.05m；保留台阶两边真实高度，不平滑原始层。
    dx[1:-1, :] = (height[2:, :] - height[:-2, :]) / (2 * resolution)
    dy[:, 1:-1] = (height[:, 2:] - height[:, :-2]) / (2 * resolution)
    slope = np.where(valid, np.arctan(np.hypot(dx, dy)), np.nan)
    difference = np.full_like(height, np.nan)
    for source, adjacent in [((slice(1, None), slice(None)), (slice(None, -1), slice(None))),
                             ((slice(None, -1), slice(None)), (slice(1, None), slice(None))),
                             ((slice(None), slice(1, None)), (slice(None), slice(None, -1))),
                             ((slice(None), slice(None, -1)), (slice(None), slice(1, None)))]:
        # 格A与相邻格B都被观测后，|zA-zB|才是可用高度差。np.fmax只合并已有有效配对。
        difference[source] = np.fmax(difference[source], np.abs(height[source] - height[adjacent]))
    return slope, difference


class TerrainLayers(Node):
    def __init__(self):
        super().__init__("terrain_layers")
        self.declare_parameter("surface_tolerance", 0.15)
        self.declare_parameter("max_semantic_age", 3.0)
        self.declare_parameter("validity_layer", "is_valid")
        self.declare_parameter("enable_semantic_filter", True)
        self.terrain = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=600))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        grid_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL) if not self.get_parameter("validity_layer").value else 1
        self.publisher = self.create_publisher(GridMap, "/terrain/local_derived", grid_qos)
        self.semantic_publisher = self.create_publisher(PointCloud2, "/semantics/ground_points", 1)
        self.create_subscription(GridMap, "/terrain/local", self.grid, grid_qos)
        if self.get_parameter("enable_semantic_filter").value:
            self.create_subscription(PointCloud2, "/semantics/points", self.semantic_points, 1)

    def grid(self, message):
        self.terrain = message
        elevation_msg = message.data[message.layers.index("elevation")]
        shape = (elevation_msg.layout.dim[1].size, elevation_msg.layout.dim[0].size)
        elevation = np.asarray(elevation_msg.data, dtype=np.float32).reshape(shape, order="F")
        validity_layer = self.get_parameter("validity_layer").value
        if validity_layer:
            validity = np.asarray(message.data[message.layers.index(validity_layer)].data).reshape(shape, order="F") > 0.5
        else:
            # grid_map_pcl只提供原生elevation；NaN就是未产生有效点簇的格。
            validity = np.isfinite(elevation)
        start = (message.outer_start_index, message.inner_start_index)
        elevation = np.roll(elevation, (-start[0], -start[1]), axis=(0, 1))
        validity = np.roll(validity, (-start[0], -start[1]), axis=(0, 1))
        slope, difference = derive_layers(elevation, validity, message.info.resolution)
        derived = deepcopy(message)
        additions = [("slope_rad", slope), ("neighbor_height_difference", difference)]
        if not validity_layer:
            additions.insert(0, ("is_valid", validity.astype(np.float32)))
        for name, layer in additions:
            encoded = deepcopy(elevation_msg)
            encoded.data = np.roll(layer, start, axis=(0, 1)).flatten(order="F").tolist()
            derived.layers.append(name)
            derived.data.append(encoded)
        self.publisher.publish(derived)

    def semantic_points(self, message):
        # 未收到任何高度观测时，没有可支持“近表面”的参照，不向MEM填入类别。
        if self.terrain is None:
            return
        grid = self.terrain
        age = (Time.from_msg(grid.header.stamp) - Time.from_msg(message.header.stamp)).nanoseconds / 1e9
        if abs(age) > self.get_parameter("max_semantic_age").value:
            return
        observation_time = Time.from_msg(message.header.stamp)
        # Startup observations may precede the first LIO pose. They cannot be
        # compared with an odom-frame surface; never substitute a latest pose.
        if not self.tf_buffer.can_transform(grid.header.frame_id, message.header.frame_id, observation_time):
            return
        transform = self.tf_buffer.lookup_transform(grid.header.frame_id, message.header.frame_id, observation_time)
        points = read_points_numpy(message)
        q, t = transform.transform.rotation, transform.transform.translation
        xyz = points[:, :3] @ Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix().T + [t.x, t.y, t.z]
        res = grid.info.resolution
        # GridMap第0格位于地图中心的+x/+y角。行增加向-x，列增加向-y。
        row = np.floor((grid.info.pose.position.x + grid.info.length_x / 2 - xyz[:, 0]) / res).astype(int)
        col = np.floor((grid.info.pose.position.y + grid.info.length_y / 2 - xyz[:, 1]) / res).astype(int)
        height_msg = grid.data[grid.layers.index("elevation")]
        rows, cols = height_msg.layout.dim[1].size, height_msg.layout.dim[0].size
        inside = (row >= 0) & (row < rows) & (col >= 0) & (col < cols)
        points, xyz, row, col = points[inside], xyz[inside], row[inside], col[inside]
        row = (row + grid.outer_start_index) % rows
        col = (col + grid.inner_start_index) % cols
        height = np.asarray(height_msg.data).reshape((rows, cols), order="F")[row, col]
        validity = np.asarray(grid.data[grid.layers.index("is_valid")].data).reshape((rows, cols), order="F")[row, col] > 0.5
        selected = validity & (np.abs(xyz[:, 2] - height) <= self.get_parameter("surface_tolerance").value)
        # 输出仍保留原相机坐标和采集时间；只有筛选时使用odom。树冠等远离该高度的证据只留在3D层。
        self.semantic_publisher.publish(create_cloud(message.header, message.fields, points[selected]))


def main():
    rclpy.init()
    node = TerrainLayers()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
