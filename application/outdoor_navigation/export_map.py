"""Export RTAB's optimized ground observations, with unknown grid cells retained."""
from pathlib import Path
import json

import numpy as np
import rclpy
import rosbag2_py
from grid_map_msgs.msg import GridMap
from rclpy.node import Node
from rclpy.serialization import serialize_message
from rtabmap_msgs.srv import PublishMap
from scipy.stats import binned_statistic_2d
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from std_srvs.srv import Trigger

from outdoor_navigation.terrain_layers import derive_layers


class ExportMap(Node):
    def __init__(self):
        super().__init__("export_map")
        self.declare_parameter("output_directory", "/home/zhaolab/outdoor_navigation/maps/site_v1")
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("wait_for_semantics", True)
        self.done = False
        self.requested = False
        self.cloud = None
        self.create_subscription(PointCloud2, "/rtabmap/cloud_ground", self.ground_cloud, 1)
        if self.get_parameter("wait_for_semantics").value:
            self.semantic_client = self.create_client(Trigger, "/semantics/finalize")
            self.semantic_client.wait_for_service()
            self.semantic_future = self.semantic_client.call_async(Trigger.Request())
        else:
            self.semantic_future = None
        self.client = self.create_client(PublishMap, "/rtabmap/rtabmap/publish_map")
        self.client.wait_for_service()
        self.request_timer = self.create_timer(2.0, self.request_map)
        self.create_timer(1.0, self.write)

    def request_map(self):
        if self.semantic_future is not None and not self.semantic_future.done():
            return
        if self.semantic_future is not None:
            self.get_logger().info("Final semantic snapshot: " + self.semantic_future.result().message)
        self.cloud = None
        self.map_future = self.client.call_async(PublishMap.Request(global_map=True, optimized=True, graph_only=False))
        self.requested = True
        self.request_timer.cancel()

    def ground_cloud(self, message):
        self.cloud = message

    def write(self):
        if not self.requested or self.cloud is None or not self.map_future.done() or self.done:
            return
        self.map_future.result()
        directory = Path(self.get_parameter("output_directory").value)
        directory.mkdir(parents=True, exist_ok=True)
        xyz = read_points_numpy(self.cloud, field_names=["x", "y", "z"], skip_nans=True)
        resolution = self.get_parameter("resolution").value
        lower = np.floor(xyz[:, :2].min(axis=0) / resolution) * resolution
        upper = (np.floor(xyz[:, :2].max(axis=0) / resolution) + 1) * resolution
        edges = [np.arange(lower[i], upper[i] + resolution * 0.5, resolution) for i in [0, 1]]
        # 一个XY格可能有多次地面分割观测；保留中位高度和观测分散度，不称为真实地面或传感器精度。
        elevation = binned_statistic_2d(xyz[:, 0], xyz[:, 1], xyz[:, 2], statistic="median", bins=edges).statistic
        count = binned_statistic_2d(xyz[:, 0], xyz[:, 1], xyz[:, 2], statistic="count", bins=edges).statistic
        spread = binned_statistic_2d(xyz[:, 0], xyz[:, 1], xyz[:, 2], statistic="std", bins=edges).statistic ** 2
        valid = count > 0
        slope, difference = derive_layers(elevation, valid, resolution)
        layers = {"elevation": elevation, "is_valid": valid.astype(float), "sample_count": count,
                  "height_spread": spread, "slope_rad": slope, "neighbor_height_difference": difference}
        np.savez_compressed(directory / "simplified_terrain.npz", **layers, xy_min=lower, resolution=resolution)
        np.savez_compressed(directory / "rtab_ground_points.npz", xyz=xyz)
        # 原生grid_map_pcl下一步直接读取标准PCD；不把自写中位数格图冒称原生输出。
        with (directory / "global_ground.pcd").open("wb") as stream:
            stream.write(("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                          f"WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n").encode())
            stream.write(xyz.astype("<f4").tobytes())
        (directory / "simplified_terrain.json").write_text(json.dumps({"frame": self.cloud.header.frame_id,
            "source": "/rtabmap/cloud_ground after optimized publish_map", "xy_min": lower.tolist(),
            "resolution_m": resolution, "array_axes": ["increasing x", "increasing y"],
            "height_spread": "sample variance of retained RTAB ground cloud points, not estimator covariance",
            "unknown": "elevation/slope/difference NaN; validity=0; count=0"}, indent=2))
        grid = GridMap(header=self.cloud.header)
        grid.info.resolution = resolution
        grid.info.length_x, grid.info.length_y = (upper - lower).tolist()
        grid.info.pose.position.x, grid.info.pose.position.y = ((lower + upper) / 2).tolist()
        grid.info.pose.orientation.w = 1.0
        grid.layers = list(layers)
        grid.basic_layers = ["elevation"]
        for array in layers.values():
            rows, cols = array.shape
            encoded = Float32MultiArray()
            encoded.layout.dim = [MultiArrayDimension(label="column_index", size=cols, stride=rows * cols),
                                  MultiArrayDimension(label="row_index", size=rows, stride=rows)]
            # npz从最小XY递增；GridMap从最大XY递减，两个轴反向后再按列存储。
            encoded.data = array[::-1, ::-1].astype(np.float32).flatten(order="F").tolist()
            grid.data.append(encoded)
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(directory / "simplified_terrain_bag"), storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
        writer.create_topic(rosbag2_py.TopicMetadata(id=0, name="/terrain/global_simplified", type="grid_map_msgs/msg/GridMap", serialization_format="cdr"))
        writer.write("/terrain/global_simplified", serialize_message(grid), self.get_clock().now().nanoseconds)
        self.done = True
        self.get_logger().info("Exported optimized ground observations and derived terrain to " + str(directory))


def main():
    rclpy.init()
    node = ExportMap()
    while not node.done:
        rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown()
