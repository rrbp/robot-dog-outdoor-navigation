"""One asynchronous model; camera-local records remain relocatable after loop closure."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import hashlib
import json

import cv2
import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from rtabmap_msgs.msg import MapData, MapGraph, RGBDImage
from rtabmap_msgs.srv import GetMap
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from transformers import SegformerImageProcessor, SegformerForSemanticSegmentation


FIELDS = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
          for index, name in enumerate(["x", "y", "z", "road", "sidewalk", "building", "vegetation", "terrain", "other"])]


class SemanticMapping(Node):
    def __init__(self):
        super().__init__("semantic_mapping")
        for name, value in [("mode", "mapping"), ("map_directory", "/home/zhaolab/outdoor_navigation/maps/site_v1"),
                            ("model_directory", "/home/zhaolab/outdoor_navigation/models/segformer_b0"),
                            ("device", "cuda"), ("pixel_stride", 4), ("max_depth", 8.0), ("inference_period", 1.0),
                            ("max_live_age", 3.0)]:
            self.declare_parameter(name, value)
        self.mode = self.get_parameter("mode").value
        self.directory = Path(self.get_parameter("map_directory").value) / "semantic_keyframes"
        self.records = {}
        if self.mode == "mapping":
            self.directory.mkdir(parents=True, exist_ok=True)
            for path in self.directory.glob("*.npz"):
                with np.load(path) as record:
                    self.records[int(path.stem)] = (record["points"], record["base_from_camera"])
        self.seen = set(self.records)
        self.queue = deque()
        self.poses = {}
        self.future = None
        self.final_snapshot = None
        self.finalize_future = None
        self.last_inference_age = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.bridge = CvBridge()
        self.processing_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.device = self.get_parameter("device").value
        model_path = self.get_parameter("model_directory").value
        self.processor = SegformerImageProcessor.from_pretrained(model_path, local_files_only=True)
        self.model = SegformerForSemanticSegmentation.from_pretrained(model_path, local_files_only=True).to(self.device).eval()
        self.publisher = self.create_publisher(PointCloud2, "/semantics/points", 1)
        self.global_publisher = self.create_publisher(PointCloud2, "/semantics/map_points", 1)
        self.status_publisher = self.create_publisher(String, "/semantics/status", 1)
        if self.mode == "mapping":
            self.map_client = self.create_client(GetMap, "/rtabmap/rtabmap/get_map_data")
            # The waiting service must not hold the timer/client callback group.
            self.create_service(Trigger, "/semantics/finalize", self.finalize,
                                callback_group=MutuallyExclusiveCallbackGroup())
            self.create_subscription(MapData, "/rtabmap/mapData", self.map_data, 10)
            self.create_subscription(MapGraph, "/rtabmap/mapGraph", self.graph, 10)
            self.create_timer(5.0, self.publish_global, clock=self.processing_clock)
        else:
            self.create_subscription(RGBDImage, "/rtabmap/rgbd_image", self.rgbd, 10)
        # bag暂停后仍要处理完历史队列；采集年龄仍使用ROS时间，任务调度使用单调墙钟。
        self.create_timer(self.get_parameter("inference_period").value, self.process_queue, clock=self.processing_clock)

    def map_data(self, message):
        if self.final_snapshot is not None:
            return
        for node in message.nodes:
            # 中间负ID没有关键帧图像；已处理的ID只由优化图改变位置，不重新推理。
            if node.id > 0 and node.weight >= 0 and node.id not in self.seen:
                self.seen.add(node.id)
                self.queue.append(node)

    def rgbd(self, message):
        # 定位只取最新观测用于局部语义，不修改参考地图或参考关键帧。
        self.queue.clear()
        self.queue.append(message)

    def graph(self, message):
        if self.final_snapshot is not None:
            return
        self.poses = {}
        for node_id, pose in zip(message.poses_id, message.poses):
            matrix = np.eye(4)
            q = pose.orientation
            matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            p = pose.position
            matrix[:3, 3] = [p.x, p.y, p.z]
            self.poses[node_id] = matrix
        (self.directory / "optimized_poses.json").write_text(json.dumps({str(k): v.tolist() for k, v in sorted(self.poses.items())}))

    async def finalize(self, request, response):
        # RTAB must already be paused. This response contains both the final graph
        # and all its stored observations, so an old empty-queue status is irrelevant.
        data = (await self.map_client.call_async(GetMap.Request(global_map=True, optimized=True, graph_only=False))).data
        self.final_snapshot = None
        self.map_data(data)
        self.graph(data.graph)
        node_ids = sorted(node.id for node in data.nodes if node.id > 0 and node.weight >= 0 and node.id in self.poses)
        self.final_snapshot = {"graph_sha256": hashlib.sha256((self.directory / "optimized_poses.json").read_bytes()).hexdigest(),
                               "node_ids": node_ids}
        self.finalize_future = Future()
        await self.finalize_future
        (self.directory / "snapshot.json").write_text(json.dumps(self.final_snapshot, indent=2))
        response.success, response.message = True, json.dumps(self.final_snapshot)
        return response

    def process_queue(self):
        if self.future is not None and self.future.done():
            node_id, header, points, base_from_camera = self.future.result()
            self.last_inference_age = (self.get_clock().now().nanoseconds - header.stamp.sec * 1_000_000_000 - header.stamp.nanosec) / 1e9
            # 历史关键帧始终保留，但超过实时窗口的结果不再注入当前滚动高程图。
            if self.last_inference_age <= self.get_parameter("max_live_age").value:
                self.publisher.publish(create_cloud(header, FIELDS, points))
            if self.mode == "mapping":
                self.records[node_id] = (points, base_from_camera)
                np.savez_compressed(self.directory / f"{node_id}.npz", points=points, base_from_camera=base_from_camera,
                                    stamp_ns=header.stamp.sec * 1_000_000_000 + header.stamp.nanosec,
                                    classes=np.array(["road", "sidewalk", "building", "vegetation", "terrain", "other"]))
            self.future = None
        if self.future is None and self.queue:
            self.future = self.worker.submit(self.infer, self.queue.popleft())
        if (self.finalize_future is not None and not self.finalize_future.done()
                and self.future is None and not self.queue
                and set(self.final_snapshot["node_ids"]) <= self.records.keys()):
            self.finalize_future.set_result(True)
        self.status_publisher.publish(String(data=json.dumps({"queued": len(self.queue), "busy": self.future is not None,
                                                            "saved_keyframes": len(self.records), "last_inference_age_s": self.last_inference_age})))

    def infer(self, message):
        if self.mode == "mapping":
            data = message.data
            rgb = cv2.cvtColor(cv2.imdecode(np.asarray(data.left_compressed, dtype=np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
            # RTAB把32FC1的每像素4字节原样压成BGRA PNG；不是RGB颜色，也不是毫米。
            packed = cv2.imdecode(np.asarray(data.right_compressed, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
            depth = packed.view(np.float32).reshape(packed.shape[:2])
            camera = data.left_camera_info[0]
            transform = data.local_transform[0]
            q, t = transform.rotation, transform.translation
            base_from_camera = np.eye(4)
            base_from_camera[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            base_from_camera[:3, 3] = [t.x, t.y, t.z]
            node_id = message.id
            # RTAB 0.23.13 leaves embedded SensorData.header at zero in MapData.
            # Node.stamp is the stored keyframe observation time in Unix seconds.
            header = Header(stamp=Time(seconds=message.stamp).to_msg(), frame_id="camera_color_optical_frame")
        else:
            rgb = self.bridge.imgmsg_to_cv2(message.rgb, "rgb8")
            depth = self.bridge.imgmsg_to_cv2(message.depth, "32FC1")
            camera = message.rgb_camera_info
            node_id, base_from_camera = 0, None
            header = Header(stamp=message.depth.header.stamp, frame_id="camera_color_optical_frame")
        inputs = self.processor(images=rgb, return_tensors="pt").to(self.device)
        with torch.inference_mode():
            logits = self.model(**inputs).logits
            probabilities = torch.nn.functional.interpolate(logits, size=depth.shape, mode="bilinear", align_corners=False).softmax(dim=1)[0]
            # Cityscapes: road0/sidewalk1/building2/vegetation8/terrain9；其它14类概率相加。
            selected = probabilities[[0, 1, 2, 8, 9]]
            other = probabilities[[3, 4, 5, 6, 7, 10, 11, 12, 13, 14, 15, 16, 17, 18]].sum(dim=0, keepdim=True)
            six = torch.cat([selected, other], dim=0).permute(1, 2, 0).cpu().numpy()
        stride = self.get_parameter("pixel_stride").value
        v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
        z = depth[::stride, ::stride]
        valid = (z > 0.2) & (z < self.get_parameter("max_depth").value)
        # 相机光学坐标：z向前、x向图像右、y向下。例如u-cx=100px,fx=500px,z=2m时x=.4m。
        k = camera.k
        xyz = np.stack([(u - k[2]) * z / k[0], (v - k[5]) * z / k[4], z], axis=-1)
        points = np.concatenate([xyz[valid], six[::stride, ::stride][valid]], axis=1).astype(np.float32)
        return node_id, header, points, base_from_camera

    def publish_global(self):
        batches = []
        for node_id in self.records.keys() & self.poses.keys():
            points, base_from_camera = self.records[node_id]
            # 关键帧相机点→该帧机身→回环优化后的map。回环只换矩阵，原始概率不变。
            map_from_camera = self.poses[node_id] @ base_from_camera
            moved = points.copy()
            moved[:, :3] = points[:, :3] @ map_from_camera[:3, :3].T + map_from_camera[:3, 3]
            batches.append(moved)
        if batches:
            self.global_publisher.publish(create_cloud(Header(stamp=self.get_clock().now().to_msg(), frame_id="map"), FIELDS, np.concatenate(batches)))


def main():
    rclpy.init()
    node = SemanticMapping()
    rclpy.spin(node)
    node.worker.shutdown()
    node.destroy_node()
    rclpy.shutdown()
