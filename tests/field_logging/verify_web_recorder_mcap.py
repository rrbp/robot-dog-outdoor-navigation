"""Record and read synthetic web-field evidence with the installed Jazzy MCAP plugin."""
from collections import Counter
import json
import os
from pathlib import Path
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, TransformStamped, Twist
from nav2_msgs.msg import Costmap, CostmapMetaData, CostmapUpdate
from nav_msgs.msg import Path as NavPath
from rcl_interfaces.msg import ParameterEvent
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_msgs.msg import TFMessage
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "application"), str(ROOT / "application/web_console")]

from workflow import Workflow


def main():
    os.environ.update(ROS_DOMAIN_ID="95", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_STATIC_PEERS="")
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    with tempfile.TemporaryDirectory(prefix="web_field_recorder_") as temporary:
        workflow = Workflow(Path(temporary), None, use_sim_time=False)
        workflow.state["session_id"] = "synthetic"
        rclpy.init()
        node = rclpy.create_node("web_field_recorder_smoke")
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        tf_pub = node.create_publisher(TFMessage, "/tf_static", transient)
        stamp = node.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = "synthetic_map", stamp
        pose.pose.position.x, pose.pose.orientation.w = 3.25, 1.0
        plan = NavPath(header=pose.header, poses=[pose])
        transform = TransformStamped()
        transform.header = pose.header
        transform.child_frame_id = "synthetic_recorder_child"
        transform.transform.rotation.w = 1.0
        # A transient-local transform published before the recorder must be recoverable.
        tf_message = TFMessage(transforms=[transform])
        tf_pub.publish(tf_message)

        live = {
            "/plan_smoothed": (NavPath, plan, 10),
            "/grid_nav/cmd_vel": (Twist, Twist(), 10),
            "/navigation/obstacles": (PointCloud2, create_cloud_xyz32(pose.header, [(1.0, 2.0, 0.5)]), 10),
            "/local_costmap/published_footprint": (
                PolygonStamped,
                PolygonStamped(header=pose.header),
                10,
            ),
        }
        live["/local_costmap/published_footprint"][1].polygon.points = [
            Point32(x=0.36, y=0.22), Point32(x=-0.36, y=0.22), Point32(x=-0.36, y=-0.22),
        ]
        for scope, resolution in (("local", 0.05), ("global", 0.30)):
            full = Costmap(header=pose.header, metadata=CostmapMetaData(
                resolution=resolution, size_x=2, size_y=2, origin=pose.pose,
            ), data=[0, 254, 255, 93])
            update = CostmapUpdate(header=pose.header, x=1, y=1, size_x=1, size_y=1, data=[254])
            live[f"/{scope}_costmap/costmap_raw"] = (Costmap, full, transient)
            live[f"/{scope}_costmap/costmap_raw_updates"] = (CostmapUpdate, update, transient)
        publishers = [(node.create_publisher(kind, topic, qos), msg)
                      for topic, (kind, msg, qos) in live.items()]
        expected = {
            topic: (kind, deserialize_message(serialize_message(msg), kind))
            for topic, (kind, msg, _) in live.items()
        }
        expected["/tf_static"] = (TFMessage, tf_message)

        try:
            workflow._start_field_bag()
            process, log = workflow.children["field_bag"]
            try:
                deadline = time.monotonic() + 20
                while not (tf_pub.get_subscription_count()
                           and node.count_subscribers("/parameter_events")
                           and all(pub.get_subscription_count() for pub, _ in publishers)):
                    assert process.poll() is None, f"recorder exited {process.returncode}"
                    assert time.monotonic() < deadline, "recorder failed to discover all synthetic topics"
                    rclpy.spin_once(node, timeout_sec=0.1)
                node.declare_parameter("synthetic_recorder_check", 208)
                for _ in range(5):
                    for publisher, message in publishers:
                        publisher.publish(message)
                    rclpy.spin_once(node, timeout_sec=0.1)
            finally:
                workflow._stop_field_bag()

            recording = workflow.state["field_recording"]
            assert recording["status"] == "saved", recording
            assert process.returncode == 0 and process.poll() == 0
            bag = Path(temporary) / recording["bag"]
            metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
            assert metadata["storage_identifier"] == "mcap"
            assert all((bag / name).is_file() for name in metadata["relative_file_paths"])

            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
            counts = Counter()
            recorded_parameter = False
            while reader.has_next():
                topic, payload, _ = reader.read_next()
                counts[topic] += 1
                if topic in expected:
                    kind, message = expected[topic]
                    assert deserialize_message(payload, kind) == message, topic
                if topic == "/parameter_events":
                    event = deserialize_message(payload, ParameterEvent)
                    recorded_parameter |= any(
                        p.name == "synthetic_recorder_check" and p.value.integer_value == 208
                        for p in event.new_parameters
                    )
            assert all(counts[topic] > 0 for topic in expected), counts
            assert recorded_parameter
            assert sum(counts.values()) == metadata["message_count"]
            print(json.dumps({"domain": 95, "discovery": "LOCALHOST", "storage": "mcap",
                              "recorder_exit": process.returncode, "counts": counts}, sort_keys=True))
        except Exception:
            recording = workflow.state["field_recording"]
            log = (Path(temporary) / recording["bag"]).with_name("recorder.log")
            if log.is_file():
                print(log.read_text(), file=sys.stderr)
            raise
        finally:
            workflow.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
