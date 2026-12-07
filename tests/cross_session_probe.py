"""Record the authorized 480 s map / 300 s query localization, without map writes."""
from collections import Counter
from pathlib import Path
import json
import os
import signal
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rtabmap_msgs.msg import Info, MapData, MapGraph
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def main():
    output = Path(os.environ["MAP_RUN_OUTPUT"])
    (output / "query_frames").mkdir(exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("cross_session_probe")
    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
    counts = Counter()
    rows = {name: [] for name in ["info", "states", "odometry", "map_to_odom", "localization_poses", "graphs", "query_frames"]}
    info_log = (output / "info.jsonl").open("w", buffering=1)
    state_log = (output / "states.jsonl").open("w", buffering=1)
    last_transform = [None]
    last_info_stamp = [None]
    last_odom_stamp = [None]
    saved_queries = set()
    running = [True]
    signal.signal(signal.SIGUSR1, lambda *_: running.__setitem__(0, False))

    def info(msg):
        counts["info"] += 1
        row = {"stamp": msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
               "clock_ns": node.get_clock().now().nanoseconds, "wall_ns": time.time_ns(),
               "ref_id": msg.ref_id, "loop_closure_id": msg.loop_closure_id,
               "proximity_detection_id": msg.proximity_detection_id,
               "stats": dict(zip(msg.stats_keys, msg.stats_values))}
        rows["info"].append(row)
        last_info_stamp[0] = row["stamp"]
        info_log.write(json.dumps(row) + "\n")

    def state(msg):
        counts["state"] += 1
        row = json.loads(msg.data)
        row.update(clock_ns=node.get_clock().now().nanoseconds, wall_ns=time.time_ns())
        rows["states"].append(row)
        state_log.write(json.dumps(row) + "\n")

    def odom(msg):
        counts["lio_odom"] += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        rows["odometry"].append([stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        last_odom_stamp[0] = stamp

    def tf(msg):
        for item in msg.transforms:
            if item.header.frame_id == "map" and item.child_frame_id == "odom":
                counts["map_to_odom_messages"] += 1
                t, q = item.transform.translation, item.transform.rotation
                values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
                if values != last_transform[0]:
                    rows["map_to_odom"].append({
                        "stamp": item.header.stamp.sec + item.header.stamp.nanosec / 1e9,
                        "clock_ns": node.get_clock().now().nanoseconds, "wall_ns": time.time_ns(),
                        "position": list(values[:3]), "quaternion": list(values[3:])})
                    last_transform[0] = values

    def localization_pose(msg):
        counts["localization_pose"] += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        rows["localization_poses"].append({
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
            "clock_ns": node.get_clock().now().nanoseconds, "wall_ns": time.time_ns(),
            "frame": msg.header.frame_id, "position": [p.x, p.y, p.z],
            "quaternion": [q.x, q.y, q.z, q.w], "covariance": list(msg.pose.covariance)})

    def graph(msg):
        counts["map_graph"] += 1
        t, q = msg.map_to_odom.translation, msg.map_to_odom.rotation
        links = []
        for link in msg.links:
            lt, lq = link.transform.translation, link.transform.rotation
            links.append({"from_id": link.from_id, "to_id": link.to_id, "type": link.type,
                          "transform": {"position": [lt.x, lt.y, lt.z], "quaternion": [lq.x, lq.y, lq.z, lq.w]},
                          "information": list(link.information)})
        rows["graphs"].append({
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
            "clock_ns": node.get_clock().now().nanoseconds, "wall_ns": time.time_ns(),
            "ids": list(msg.poses_id),
            "positions": [[p.position.x, p.position.y, p.position.z] for p in msg.poses],
            "quaternions": [[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] for p in msg.poses],
            "map_to_odom": {"position": [t.x, t.y, t.z], "quaternion": [q.x, q.y, q.z, q.w]},
            "links": links})

    def map_data(msg):
        counts["map_data"] += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        # Reference recording is later in UTC: match current header, not max node timestamp.
        for item in msg.nodes:
            key = (item.id, item.stamp)
            if abs(item.stamp - stamp) < 0.1 and item.data.left_compressed and key not in saved_queries:
                path = "query_frames/" + str(round(item.stamp * 1e9)) + ".jpg"
                (output / path).write_bytes(bytes(item.data.left_compressed))
                rows["query_frames"].append({"stamp": item.stamp, "id": item.id, "path": path,
                                             "rgb_bytes": len(item.data.left_compressed)})
                saved_queries.add(key)

    node.create_subscription(Info, "/rtabmap/info", info, qos)
    node.create_subscription(String, "/localization/state", state,
                             QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, "/lio/odom", odom, qos)
    node.create_subscription(TFMessage, "/tf", tf, qos)
    node.create_subscription(PoseWithCovarianceStamped, "/rtabmap/localization_pose", localization_pose, qos)
    node.create_subscription(MapGraph, "/rtabmap/mapGraph", graph, qos)
    node.create_subscription(MapData, "/rtabmap/mapData", map_data, qos)
    started = time.monotonic()
    next_status = started
    while running[0]:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() >= next_status:
            status = {"wall_elapsed_s": time.monotonic() - started,
                      "clock_ns": node.get_clock().now().nanoseconds, "counts": counts,
                      "last_info_stamp": last_info_stamp[0], "last_odom_stamp": last_odom_stamp[0],
                      "last_state": rows["states"][-1:]}
            (output / "progress.json").write_text(json.dumps(status, indent=2))
            print(json.dumps(status), flush=True)
            next_status = time.monotonic() + 10
    info_log.close()
    state_log.close()
    node.destroy_node()
    rclpy.shutdown()
    for name, data in rows.items():
        (output / (name + ".json")).write_text(json.dumps(data))
    summary = {"counts": counts, "last_state": rows["states"][-1:],
               "visual_count": sum(row["loop_closure_id"] > 0 for row in rows["info"]),
               "proximity_count": sum(row["proximity_detection_id"] > 0 for row in rows["info"]),
               "correction_changes": len(rows["map_to_odom"]), "query_frames": len(rows["query_frames"])}
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
