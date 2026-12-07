"""Save actual RTAB/TF/state evidence from an authorized recorded-data replay."""
from collections import Counter
from pathlib import Path
import json
import os
import signal

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from grid_map_msgs.msg import GridMap
from rtabmap_msgs.msg import Info, MapData, MapGraph
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def main():
    output = Path(os.environ["MAP_RUN_OUTPUT"])
    rclpy.init()
    node = rclpy.create_node("map_replay_probe")
    counts, tf_edges = Counter(), Counter()
    tf_samples, odom_samples = {}, []
    info_rows, state_rows, nodes, graphs = [], [], {}, []
    terrain, semantics, semantic_map_samples = [], [], []
    lag_peak = 0.0
    running = [True]
    signal.signal(signal.SIGUSR1, lambda *_: running.__setitem__(0, False))
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)

    def info(msg):
        counts["info"] += 1
        info_rows.append({"stamp": msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                          "ref_id": msg.ref_id, "loop_closure_id": msg.loop_closure_id,
                          "proximity_detection_id": msg.proximity_detection_id,
                          "stats": dict(zip(msg.stats_keys, msg.stats_values))})

    def map_data(msg):
        counts["map_data"] += 1
        for item in msg.nodes:
            nodes[item.id] = {"weight": item.weight,
                              "rgb_bytes": len(item.data.left_compressed),
                              "depth_bytes": len(item.data.right_compressed)}

    def graph(msg):
        counts["map_graph"] += 1
        graphs.append({"stamp": msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                       "ids": list(msg.poses_id), "link_count": len(msg.links),
                       "positions": [[p.position.x, p.position.y, p.position.z] for p in msg.poses]})

    def state(msg):
        counts["state"] += 1
        row = json.loads(msg.data)
        row["clock_ns"] = node.get_clock().now().nanoseconds
        state_rows.append(row)

    def tf(msg):
        for item in msg.transforms:
            edge = item.header.frame_id + "->" + item.child_frame_id
            tf_edges[edge] += 1
            t, q = item.transform.translation, item.transform.rotation
            row = [item.header.stamp.sec + item.header.stamp.nanosec / 1e9, t.x, t.y, t.z, q.x, q.y, q.z, q.w]
            tf_samples.setdefault(edge, {"first": row})["last"] = row

    def odom(msg):
        nonlocal lag_peak
        counts["lio_odom"] += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        odom_samples.append([msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        lag = node.get_clock().now().nanoseconds * 1e-9 - odom_samples[-1][0]
        lag_peak = max(lag_peak, lag)
        if counts["lio_odom"] % 100 == 0:
            print(json.dumps({"lio_count": counts["lio_odom"], "lio_stamp": odom_samples[-1][0],
                              "clock_minus_lio_s": lag, "peak_lag_s": lag_peak}), flush=True)

    def grid(msg):
        counts["terrain_local"] += 1
        layers = {}
        for name, data in zip(msg.layers, msg.data):
            values = np.asarray(data.data)
            finite = values[np.isfinite(values)]
            layers[name] = {"finite": int(len(finite)), "positive": int(np.sum(finite > 0)),
                            "min": float(np.min(finite, initial=np.inf)), "max": float(np.max(finite, initial=-np.inf))}
        terrain.append({"frame": msg.header.frame_id, "resolution": msg.info.resolution, "layers": layers})

    def semantic_status(msg):
        semantics.append(json.loads(msg.data))

    def semantic_map(msg):
        counts["semantic_map"] += 1
        points = np.frombuffer(msg.data, dtype=np.float32).reshape(-1, 9)
        semantic_map_samples.append({"stamp": msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                                     "count": len(points), "first_points": points[:3].tolist()})

    node.create_subscription(Info, "/rtabmap/info", info, qos)
    node.create_subscription(MapData, "/rtabmap/mapData", map_data, qos)
    node.create_subscription(MapGraph, "/rtabmap/mapGraph", graph, qos)
    node.create_subscription(String, "/localization/state", state,
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(TFMessage, "/tf", tf, qos)
    node.create_subscription(Odometry, "/lio/odom", odom, qos)
    node.create_subscription(PointCloud2, "/lio/cloud_deskewed", lambda _: counts.update(["lio_cloud"]), qos)
    node.create_subscription(GridMap, "/terrain/local", grid, qos)
    node.create_subscription(PointCloud2, "/semantics/points", lambda _: counts.update(["semantic_points"]), qos)
    node.create_subscription(PointCloud2, "/semantics/ground_points", lambda _: counts.update(["semantic_ground"]), qos)
    node.create_subscription(PointCloud2, "/semantics/map_points", semantic_map, qos)
    node.create_subscription(String, "/semantics/status", semantic_status, qos)
    while running[0]:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    (output / "info.json").write_text(json.dumps(info_rows, indent=2))
    (output / "states.json").write_text(json.dumps(state_rows, indent=2))
    (output / "map_nodes.json").write_text(json.dumps(nodes, indent=2))
    (output / "graphs.json").write_text(json.dumps(graphs))
    (output / "terrain.json").write_text(json.dumps(terrain))
    (output / "semantics.json").write_text(json.dumps(semantics))
    (output / "semantic_map_samples.json").write_text(json.dumps(semantic_map_samples))
    (output / "odometry.json").write_text(json.dumps(odom_samples))
    summary = {"counts": counts, "tf_edges": tf_edges, "map_data_node_count": len(nodes), "clock_minus_lio_max_s": lag_peak,
               "visual_loops": [{k: v for k, v in row.items() if k != "stats"} for row in info_rows if row["loop_closure_id"] > 0],
               "proximity_count": sum(row["proximity_detection_id"] > 0 for row in info_rows),
               "states": dict(Counter(row["state"] for row in state_rows)),
               "last_state": state_rows[-1:], "last_terrain": terrain[-1:], "last_semantics": semantics[-1:],
               "tf_first_last": tf_samples}
    (output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
