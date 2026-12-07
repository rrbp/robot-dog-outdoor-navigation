"""Record source-time freshness, online map snapshots and native loop evidence."""
import csv
import os
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from rtabmap_msgs.msg import Info, MapGraph

out = Path(os.environ["ONLINE_STRIDE_OUT"])
rclpy.init()
node = rclpy.create_node("online_stride2_probe")
start = int(os.environ.get("ONLINE_SOURCE_START_NS", "1793847187053159200"))
map_topic = os.environ.get("ONLINE_MAP_TOPIC", "/rtabmap/map")
clock = 0
clock_log = -1
snapshot = -1
last_grid = None
last_graph = None
running = True

files = {name: (out / (name + ".csv")).open("w", newline="", buffering=1)
         for name in ("clock", "map", "info", "graph", "odom")}
writers = {name: csv.writer(stream) for name, stream in files.items()}
for name, columns in {
    "clock": ("source_ns", "mono_ns"),
    "map": ("width", "height", "cell_m", "x", "y", "free", "occupied", "unknown"),
    "info": ("ref_id", "loop_id", "proximity_id", "core_ms", "update_map_ms", "total_ms"),
    "graph": ("nodes", "latest_id", "common_nodes", "pose_shift_max_m",
              "pose_shift_over_1cm", "map_odom_x", "map_odom_y", "map_odom_z"),
    "odom": ("x", "y", "z"),
}.items():
    writers[name].writerow(columns if name == "clock" else
                           ("source_ns", "mono_ns", "clock_ns") + columns)


def stamp(msg):
    return msg.sec * 10**9 + msg.nanosec


def on_clock(msg):
    global clock, clock_log
    clock = stamp(msg.clock)
    tick = (clock - start) // 10**9
    if tick > clock_log:
        clock_log = tick
        writers["clock"].writerow((clock, time.monotonic_ns()))


def on_grid(msg):
    global snapshot, last_grid
    source = stamp(msg.header.stamp)
    now = time.monotonic_ns()
    grid = np.frombuffer(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
    origin = msg.info.origin.position
    count = np.bincount(grid.ravel().astype(np.int16) + 1, minlength=102)
    writers["map"].writerow((source, now, clock, msg.info.width, msg.info.height,
                             msg.info.resolution, origin.x, origin.y, count[1], count[101], count[0]))
    last_grid = dict(grid=grid.copy(), origin=(origin.x, origin.y),
                     cell_m=msg.info.resolution, source_ns=source, clock_ns=clock, mono_ns=now)
    step = max(0, (source - start) // (60 * 10**9))
    if step > snapshot:
        snapshot = step
        np.savez(out / f"map_{step * 60:03d}s.npz", **last_grid)


def on_info(msg):
    stats = dict(zip(msg.stats_keys, msg.stats_values))
    writers["info"].writerow((stamp(msg.header.stamp), time.monotonic_ns(), clock,
                              msg.ref_id, msg.loop_closure_id, msg.proximity_detection_id,
                              *(stats.get("RtabmapROS/" + key + "/ms", "")
                                for key in ("TimeRtabmap", "TimeUpdatingMaps", "TimeTotal"))))


def on_graph(msg):
    global last_graph
    current = {node_id: (pose.position.x, pose.position.y, pose.position.z)
               for node_id, pose in zip(msg.poses_id, msg.poses)}
    common = current.keys() & last_graph.keys() if last_graph else ()
    shift = np.linalg.norm(np.array([current[i] for i in common]) -
                           np.array([last_graph[i] for i in common]), axis=1) if common else np.empty(0)
    t = msg.map_to_odom.translation
    writers["graph"].writerow((stamp(msg.header.stamp), time.monotonic_ns(), clock, len(current),
                               max(current, default=0), len(common), shift.max(initial=0),
                               np.count_nonzero(shift > 0.01), t.x, t.y, t.z))
    last_graph = current


def on_odom(msg):
    p = msg.pose.pose.position
    writers["odom"].writerow((stamp(msg.header.stamp), time.monotonic_ns(), clock, p.x, p.y, p.z))


def stop(*_):
    global running
    running = False


signal.signal(signal.SIGUSR1, stop)
latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
node.create_subscription(OccupancyGrid, map_topic, on_grid, latched)
node.create_subscription(Info, "/rtabmap/info", on_info, 100)
node.create_subscription(MapGraph, "/rtabmap/mapGraph", on_graph, 20)
node.create_subscription(Odometry, "/lio/odom", on_odom, 100)
while not node.count_publishers(map_topic) or not node.count_publishers("/lio/odom"):
    rclpy.spin_once(node, timeout_sec=0.1)
(out / "probe_ready").touch()
while running:
    rclpy.spin_once(node, timeout_sec=0.1)
if last_grid is not None:
    np.savez(out / "map_final.npz", **last_grid)
if last_graph:
    np.savez(out / "graph_final.npz", ids=list(last_graph), xyz=list(last_graph.values()))
for stream in files.values():
    stream.close()
node.destroy_node()
rclpy.shutdown()
