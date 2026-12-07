"""Persist the actual native and derived GridMap messages from the export launch."""
from pathlib import Path
import json
import os

import numpy as np
import rclpy
from grid_map_msgs.msg import GridMap
from rclpy.qos import QoSProfile, DurabilityPolicy


def main():
    directory = Path(os.environ["MAP_DIRECTORY"])
    rclpy.init()
    node = rclpy.create_node("native_grid_export_probe")
    received = {}

    def grid(message, name):
        arrays = {layer: np.asarray(data.data, dtype=np.float32) for layer, data in zip(message.layers, message.data)}
        np.savez_compressed(directory / (name + ".npz"), **arrays)
        p = message.info.pose.position
        received[name] = {"frame": message.header.frame_id, "resolution": message.info.resolution,
                          "length_xy": [message.info.length_x, message.info.length_y], "center_xyz": [p.x, p.y, p.z],
                          "outer_start_index": message.outer_start_index, "inner_start_index": message.inner_start_index,
                          "layers": {layer: {"finite": int(np.isfinite(values).sum()), "size": len(values)}
                                     for layer, values in arrays.items()},
                          "layout": [[{"label": d.label, "size": d.size, "stride": d.stride} for d in data.layout.dim]
                                     for data in message.data]}

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(GridMap, "/terrain/global", lambda msg: grid(msg, "native_global"), qos)
    node.create_subscription(GridMap, "/terrain/global_derived", lambda msg: grid(msg, "native_global_derived"), qos)
    while len(received) < 2:
        rclpy.spin_once(node)
    (directory / "native_global_summary.json").write_text(json.dumps(received, indent=2))
    print(json.dumps(received, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
