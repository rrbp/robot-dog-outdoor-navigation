"""Publish saved artifacts only; no sensor, mapping, localization or annotation writes."""
from copy import deepcopy
import json
import os
import sqlite3

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from grid_map_msgs.msg import GridMap
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from export_saved_viewer import MAP, LOCAL, CLASSES, SURFACE_POINT_LIMIT, read_grid
from outdoor_navigation.terrain_layers import derive_layers

VIEW = os.environ["SAVED_MAP_VIEW"]  # global or local; no map/odom identity transform.


def add_derived(message):
    encoded = message.data[message.layers.index("elevation")]
    shape = (encoded.layout.dim[1].size, encoded.layout.dim[0].size)
    start = (message.outer_start_index, message.inner_start_index)
    elevation = np.roll(np.asarray(encoded.data).reshape(shape, order="F"), (-start[0], -start[1]), axis=(0, 1))
    valid = np.isfinite(elevation)
    if "is_valid" in message.layers:
        values = message.data[message.layers.index("is_valid")].data
        valid &= np.roll(np.asarray(values).reshape(shape, order="F"), (-start[0], -start[1]), axis=(0, 1)) > .5
    slope, difference = derive_layers(elevation, valid, message.info.resolution)
    for name, values in [("slope_rad", slope), ("neighbor_height_difference", difference)]:
        layer = deepcopy(encoded)
        layer.data = np.roll(values, start, axis=(0, 1)).flatten(order="F").tolist()
        message.layers.append(name)
        message.data.append(layer)
    return message


def main():
    rclpy.init()
    node = rclpy.create_node("saved_map_viewer")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = []
    if VIEW == "local":
        grid = add_derived(read_grid(LOCAL, "mcap"))
        messages = [(GridMap, "/saved_map/local", grid)]
    else:
        grid = add_derived(read_grid(MAP / "global_elevation_bag", "sqlite3"))
        header = Header(frame_id="map")
        surface = np.load(MAP / "semantic_surfaces.npz")["points"]
        surface = surface[::int(np.ceil(len(surface) / SURFACE_POINT_LIMIT))]
        palette = np.array([[161, 102, 191], [242, 150, 189], [171, 176, 181],
                            [82, 173, 97], [176, 168, 89], [99, 145, 194]], dtype=np.uint32)
        colors = palette[np.argmax(surface[:, 3:], axis=1)]
        rgb = ((colors[:, 0] << 16) | (colors[:, 1] << 8) | colors[:, 2]).view(np.float32)
        fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(["x", "y", "z"] + CLASSES + ["rgb"])]
        cloud = create_cloud(header, fields, np.column_stack([surface, rgb]))
        with (MAP / "global_ground.pcd").open("rb") as stream:
            while stream.readline().strip() != b"DATA binary":
                pass
            ground = np.frombuffer(stream.read(), dtype="<f4").reshape(-1, 3)
        ground_cloud = create_cloud(header, fields[:3], ground)
        poses = json.loads((MAP / "semantic_keyframes/optimized_poses.json").read_text())
        positions = {int(key): np.asarray(value)[:3, 3].tolist() for key, value in poses.items()}
        database = sqlite3.connect("file:" + str(MAP / "rtabmap.db") + "?mode=ro", uri=True)
        edges = sorted({(min(a, b), max(a, b), kind) for a, b, kind in database.execute("SELECT from_id,to_id,type FROM Link")
                        if a in positions and b in positions})
        database.close()
        markers = MarkerArray()
        for kind, name, color in [(0, "sequential", [.4, .9, .9]), (1, "visual_loop", [1., .6, .3]), (2, "spatial_proximity", [.7, .5, .9])]:
            marker = Marker(header=header, ns=name, id=kind, type=Marker.LINE_LIST, action=Marker.ADD)
            marker.pose.orientation.w = 1.
            marker.scale.x = .025
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = *color, 1.
            marker.points = [Point(x=x, y=y, z=z) for a, b, t in edges if t == kind for x, y, z in [positions[a], positions[b]]]
            markers.markers.append(marker)
        annotations = yaml.safe_load((MAP / "annotations.yaml").read_text())["annotations"]
        for i, annotation in enumerate(annotations):
            points = annotation["vertices"]
            marker = Marker(header=header, ns="interface_test_annotations", id=i, type=Marker.POINTS, action=Marker.ADD)
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = .13
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .8, .25, 1.
            marker.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in points]
            if annotation["type"] == "polygon":
                marker.type = Marker.LINE_STRIP
                marker.scale.x = .04
                marker.points.append(marker.points[0])
            markers.markers.append(marker)
            text = deepcopy(marker)
            text.ns = "annotation_names"
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position = deepcopy(marker.points[0])
            text.pose.position.z += .2
            text.scale.z = .15
            text.points = []
            text.text = annotation["name"] + " (interface test)"
            markers.markers.append(text)
        messages = [(GridMap, "/saved_map/global", grid), (PointCloud2, "/saved_map/surface", cloud),
                    (PointCloud2, "/saved_map/ground", ground_cloud), (MarkerArray, "/saved_map/markers", markers)]
    for kind, topic, message in messages:
        publisher = node.create_publisher(kind, topic, qos)
        publishers.append(publisher)
        publisher.publish(message)
    node.get_logger().info("Saved " + VIEW + " artifacts only; transient-local topics /saved_map/*")
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
