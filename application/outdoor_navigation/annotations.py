"""Map-frame points/polygons tied to a frozen RTAB database version."""
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_srvs.srv import Trigger
from rtabmap_msgs.srv import SetLabel
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker, MarkerArray
from outdoor_navigation.map_catalog import export_catalog


class Annotations(Node):
    def __init__(self):
        super().__init__("annotations")
        for name, value in [("map_version", "site_v1"), ("annotation_name", "point_1"),
                            ("annotation_type", "point"), ("output_directory", "/home/zhaolab/outdoor_navigation/maps/site_v1"),
                            ("input_file", ""), ("rtab_node_id", 0), ("planar_editing", False), ("map_meta", "")]:
            self.declare_parameter(name, value)
        self.items = {}
        self.vertices = []
        input_file = self.get_parameter("input_file").value
        if input_file:
            document = yaml.safe_load(Path(input_file).read_text())
            self.items = {item["name"]: item for item in document["annotations"]}
        self.server = InteractiveMarkerServer(self, "annotations/interactive")
        self.publisher = self.create_publisher(MarkerArray, "/annotations/markers", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PointStamped, "/clicked_point", self.clicked, 10)
        self.create_subscription(PoseStamped, "/annotations/ground_point", self.ground_point, 10)
        self.create_service(Trigger, "/annotations/finish", self.finish)
        self.create_service(Trigger, "/annotations/save", self.save)
        self.create_service(Trigger, "/annotations/delete", self.delete)
        self.create_service(Trigger, "/annotations/clear_draft", self.clear_draft)
        self.create_service(Trigger, "/annotations/label_keyframe", self.label_keyframe,
                            callback_group=ReentrantCallbackGroup())
        self.label_client = self.create_client(SetLabel, "/rtabmap/rtabmap/set_label", callback_group=ReentrantCallbackGroup())
        self.redraw()

    def clicked(self, message):
        # RViz Fixed Frame必须为map。点和多边形顶点均保存实际点击的三维米制位置。
        self.vertices.append([message.point.x, message.point.y, message.point.z])
        self.redraw()

    def ground_point(self, message):
        # RViz 2D Goal Pose projects onto the Fixed Frame XY plane; orientation is not an annotation.
        p = message.pose.position
        self.vertices.append([p.x, p.y, 0.0])
        self.redraw()

    def feedback(self, message):
        if message.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            name, index = message.marker_name.rsplit("/", 1)
            vertices = self.vertices if name == "draft" else self.items[name]["vertices"]
            p = message.pose.position
            z = 0.0 if self.get_parameter("planar_editing").value else p.z
            vertices[int(index)] = [p.x, p.y, z]
            self.redraw()

    def finish(self, request, response):
        name = self.get_parameter("annotation_name").value
        self.items[name] = {**self.items.get(name, {}), "name": name, "type": self.get_parameter("annotation_type").value,
                            "vertices": self.vertices, "map_version": self.get_parameter("map_version").value}
        self.vertices = []
        self.redraw()
        response.success, response.message = True, "Finished " + name
        return response

    def save(self, request, response):
        directory = Path(self.get_parameter("output_directory").value)
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / "annotations.yaml"
        path.write_text(yaml.safe_dump({"frame": "map", "units": "m", "map_version": self.get_parameter("map_version").value,
                                       "annotations": list(self.items.values())}, sort_keys=False), encoding="utf-8")
        if self.get_parameter("map_meta").value:
            export_catalog(self.get_parameter("map_meta").value)
        response.success, response.message = True, str(path)
        return response

    def delete(self, request, response):
        del self.items[self.get_parameter("annotation_name").value]
        self.redraw()
        response.success, response.message = True, "Deleted named annotation; save persists the edit"
        return response

    def clear_draft(self, request, response):
        self.vertices = []
        self.redraw()
        response.success, response.message = True, "Cleared draft"
        return response

    async def label_keyframe(self, request, response):
        # 这是给历史相机/机身关键帧命名，不把任意点击点误认为关键帧的位置。
        label = self.get_parameter("annotation_name").value
        node_id = self.get_parameter("rtab_node_id").value
        await self.label_client.call_async(SetLabel.Request(node_id=node_id, node_label=label))
        response.success, response.message = True, f"RTAB set_label returned for node {node_id}: {label}"
        return response

    def redraw(self):
        self.server.clear()
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        items = list(self.items.values()) + [{"name": "draft", "type": "polygon", "vertices": self.vertices}]
        for item in items:
            vertices = item["vertices"]
            for index, xyz in enumerate(vertices):
                control = InteractiveMarkerControl(name="move", interaction_mode=InteractiveMarkerControl.MOVE_3D, always_visible=True)
                if self.get_parameter("planar_editing").value:
                    control.interaction_mode = InteractiveMarkerControl.MOVE_PLANE
                    # MOVE_PLANE is perpendicular to local X. Rotate X onto map Z for XY dragging.
                    control.orientation.y = -2 ** -0.5
                    control.orientation.w = 2 ** -0.5
                sphere = Marker(type=Marker.SPHERE)
                sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.15
                sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 1.0, 0.7, 0.1, 1.0
                control.markers.append(sphere)
                interactive = InteractiveMarker(name=f"{item['name']}/{index}", description=f"{item['name']} vertex {index}", scale=0.4)
                interactive.header.frame_id = "map"
                interactive.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
                interactive.pose.orientation.w = 1.0
                interactive.controls.append(control)
                self.server.insert(interactive, feedback_callback=self.feedback)
            if vertices:
                line = Marker(ns=item["name"], id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
                line.header.frame_id = "map"
                line.pose.orientation.w = 1.0
                line.scale.x = 0.05
                line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.7, 0.1, 1.0
                closed = vertices + vertices[:1] if item["type"] == "polygon" else vertices
                line.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in closed]
                markers.markers.append(line)
                label = Marker(ns=item["name"], id=1, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
                label.header.frame_id = "map"
                label.pose.position = Point(x=float(vertices[0][0]), y=float(vertices[0][1]), z=float(vertices[0][2]) + 0.3)
                label.pose.orientation.w = 1.0
                label.scale.z, label.color.a = 0.25, 1.0
                label.color.r = label.color.g = label.color.b = 1.0
                label.text = item["name"]
                markers.markers.append(label)
        self.server.applyChanges()
        self.publisher.publish(markers)


def main():
    rclpy.init()
    node = Annotations()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
