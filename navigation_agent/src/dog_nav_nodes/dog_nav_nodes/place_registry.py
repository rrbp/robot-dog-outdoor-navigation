"""place_registry: place lookup from places.json (manual 4.3 find_place / get_place_info).

Loads <map_root>/current at start; afterwards follows /nav_executive/active_map (map dir published by
nav_executive when it switches map versions), so the place list always matches the route graph in use.
"""
import os

import rclpy
from dog_nav_interfaces.msg import Place, PlaceCandidate
from dog_nav_interfaces.srv import FindPlace, GetPlaceInfo, ListPlaces
from dog_nav_map import map_package
from geometry_msgs.msg import Point32
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from dog_nav_nodes import textmatch

ACTIVE_MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)


def place_to_msg(p):
    m = Place()
    m.place_id = p["place_id"]
    m.name = p["name"]
    m.aliases = list(p.get("aliases", []))
    m.category = p.get("category", "")
    m.description = p.get("description", "")
    m.has_approach_node = "approach_node_id" in p
    m.has_approach_pose = bool(p.get("approach_pose"))
    if m.has_approach_node:
        m.approach_node_id = p["approach_node_id"]
    if m.has_approach_pose:
        m.approach_pose.x = float(p["approach_pose"]["x"])
        m.approach_pose.y = float(p["approach_pose"]["y"])
        m.approach_pose.theta = float(p["approach_pose"].get("yaw", 0.0))
    m.area_polygon.points = [Point32(x=float(v[0]), y=float(v[1]), z=float(v[2]) if len(v)>2 else 0.0) for v in p.get("area_polygon", [])]
    return m


class PlaceRegistry(Node):
    def __init__(self):
        super().__init__("place_registry")
        self.navigation_mode = self.declare_parameter("navigation_mode", "route").value
        self.map_meta = self.declare_parameter("map_meta", "").value
        self.map_root = self.declare_parameter("map_root", "").value
        self.min_score = self.declare_parameter("min_score", 0.6).value
        self.margin = self.declare_parameter("ambiguity_margin", 0.1).value
        self.places = []
        self.map_dir = None
        self.map_version = ""
        self.load(os.path.join(self.map_root, "current"))
        self.create_subscription(String, "/nav_executive/active_map", lambda m: self.load(m.data), ACTIVE_MAP_QOS)
        self.create_service(FindPlace, "~/find_place", self.find_place)
        self.create_service(ListPlaces, "~/list_places", self.list_places)
        self.create_service(GetPlaceInfo, "~/get_place_info", self.get_place_info)

    def load(self, map_dir):
        real = os.path.realpath(map_dir)
        if real == self.map_dir:
            return
        try:
            pkg = map_package.load_grid(self.map_meta) if self.navigation_mode == "grid" else map_package.load(real)
            problems = map_package.validate(pkg)
        except (OSError, ValueError, KeyError) as e:
            problems = [f"cannot read map package: {e}"]
        if problems:
            self.get_logger().error(f"rejected map package {real}: {problems}")
            return
        self.places = pkg.places
        self.map_version = pkg.map_version
        self.map_dir = real
        self.get_logger().info(f"loaded {len(self.places)} places from {real} ({pkg.map_version})")

    def list_places(self, req, res):
        res.map_version = self.map_version
        res.places = [place_to_msg(p) for p in self.places]
        res.error = "MAP_NOT_LOADED" if self.map_dir is None else ""
        return res

    def find_place(self, req, res):
        items = [(p["place_id"], p["name"], p.get("aliases", [])) for p in self.places]
        top, res.ambiguous = textmatch.rank(req.query, items, self.min_score, self.margin)
        by_id = {p["place_id"]: p for p in self.places}
        for place_id, score, how in top:
            c = PlaceCandidate()
            c.place_id = place_id
            c.name = by_id[place_id]["name"]
            c.has_approach_node = "approach_node_id" in by_id[place_id]
            if c.has_approach_node:
                c.approach_node_id = by_id[place_id]["approach_node_id"]
            c.matched_by = how
            c.score = float(score)
            res.candidates.append(c)
        return res

    def get_place_info(self, req, res):
        p = next((p for p in self.places if p["place_id"] == req.place_id), None)
        res.found = p is not None
        if p is not None:
            res.place = place_to_msg(p)
        return res


def main():
    rclpy.init()
    node = PlaceRegistry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
