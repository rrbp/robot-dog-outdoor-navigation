#!/usr/bin/env python3
"""Generate the hand-made sample map package used before the mapping module delivers real ones.

Scene: Nav2's stock "depot" Gazebo world, dressed up as a small campus.
Frame "map": origin at the simulated robot's spawn point (world x=-8, y=0, yaw=0),
which is how Nav2's own tb4 simulation and depot.yaml line up. Units: metres, radians.

Run:  python3 tools/make_sample_map.py      (writes maps/sample/<MAP_VERSION>/ and maps/sample/current)
"""
import json
import math
import os
import shutil

MAP_VERSION = "sample-v2"         # v2: + stairs to the stands (看台), to test forbidden_edge_classes
PARENT_VERSION = "sample-v1"
HERE = os.path.dirname(os.path.abspath(__file__))
OUT_ROOT = os.path.join(HERE, "..", "maps", "sample")
DEPOT = "/opt/ros/jazzy/share/nav2_bringup/maps/depot"   # .pgm + .yaml shipped with nav2_bringup

# id: (x, y, class, name)   name "" = unnamed
NODES = {
    2: (-6.0, 1.3, "gate", "西门"),
    15: (-1.0, 1.3, "waypoint", ""),
    4: (3.0, 1.3, "junction", "中心路口"),
    12: (7.5, 1.3, "waypoint", ""),
    8: (12.0, 1.3, "junction", "东区路口"),
    14: (16.5, 1.3, "waypoint", ""),
    9: (21.0, 1.3, "gate", "东门"),
    5: (3.0, 6.1, "junction", "北区路口"),
    13: (7.5, 6.1, "waypoint", ""),
    6: (12.0, 6.1, "junction", "图书馆路口"),
    11: (3.0, -6.5, "endpoint", "食堂门口"),
    16: (-1.0, -6.5, "endpoint", "看台"),     # only reachable by stairs
}

# undirected segments: (a, b, name, class, width_min_m, slope_max_deg, speed_limit_pct or None)
SEGMENTS = [
    (2, 15, "西门路", "plaza", 4.0, 0.0, None),
    (15, 4, "西门路", "sidewalk", 3.0, 0.0, None),
    (4, 12, "中央大道", "sidewalk", 3.0, 0.0, None),
    (12, 8, "中央大道", "sidewalk", 3.0, 0.0, None),
    (8, 14, "东门路", "sidewalk", 3.0, 0.0, None),
    (14, 9, "东门路", "sidewalk", 3.0, 0.0, None),
    (4, 5, "西侧连廊", "sidewalk", 2.5, 0.0, None),
    (5, 13, "北侧林荫道", "sidewalk", 2.5, 0.0, 80),
    (13, 6, "北侧林荫道", "sidewalk", 2.5, 0.0, 80),
    (6, 8, "图书馆东路", "sidewalk", 2.5, 0.0, None),
    (4, 11, "食堂路", "ramp", 3.0, 4.0, None),
    (11, 16, "看台台阶", "stairs", 2.0, 30.0, None),   # edges 122/123; the dog must not use it
]
FIRST_EDGE_ID = 100

PLACES = [
    {"place_id": "east_gate", "name": "东门", "aliases": ["学校东门", "东大门"], "category": "gate",
     "description": "校园东侧出入口", "approach_node_id": 9,
     "approach_pose": {"x": 21.0, "y": 1.3, "yaw": 0.0},
     "area_polygon": [[19.5, -0.2], [22.5, -0.2], [22.5, 2.8], [19.5, 2.8]]},
    {"place_id": "west_gate", "name": "西门", "aliases": ["学校西门"], "category": "gate",
     "approach_node_id": 2, "approach_pose": {"x": -6.0, "y": 1.3, "yaw": math.pi},
     "area_polygon": [[-7.0, -0.2], [-4.5, -0.2], [-4.5, 2.8], [-7.0, 2.8]]},
    {"place_id": "library", "name": "图书馆", "aliases": ["图书馆门口", "library"], "category": "building",
     "description": "北区图书馆", "approach_node_id": 6,
     "approach_pose": {"x": 12.0, "y": 6.1, "yaw": math.pi / 2},
     "area_polygon": [[10.5, 5.5], [13.5, 5.5], [13.5, 7.3], [10.5, 7.3]]},
    {"place_id": "canteen", "name": "食堂", "aliases": ["饭堂", "餐厅", "第一食堂"], "category": "building",
     "approach_node_id": 11, "approach_pose": {"x": 3.0, "y": -6.5, "yaw": -math.pi / 2}},
    {"place_id": "stands", "name": "看台", "aliases": ["操场看台"], "category": "facility",
     "description": "只能走台阶上去", "approach_node_id": 16,
     "approach_pose": {"x": -1.0, "y": -6.5, "yaw": math.pi}},
]


def main():
    out = os.path.normpath(os.path.join(OUT_ROOT, MAP_VERSION))
    os.makedirs(out, exist_ok=True)

    features = []
    for nid, (x, y, cls, name) in NODES.items():
        meta = {"class": cls}
        if name:
            meta["name"] = name
        features.append({"type": "Feature",
                         "properties": {"id": nid, "frame": "map", "metadata": meta},
                         "geometry": {"type": "Point", "coordinates": [x, y]}})
    eid = FIRST_EDGE_ID
    for a, b, name, cls, width, slope, speed in SEGMENTS:
        for s, e in ((a, b), (b, a)):          # two directed edges per two-way road
            (sx, sy), (ex, ey) = NODES[s][:2], NODES[e][:2]
            meta = {"name": name, "class": cls, "length_m": round(math.hypot(ex - sx, ey - sy), 3),
                    "slope_max_deg": slope, "width_min_m": width}
            if speed is not None:
                meta["speed_limit"] = speed
            features.append({"type": "Feature",
                             "properties": {"id": eid, "startid": s, "endid": e, "overridable": True,
                                            "metadata": meta},
                             "geometry": {"type": "MultiLineString", "coordinates": [[[sx, sy], [ex, ey]]]}})
            eid += 1
    graph = {"type": "FeatureCollection", "name": "graph", "map_version": MAP_VERSION, "features": features}
    with open(os.path.join(out, "route_graph.geojson"), "w", encoding="utf-8") as f:
        json.dump(graph, f, ensure_ascii=False, indent=1)

    with open(os.path.join(out, "places.json"), "w", encoding="utf-8") as f:
        json.dump({"map_version": MAP_VERSION, "places": PLACES}, f, ensure_ascii=False, indent=1)

    shutil.copyfile(DEPOT + ".pgm", os.path.join(out, "nav_grid.pgm"))
    # same resolution/origin/thresholds as depot.yaml
    with open(os.path.join(out, "nav_grid.yaml"), "w") as f:
        f.write("image: nav_grid.pgm\nmode: trinary\nresolution: 0.05\norigin: [-7.14, -7.83, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    with open(os.path.join(out, "map_meta.yaml"), "w") as f:
        f.write(f"map_version: {MAP_VERSION}\nparent_version: \"{PARENT_VERSION}\"\nframe_id: map\n"
                "created_at: \"2026-11-05T00:00:00Z\"\n"
                "source: hand-made sample on Nav2 depot world (tools/make_sample_map.py)\n")

    link = os.path.join(os.path.normpath(OUT_ROOT), "current")
    if os.path.islink(link):
        os.remove(link)
    os.symlink(MAP_VERSION, link)
    print("wrote", out)


if __name__ == "__main__":
    main()
