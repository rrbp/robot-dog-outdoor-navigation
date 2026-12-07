"""Load and validate a map package (handoff manual 4.1).

A map package is a folder with map_meta.yaml, nav_grid.yaml + .pgm, route_graph.geojson, places.json.
All coordinates are in frame "map", metres; yaw in radians.
"""
import math
import json
import os

import yaml

ID_MAX = 65535   # Route Server ids are uint16


class MapPackage:
    def __init__(self, map_dir):
        self.map_dir = os.path.realpath(map_dir)
        self.meta = {}
        self.grid = None          # dict: width, height, resolution, origin, cells (bytes), thresholds
        self.nodes = {}           # id -> {"x", "y", "metadata"}
        self.edges = {}           # id -> {"startid", "endid", "metadata"}
        self.places = []          # list of places.json records
        self.graph_version = None
        self.places_version = None

    @property
    def map_version(self):
        return self.meta.get("map_version")

    def place(self, place_id):
        return next((p for p in self.places if p["place_id"] == place_id), None)

    # ---- occupancy grid -------------------------------------------------------
    def cell_state(self, x, y):
        """'free' / 'occupied' / 'unknown' / 'outside' for map-frame point (x, y).

        map_server trinary rule: p = (255 - pixel) / 255 when negate is 0;
        p > occupied_thresh -> occupied, p < free_thresh -> free, else unknown.
        PGM row 0 is the top of the image, i.e. the largest y.
        """
        g = self.grid
        col = math.floor((x - g["origin"][0]) / g["resolution"])
        row_from_bottom = math.floor((y - g["origin"][1]) / g["resolution"])
        if not (0 <= col < g["width"] and 0 <= row_from_bottom < g["height"]):
            return "outside"
        pixel = g["cells"][(g["height"] - 1 - row_from_bottom) * g["width"] + col]
        p = (pixel if g["negate"] else 255 - pixel) / 255.0
        if p > g["occupied_thresh"]:
            return "occupied"
        if p < g["free_thresh"]:
            return "free"
        return "unknown"


def _read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:                      # magic, width, height, maxval (comments start with #)
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    if tokens[0] != b"P5" or int(tokens[3]) > 255:
        raise ValueError(f"{path}: only 8-bit binary PGM (P5) is supported")
    width, height = int(tokens[1]), int(tokens[2])
    pos += 1                                    # single whitespace after maxval
    return width, height, data[pos:pos + width * height]


def load(map_dir):
    """Read all files. Raises on missing / unparsable files; use validate() for content checks."""
    pkg = MapPackage(map_dir)
    d = pkg.map_dir
    with open(os.path.join(d, "map_meta.yaml")) as f:
        pkg.meta = yaml.safe_load(f)

    with open(os.path.join(d, "nav_grid.yaml")) as f:
        gy = yaml.safe_load(f)
    w, h, cells = _read_pgm(os.path.join(d, gy["image"]))
    pkg.grid = {"width": w, "height": h, "cells": cells, "resolution": float(gy["resolution"]),
                "origin": [float(v) for v in gy["origin"]], "negate": int(gy.get("negate", 0)),
                "occupied_thresh": float(gy["occupied_thresh"]), "free_thresh": float(gy["free_thresh"])}

    with open(os.path.join(d, "route_graph.geojson"), encoding="utf-8") as f:
        graph = json.load(f)
    pkg.graph_version = graph.get("map_version")
    for feat in graph["features"]:
        props, geom = feat["properties"], feat["geometry"]
        if geom["type"] == "Point":
            pkg.nodes.setdefault(props["id"], [])
            pkg.nodes[props["id"]].append({"x": geom["coordinates"][0], "y": geom["coordinates"][1],
                                           "metadata": props.get("metadata", {})})
        else:
            pkg.edges.setdefault(props["id"], [])
            pkg.edges[props["id"]].append({"startid": props["startid"], "endid": props["endid"],
                                           "metadata": props.get("metadata", {})})

    with open(os.path.join(d, "places.json"), encoding="utf-8") as f:
        places = json.load(f)
    pkg.places_version = places.get("map_version")
    pkg.places = places["places"]
    return pkg


def validate(pkg):
    """Return a list of human-readable problems; empty list = package accepted.

    Also collapses nodes/edges to one record per id when there are no duplicates.
    """
    if getattr(pkg, "navigation_mode", "route") == "grid":
        return []  # load_grid validates its complete input before publishing it
    problems = []
    if pkg.meta.get("frame_id") != "map":
        problems.append(f"map_meta.yaml frame_id is {pkg.meta.get('frame_id')!r}, expected 'map'")

    versions = {"map_meta.yaml": pkg.map_version, "route_graph.geojson": pkg.graph_version,
                "places.json": pkg.places_version}
    if len(set(versions.values())) != 1 or None in versions.values():
        problems.append(f"map_version differs between files: {versions}")

    all_ids = list(pkg.nodes) + list(pkg.edges)
    for i in all_ids:
        if not (isinstance(i, int) and 0 <= i <= ID_MAX):
            problems.append(f"id {i!r} not an integer in 0..{ID_MAX}")
    for kind, table in (("node", pkg.nodes), ("edge", pkg.edges)):
        for i, recs in table.items():
            if len(recs) > 1:
                problems.append(f"{kind} id {i} appears {len(recs)} times")
    for i in set(pkg.nodes) & set(pkg.edges):
        problems.append(f"id {i} used by both a node and an edge")
    pkg.nodes = {i: r[0] for i, r in pkg.nodes.items()}
    pkg.edges = {i: r[0] for i, r in pkg.edges.items()}

    for i, e in pkg.edges.items():
        for end in ("startid", "endid"):
            if e[end] not in pkg.nodes:
                problems.append(f"edge {i} {end} {e[end]} is not a node")

    seen_places = set()
    for p in pkg.places:
        pid = p.get("place_id")
        if pid in seen_places:
            problems.append(f"place_id {pid} duplicated")
        seen_places.add(pid)
        if p.get("approach_node_id") not in pkg.nodes:
            problems.append(f"place {pid} approach_node_id {p.get('approach_node_id')} is not a node")
        pose = p.get("approach_pose", {})
        state = pkg.cell_state(pose.get("x", float("nan")), pose.get("y", float("nan"))) \
            if "x" in pose and "y" in pose else "missing"
        if state != "free":
            problems.append(f"place {pid} approach_pose {pose} is {state}, expected a free cell")
    return problems


ROUTE_GRAPH_CACHE = os.path.expanduser("~/.cache/dog_nav/route_graphs")


def routable_graph(map_dir, forbidden_classes, cache_dir=ROUTE_GRAPH_CACHE):
    """Path of the route graph Route Server should load: the package's route_graph.geojson without
    edges whose metadata "class" is in forbidden_classes (e.g. stairs: the dog must never be routed
    over them). Route Server's scorers can only add cost to an edge class, not forbid it, so forbidden
    edges are removed before Route Server sees the graph. The map package itself is not modified (it
    belongs to the mapping module); the filtered copy goes to cache_dir. Nav2 launch and nav_executive
    both call this, so they load the same file. Returns (path, removed edge ids).
    """
    src = os.path.join(os.path.realpath(map_dir), "route_graph.geojson")
    forbidden = sorted(c for c in forbidden_classes if c)
    if not forbidden:
        return src, []
    with open(src, encoding="utf-8") as f:
        graph = json.load(f)
    keep, removed = [], []
    for feat in graph["features"]:
        props = feat["properties"]
        if "startid" in props and props.get("metadata", {}).get("class") in forbidden:
            removed.append(props["id"])
        else:
            keep.append(feat)
    graph["features"] = keep
    os.makedirs(cache_dir, exist_ok=True)
    name = f"{graph.get('map_version', 'unknown')}__{os.path.basename(os.path.dirname(src))}__no-{'-'.join(forbidden)}"
    out = os.path.join(cache_dir, name + ".geojson")
    tmp = out + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(graph, f, ensure_ascii=False)
    os.replace(tmp, out)                       # atomic: Route Server never reads a half-written file
    return out, removed


def main():
    """Console entry point: validate_map <map_dir>  (exit code 0 = accepted)."""
    import sys
    if len(sys.argv) != 2:
        print("usage: validate_map <map_dir>")
        sys.exit(2)
    pkg = load(sys.argv[1])
    problems = validate(pkg)
    print(f"map_dir={pkg.map_dir} map_version={pkg.map_version} nodes={len(pkg.nodes)} "
          f"edges={len(pkg.edges)} places={len(pkg.places)}")
    for p in problems:
        print("REJECT:", p)
    print("OK" if not problems else f"REJECTED ({len(problems)} problems)")
    sys.exit(0 if not problems else 1)


def load_grid(meta_path):
    """Read the upstream YAML contract; no graph or inferred arrival targets."""
    if not meta_path or not os.path.isabs(meta_path):
        raise ValueError("grid map_meta must be an absolute path")
    pkg = MapPackage(os.path.dirname(meta_path))
    pkg.navigation_mode = "grid"
    with open(meta_path, encoding="utf-8") as f:
        pkg.meta = yaml.safe_load(f)
    meta = pkg.meta
    if not meta.get("map_version") or meta.get("frame_id", meta.get("frame")) != "map":
        raise ValueError("map_version and map frame required")
    if meta.get("units") not in ("m", "metres", "meters"):
        raise ValueError("grid units must be metres")
    def source(key):
        value = meta[key]
        if not isinstance(value, str) or not value:
            raise ValueError(key + " must name an upstream YAML file")
        return os.path.join(pkg.map_dir, value)
    with open(source("nav_grid"), encoding="utf-8") as f:
        gy = yaml.safe_load(f)
    w, h, cells = _read_pgm(os.path.join(os.path.dirname(source("nav_grid")), gy["image"]))
    pkg.grid = {"width": w, "height": h, "cells": cells, "resolution": float(gy["resolution"]),
                "origin": [float(v) for v in gy["origin"]], "negate": int(gy.get("negate", 0)),
                "occupied_thresh": float(gy["occupied_thresh"]), "free_thresh": float(gy["free_thresh"])}
    if w <= 0 or h <= 0 or len(cells) != w*h or pkg.grid["resolution"] <= 0:
        raise ValueError("invalid occupancy grid")
    annotations = source("annotations")
    if not annotations.endswith((".yaml", ".yml")):
        raise ValueError("annotations must be YAML")
    with open(annotations, encoding="utf-8") as f:
        document = yaml.safe_load(f)
    if document.get("map_version") != pkg.map_version:
        raise ValueError("annotations map_version mismatch")
    seen = set()
    for raw in document["annotations"]:
        if raw.get("map_version", pkg.map_version) != pkg.map_version:
            raise ValueError("annotation map_version mismatch")
        if raw.get("frame_id", raw.get("frame", "map")) != "map":
            raise ValueError("annotation frame mismatch")
        name = raw["name"]
        pid = raw.get("place_id", name)
        if not isinstance(pid, str) or not pid or pid in seen:
            raise ValueError("invalid or duplicate place_id")
        seen.add(pid)
        vertices = raw["vertices"]
        if raw["type"] not in ("point", "polygon") or not vertices:
            raise ValueError("annotation requires point/polygon vertices")
        if any(len(v) < 2 or not all(math.isfinite(float(c)) for c in v) for v in vertices):
            raise ValueError("invalid vertices")
        p = {"place_id": pid, "name": name, "aliases": raw.get("aliases", []),
             "category": raw.get("category", ""), "description": raw.get("description", ""),
             "area_polygon": vertices, "geometry_type": raw["type"]}
        ap = raw.get("approach_pose")
        if ap is not None:
            if not all(k in ap and math.isfinite(float(ap[k])) for k in ("x", "y", "yaw")):
                raise ValueError("approach_pose requires finite x,y,yaw")
            p["approach_pose"] = {k: float(ap[k]) for k in ("x", "y", "yaw")}
            if pkg.cell_state(ap["x"], ap["y"]) != "free":
                raise ValueError("approach_pose must be a free grid cell")
        pkg.places.append(p)
    return pkg
