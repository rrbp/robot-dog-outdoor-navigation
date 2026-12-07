"""Expose pure-v2 BTC + 2.5D semantic map bundles, never arbitrary server paths."""
import csv
from hashlib import sha256
from math import atan2, cos, floor, isfinite, pi, sin, sqrt
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.parse import quote

import yaml
from PIL import Image
from outdoor_navigation.map_catalog import export_catalog


BUNDLE_SCHEMA_V2 = "outdoor_navigation.map_bundle.v2"
REQUIRED_V2_KEYS = ("nav_grid", "overview_map", "btc_map", "tiles_index", "annotations")


def _wrap_pi(angle: float) -> float:
    return (angle + pi) % (2.0 * pi) - pi


def _quat_to_rot_and_yaw(qx: float, qy: float, qz: float, qw: float):
    norm = sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 0.0 or not isfinite(norm):
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), 0.0
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - z * w)
    r02 = 2.0 * (x * z + y * w)
    r10 = 2.0 * (x * y + z * w)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - x * w)
    r20 = 2.0 * (x * z - y * w)
    r21 = 2.0 * (y * z + x * w)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    yaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return ((r00, r01, r02), (r10, r11, r12), (r20, r21, r22)), yaw


def _world_to_kf_local(point_xyz, kf):
    dx = float(point_xyz[0]) - kf["x"]
    dy = float(point_xyz[1]) - kf["y"]
    dz = float(point_xyz[2]) - kf["z"]
    r = kf["rot"]
    # p_local = R^T * (p_world - t_kf)
    lx = r[0][0] * dx + r[1][0] * dy + r[2][0] * dz
    ly = r[0][1] * dx + r[1][1] * dy + r[2][1] * dz
    lz = r[0][2] * dx + r[1][2] * dy + r[2][2] * dz
    return [round(lx, 6), round(ly, 6), round(lz, 6)]


def _load_keyframes(folder: Path):
    kf_path = folder / "localization/keyframes.csv"
    if not kf_path.is_file():
        return []
    keyframes = []
    with kf_path.open("r", encoding="utf-8", newline="") as stream:
        for row in csv.reader(stream):
            if not row or len(row) < 8:
                continue
            first = row[0].strip()
            if not first or first.startswith("#"):
                continue
            try:
                kf_id = int(first)
                vals = [float(row[i].strip()) for i in range(1, 8)]
            except ValueError:
                continue  # Header line
            if not all(isfinite(v) for v in vals):
                continue
            rot, yaw = _quat_to_rot_and_yaw(vals[3], vals[4], vals[5], vals[6])
            keyframes.append({
                "kf_id": kf_id,
                "x": vals[0], "y": vals[1], "z": vals[2],
                "qx": vals[3], "qy": vals[4], "qz": vals[5], "qw": vals[6],
                "rot": rot, "yaw": yaw,
            })
    return keyframes


def _nearest_keyframe(keyframes, x: float, y: float):
    best = None
    best_d2 = float("inf")
    for kf in keyframes:
        dx = x - kf["x"]
        dy = y - kf["y"]
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2 = d2
            best = kf
    return best


def bundle_path(root: Path, map_id: str) -> Path:
    if not map_id or Path(map_id).name != map_id or map_id.startswith("."):
        raise FileNotFoundError(map_id)
    maps = (root / "maps").resolve()
    path = (maps / map_id / "map_meta.yaml").resolve()
    if not path.is_relative_to(maps) or not path.is_file():
        raise FileNotFoundError(map_id)
    return path


def _validate_v2_bundle(path: Path):
    meta = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(meta, dict):
        raise ValueError("map_meta.yaml 内容无效")
    if meta.get("bundle_schema") != BUNDLE_SCHEMA_V2:
        raise ValueError(f"仅支持 {BUNDLE_SCHEMA_V2} 地图包，当前 schema={meta.get('bundle_schema')!r}")
    for key in REQUIRED_V2_KEYS:
        val = meta.get(key)
        if not isinstance(val, str) or not val:
            raise ValueError(f"v2 地图包缺少必需字段：{key}")
    if not meta.get("map_version"):
        raise ValueError("v2 地图包缺少 map_version")

    folder = path.parent.resolve()
    nav = (folder / meta["nav_grid"]).resolve()
    overview = (folder / meta["overview_map"]).resolve()
    btc_map = (folder / meta["btc_map"]).resolve()
    tiles_index = (folder / meta["tiles_index"]).resolve()
    labels = (folder / meta["annotations"]).resolve()
    if not all(item.is_relative_to(folder) for item in (nav, overview, btc_map, tiles_index, labels)):
        raise ValueError("地图文件或标注不在当前地图包内")
    for label_name, item in (
        ("nav_grid", nav),
        ("overview_map", overview),
        ("btc_map", btc_map),
        ("tiles_index", tiles_index),
    ):
        if not item.is_file():
            raise ValueError(f"v2 地图包缺少文件：{label_name} ({item.name})")

    grid = yaml.safe_load(nav.read_text(encoding="utf-8"))
    if not isinstance(grid, dict) or "image" not in grid or "resolution" not in grid or "origin" not in grid:
        raise ValueError("nav_grid.yaml 内容无效")
    raster = (nav.parent / grid["image"]).resolve()
    if not raster.is_relative_to(folder) or not raster.is_file():
        raise ValueError("nav_grid 栅格文件不存在或越界")

    return meta, folder, nav, raster, overview, labels, grid


def read_bundle(path: Path):
    meta, folder, _nav, raster, overview, labels, grid = _validate_v2_bundle(path)
    frame = meta.get("frame") or meta.get("frame_id") or "map"
    version = str(meta["map_version"])
    session_count = int(meta.get("session_count", 1))
    can_continue = (folder / "mapping_state/pose_graph.bin").is_file()

    empty = {"frame": frame, "units": "m", "map_version": version, "annotations": []}
    content = labels.read_bytes() if labels.is_file() else b""
    annotations = (yaml.safe_load(content) if content else None) or empty
    if "annotations" not in annotations or annotations["annotations"] is None:
        annotations["annotations"] = []

    encoded_id = quote(folder.name)
    view = {
        "id": folder.name,
        "name": meta.get("display_name", folder.name),
        "version": version,
        "map_version": version,
        "session_count": session_count,
        "can_continue_mapping": can_continue,
        "frame": frame,
        "resolution": float(grid["resolution"]),
        "origin": [float(v) for v in grid["origin"]],
        "free_thresh": float(grid.get("free_thresh", 0.25)),
        "negate": int(grid.get("negate", 0)),
        "image": f"/api/v1/maps/{encoded_id}/overview.png",
        "nav_grid_image": f"/api/v1/maps/{encoded_id}/raster.pgm",
        "revision": sha256(content).hexdigest(),
        "annotations": annotations["annotations"],
    }
    return view, annotations, raster, overview, labels, grid


def list_maps(root: Path):
    maps = []
    maps_dir = root / "maps"
    if not maps_dir.is_dir():
        return maps
    for path in sorted(maps_dir.glob("*/map_meta.yaml")):
        folder = path.parent
        if folder.name.startswith(".") or folder.is_symlink():
            continue
        try:
            meta, resolved_folder, *_ = _validate_v2_bundle(bundle_path(root, folder.name))
        except (OSError, ValueError, FileNotFoundError, yaml.YAMLError):
            continue
        version = str(meta["map_version"])
        encoded_id = quote(resolved_folder.name)
        maps.append({
            "id": resolved_folder.name,
            "name": meta.get("display_name", resolved_folder.name),
            "version": version,
            "map_version": version,
            "session_count": int(meta.get("session_count", 1)),
            "can_continue_mapping": (resolved_folder / "mapping_state/pose_graph.bin").is_file(),
            "image": f"/api/v1/maps/{encoded_id}/overview.png",
            "nav_grid_image": f"/api/v1/maps/{encoded_id}/raster.pgm",
        })
    return maps


def save_annotations(path: Path, request: dict):
    view, document, raster, _overview, labels, grid = read_bundle(path)
    if request["version"] != view["version"] or request["revision"] != view["revision"]:
        raise RuntimeError("地图或标注已经更新，请重新加载后再编辑")
    items = request["annotations"]
    if not isinstance(items, list):
        raise ValueError("annotations 必须是列表")
    names = [item["name"] for item in items]
    if len(set(names)) != len(names) or any(not isinstance(name, str) or not name.strip() for name in names):
        raise ValueError("标记名称必须非空且唯一")

    keyframes = _load_keyframes(path.parent.resolve())

    # PGM rows run downwards; the map's local +Y points upwards.
    ox, oy, yaw = grid["origin"]
    cell = grid["resolution"]
    with Image.open(raster) as source:
        pixels = source.convert("L")
        width, height = pixels.size
        for item in items:
            kind, vertices = item["type"], item["vertices"]
            if not ((kind == "point" and len(vertices) == 1) or (kind == "polygon" and len(vertices) >= 3)):
                raise ValueError("点需要一个顶点，区域至少三个顶点")
            if any(len(v) != 3 or not all(isfinite(c) for c in v) for v in vertices):
                raise ValueError("标注顶点须为有限的 XYZ 坐标")
            item["map_version"] = view["version"]
            approach = item.get("approach_pose")
            if approach is not None:
                if not all(isfinite(approach[key]) for key in ("x", "y", "yaw")):
                    raise ValueError("停靠姿态须为有限的 x、y 和 yaw")
                dx, dy = approach["x"] - ox, approach["y"] - oy
                u = floor((cos(yaw) * dx + sin(yaw) * dy) / cell)
                v = height - 1 - floor((-sin(yaw) * dx + cos(yaw) * dy) / cell)
                if not (0 <= u < width and 0 <= v < height):
                    raise ValueError(f"{item['name']} 的停靠点不在地图内")
                level = pixels.getpixel((u, v)) / 255.0
                occupied = level if grid.get("negate", 0) else 1.0 - level
                if occupied >= grid.get("free_thresh", 0.25):
                    raise ValueError(f"{item['name']} 的停靠点必须位于可通行格")

            # Bind to nearest keyframe in XY for automatic GNC-LM multi-session landmark tracking.
            if keyframes:
                cx = sum(float(v[0]) for v in vertices) / len(vertices)
                cy = sum(float(v[1]) for v in vertices) / len(vertices)
                anchor = _nearest_keyframe(keyframes, cx, cy)
                item["anchor_kf_id"] = int(anchor["kf_id"])
                item["local_vertices"] = [_world_to_kf_local(v, anchor) for v in vertices]
                if approach is not None:
                    local_ap = _world_to_kf_local([approach["x"], approach["y"], anchor["z"]], anchor)
                    item["local_approach_pose"] = {
                        "x": local_ap[0],
                        "y": local_ap[1],
                        "z": local_ap[2],
                        "yaw": round(_wrap_pi(float(approach["yaw"]) - anchor["yaw"]), 6),
                    }
                else:
                    item.pop("local_approach_pose", None)
            elif approach is None:
                item.pop("local_approach_pose", None)

    document.update(frame=view["frame"], units="m", map_version=view["version"], annotations=items)
    labels.parent.mkdir(exist_ok=True, parents=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=labels.parent, delete=False) as temp:
        yaml.safe_dump(document, temp, allow_unicode=True, sort_keys=False)
    Path(temp.name).replace(labels)
    export_catalog(path)
    return read_bundle(path)[0]
