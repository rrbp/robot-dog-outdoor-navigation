"""Plane geometry in frame map (metres, radians)."""
import math


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    """Absolute difference of two angles, in [0, pi]."""
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_in_polygon(x, y, poly):
    """Ray casting; poly = [[x, y], ...] with at least 3 vertices."""
    if len(poly) < 3:
        return False
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i][:2]
        x2, y2 = poly[(i + 1) % n][:2]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def _segments_cross(p1, p2, p3, p4):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(p3, p4, p1), orient(p3, p4, p2)
    d3, d4 = orient(p1, p2, p3), orient(p1, p2, p4)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def segment_intersects_polygon(a, b, poly):
    if len(poly) < 3:
        return False
    if point_in_polygon(a[0], a[1], poly) or point_in_polygon(b[0], b[1], poly):
        return True
    return any(_segments_cross(a, b, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def match_edge(x, y, yaw, nodes, edges, max_dist):
    """Project a pose onto the route graph (manual 4.4 current_edge).

    Nearest directed edge closer than max_dist; for two-way roads (same geometry) the direction
    whose heading is closer to the robot yaw wins. Returns edge id or None.
    """
    best = None
    for eid, e in edges.items():
        a, b = nodes[e["startid"]], nodes[e["endid"]]
        d = point_segment_distance(x, y, a["x"], a["y"], b["x"], b["y"])
        if d >= max_dist:
            continue
        heading = math.atan2(b["y"] - a["y"], b["x"] - a["x"])
        key = (round(d, 3), angle_diff(yaw, heading))
        if best is None or key < best[0]:
            best = (key, eid)
    return None if best is None else best[1]
