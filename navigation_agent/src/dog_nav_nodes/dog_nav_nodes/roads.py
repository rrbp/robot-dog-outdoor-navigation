"""Road segments for find_road: named stretches of the route graph between non-waypoint nodes."""
from collections import defaultdict

from dog_nav_nodes import textmatch


def match_segments(query, segments, min_score, margin):
    """find_road ranking: list of (segment, score), keeping only scores within margin of the best.

    "东门路" must not also return the look-alike "西门路"; several segments of one road score the same.
    """
    items = [(i, s["name"], []) for i, s in enumerate(segments)]
    top, _ = textmatch.rank(query, items, min_score, margin, limit=len(items) or 1)
    top = [r for r in top if r[1] >= top[0][1] - margin] if top else []
    return [(segments[i], score) for i, score, _how in top]


FORBIDDEN_ONLY_ERROR = "ROUTE_ONLY_VIA_FORBIDDEN_EDGES"


def reachable(edges, start, goal, usable):
    """True if node `goal` can be reached from node `start` over directed edges with usable(eid, edge)."""
    adj = defaultdict(list)
    for eid, e in edges.items():
        if usable(eid, e):
            adj[e["startid"]].append(e["endid"])
    seen, stack = {start}, [start]
    while stack:
        n = stack.pop()
        if n == goal:
            return True
        for m in adj[n]:
            if m not in seen:
                seen.add(m)
                stack.append(m)
    return False


def only_via_forbidden(edges, start, goal, forbidden_classes, closed=()):
    """True when goal is unreachable without forbidden edge classes (e.g. stairs) but reachable with them.

    Explains a "no valid route" answer from Route Server (which never sees forbidden edges), so the
    agent can tell the user the real reason instead of guessing (phase 5: it guessed "施工或封路").
    """
    forbidden = {c for c in forbidden_classes if c}
    if not forbidden:
        return False
    closed = set(closed)
    allowed = reachable(edges, start, goal,
                        lambda i, e: i not in closed and e["metadata"].get("class") not in forbidden)
    return not allowed and reachable(edges, start, goal, lambda i, e: i not in closed)


def build_segments(nodes, edges):
    """Return list of dicts: name, road_class, edge_ids (both directions), end_node_ids (2), end_node_names.

    Edges with the same metadata.name are grouped; a group is cut into separate segments at every
    node that is not a plain pass-through waypoint (class != waypoint, or not exactly two neighbours
    within that road). Unnamed edges cannot be found by name and are skipped.
    """
    pair_edges = defaultdict(list)          # frozenset({a, b}) -> directed edge ids
    pair_name = {}
    pair_class = {}
    for eid, e in sorted(edges.items()):
        name = e["metadata"].get("name", "")
        if not name:
            continue
        p = frozenset((e["startid"], e["endid"]))
        pair_edges[p].append(eid)
        pair_name[p] = name
        pair_class.setdefault(p, e["metadata"].get("class", ""))

    by_name = defaultdict(list)
    for p, name in pair_name.items():
        by_name[name].append(p)

    segments = []
    for name, pairs in sorted(by_name.items()):
        adj = defaultdict(set)
        for p in pairs:
            a, b = tuple(p)
            adj[a].add(b)
            adj[b].add(a)

        def passes_through(n):
            return nodes[n]["metadata"].get("class") == "waypoint" and len(adj[n]) == 2

        seen = set()
        for p in sorted(pairs, key=sorted):
            if p in seen:
                continue
            seen.add(p)
            seg = [p]
            a, b = sorted(p)
            ends = []
            for cur in (a, b):
                while passes_through(cur):
                    nxt = [x for x in sorted(adj[cur]) if frozenset((cur, x)) not in seen]
                    if not nxt:
                        break
                    q = frozenset((cur, nxt[0]))
                    seen.add(q)
                    seg.append(q)
                    cur = nxt[0]
                ends.append(cur)
            segments.append({
                "name": name,
                "road_class": pair_class[seg[0]],
                "edge_ids": sorted(eid for q in seg for eid in pair_edges[q]),
                "end_node_ids": ends,
                "end_node_names": [nodes[n]["metadata"].get("name", "") for n in ends],
            })
    return segments
