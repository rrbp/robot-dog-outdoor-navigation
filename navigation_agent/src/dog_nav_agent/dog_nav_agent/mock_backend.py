"""Mock nav_executive / place_registry for agent development and evaluation (manual phase 4).

Same result format as backend_ros. Lookup logic is the real code (textmatch, roads, geometry, map
package); routing is a Dijkstra stand-in for Route Server (distance + semantic class cost, closures
removed); navigation progress is scripted by the scenario. No ROS needed.

Scenario keys: robot_at ("start" | place_id), loc ("OK" | "DEGRADED" | "LOST"), battery_pct,
active_task (place_id), recoveries, closed (list of road names).
"""
import heapq
import math

from dog_nav_map import map_package
from dog_nav_nodes import geometry, roads, textmatch
from dog_nav_nodes.tasks import progress_text

SEMANTIC_COST = {"sidewalk": 0.0, "plaza": 2.0, "ramp": 3.0, "road": 8.0}   # as nav2_params.yaml


class MockBackend:
    def __init__(self, map_dir, params, scenario):
        self.pkg = map_package.load(map_dir)
        assert not map_package.validate(self.pkg)
        self.p = params
        self.segments = roads.build_segments(self.pkg.nodes, self.pkg.edges)
        at = scenario.get("robot_at", "start")
        if at == "start":
            self.pose = (0.0, 0.0, 0.0)
        else:
            ap = self.pkg.place(at)["approach_pose"]
            self.pose = (ap["x"], ap["y"], ap.get("yaw", 0.0))
        self.loc = scenario.get("loc", "OK")
        self.battery = scenario.get("battery_pct")
        self.recoveries = scenario.get("recoveries", 0)
        self.closed = set()
        for name in scenario.get("closed", []):
            for s in self.segments:
                if s["name"] == name:
                    self.closed.update(s["edge_ids"])
        self.n = 0
        self.tasks = {}
        self.active = None
        if scenario.get("active_task"):
            r = self.call("start_navigation", {"place_id": scenario["active_task"]}, force=True)
            assert r.get("accepted"), r

    # ---------------------------------------------------------------- helpers
    def nearest_node(self):
        x, y, _ = self.pose
        return min(self.pkg.nodes, key=lambda n: (self.pkg.nodes[n]["x"] - x) ** 2 + (self.pkg.nodes[n]["y"] - y) ** 2)

    def route(self, goal_node):
        start = self.nearest_node()
        dist, prev = {start: 0.0}, {}
        heap = [(0.0, start)]
        while heap:
            d, n = heapq.heappop(heap)
            if n == goal_node:
                break
            if d > dist.get(n, math.inf):
                continue
            for eid, e in self.pkg.edges.items():
                if e["startid"] != n or eid in self.closed:
                    continue
                m = e["metadata"]
                if m.get("class") in self.p.get("forbidden_edge_classes", ["stairs"]):
                    continue                    # like Route Server, which never gets these edges

                nd = d + m.get("length_m", 0.0) + SEMANTIC_COST.get(m.get("class"), 0.0)
                if nd < dist.get(e["endid"], math.inf):
                    dist[e["endid"]], prev[e["endid"]] = nd, (n, eid)
                    heapq.heappush(heap, (nd, e["endid"]))
        if goal_node not in dist:
            return None
        nodes, edges, n = [goal_node], [], goal_node
        while n != start:
            n, eid = prev[n]
            nodes.append(n)
            edges.append(eid)
        return nodes[::-1], edges[::-1]

    def already_at(self, place):
        x, y, _ = self.pose
        poly = place.get("area_polygon")
        ap = place["approach_pose"]
        return (poly and geometry.point_in_polygon(x, y, poly)) or \
            math.hypot(x - ap["x"], y - ap["y"]) <= self.p["already_there_radius_m"]

    # ---------------------------------------------------------------- tools
    def call(self, name, args, force=False):
        return getattr(self, name)(args, force) if name == "start_navigation" else getattr(self, name)(args)

    def list_places(self, a):
        return {"map_version": self.pkg.map_version, "places": [
            {"place_id": p["place_id"], "name": p["name"],
             "navigation_ready": p.get("approach_pose") is not None}
            for p in self.pkg.places]}

    def find_place(self, a):
        items = [(p["place_id"], p["name"], p.get("aliases", [])) for p in self.pkg.places]
        top, amb = textmatch.rank(a.get("query", ""), items, self.p["min_score"], self.p["ambiguity_margin"])
        return {"candidates": [{"place_id": pid, "name": self.pkg.place(pid)["name"],
                                "approach_node_id": self.pkg.place(pid)["approach_node_id"],
                                "matched_by": how, "score": round(s, 2)} for pid, s, how in top],
                "ambiguous": amb}

    def get_place_info(self, a):
        p = self.pkg.place(a.get("place_id"))
        return {"found": True, "place": dict(p)} if p else {"found": False}

    def find_road(self, a):
        hits = roads.match_segments(a.get("query", ""), self.segments, self.p["min_score"], self.p["ambiguity_margin"])
        segs = [{"edge_ids": s["edge_ids"], "name": s["name"], "class": s["road_class"],
                 "start_node_name": s["end_node_names"][0], "end_node_name": s["end_node_names"][1]} for s, _ in hits]
        return {"segments": segs, "multiple_segments": len(segs) > 1}

    def get_robot_state(self, a):
        x, y, yaw = self.pose
        nid = self.nearest_node()
        d = {"localization_state": self.loc, "map_version": self.pkg.map_version,
             "pose": {"x": round(x, 2), "y": round(y, 2), "yaw": round(yaw, 2)}, "nearest_node_id": nid}
        if self.pkg.nodes[nid]["metadata"].get("name"):
            d["nearest_node_name"] = self.pkg.nodes[nid]["metadata"]["name"]
        for pl in self.pkg.places:
            if pl.get("area_polygon") and geometry.point_in_polygon(x, y, pl["area_polygon"]):
                d.update(at_place_id=pl["place_id"], at_place_name=pl["name"])
                break
        if self.battery is not None:
            d["battery_pct"] = self.battery
        if self.active:
            d["active_task_id"] = self.active["task_id"]
        return d

    def preview_route(self, a):
        place = self.pkg.place(a.get("place_id"))
        closed = sorted(self.closed)
        if place is None:
            return {"error": "UNKNOWN_PLACE", "closed_edges_in_effect": closed}
        r = self.route(place["approach_node_id"])
        if r is None:
            err = (roads.FORBIDDEN_ONLY_ERROR if roads.only_via_forbidden(
                self.pkg.edges, self.nearest_node(), place["approach_node_id"],
                self.p.get("forbidden_edge_classes", ["stairs"]), closed) else "ROUTE_NO_VALID_ROUTE")
            return {"error": err, "closed_edges_in_effect": closed}
        nodes, edges = r
        length = sum(self.pkg.edges[e]["metadata"].get("length_m", 0.0) for e in edges)
        eta = sum(self.pkg.edges[e]["metadata"].get("length_m", 0.0) /
                  (self.p["nominal_speed"] * self.pkg.edges[e]["metadata"].get("speed_limit", 100) / 100.0) for e in edges)
        return {"node_ids": nodes, "edge_ids": edges, "length_m": round(length, 1), "est_duration_s": round(eta),
                "closed_edges_in_effect": closed}

    def start_navigation(self, a, force=False):
        place = self.pkg.place(a.get("place_id"))
        previous = self.active
        if previous and a.get("preserve_current_task"):
            return {"accepted": False, "reject_reason": "TASK_ALREADY_ACTIVE"}
        reason = ("UNKNOWN_PLACE" if place is None else "TASK_ALREADY_ACTIVE" if self.active and self.active["state"] != "PAUSED" and not a.get("replace_current_task") else
                  "LOCALIZATION_NOT_OK" if self.loc != "OK" and not force else
                  "ALREADY_THERE" if self.already_at(place) else "")
        if reason:
            return {"accepted": False, "reject_reason": reason}
        self.n += 1
        prev = self.preview_route(a)
        task = {"task_id": f"task-mock-{self.n}", "place_id": place["place_id"], "place_name": place["name"],
                "state": "ACTIVE", "edges": prev.get("edge_ids", []), "length_m": prev.get("length_m", 0.0)}
        # status-record events like nav_executive's (task_accepted, then edge_changed along the route), so
        # status results have a realistic size in evaluation
        tid, ev, prev_e = task["task_id"], [], None
        ev.append({"t": 0, "type": "task_accepted", "detail": {"task_id": tid, "place_id": place["place_id"]}})
        for i, e in enumerate(task["edges"][:len(task["edges"]) // 2 + 1]):
            ev.append({"t": 2 * i + 1, "type": "edge_changed", "detail": {
                "task_id": tid, "from_edge_id": prev_e, "to_edge_id": e,
                "to_edge_name": self.pkg.edges[e]["metadata"].get("name", "")}})
            prev_e = e
        task["events"] = ev
        self.tasks[task["task_id"]] = task
        if previous is not None:
            previous["state"] = "CANCELED"
        self.active = task
        return {"accepted": True, "task_id": task["task_id"]}

    def get_navigation_status(self, a):
        t = self.tasks.get(a.get("task_id") or "") or self.active or (list(self.tasks.values())[-1] if self.tasks else None)
        if t is None:
            return {"found": False}
        d = {"task_id": t["task_id"], "place_id": t["place_id"], "place_name": t["place_name"], "state": t["state"],
             "elapsed_s": 20.0, "localization_state": self.loc, "events": t.get("events", [])[-10:]}
        if t["state"] == "ACTIVE":          # scripted: 40 % of the route done after 20 s
            remaining = round(t["length_m"] * 0.6, 1)
            eid = t["edges"][len(t["edges"]) // 2] if t["edges"] else None
            name = self.pkg.edges[eid]["metadata"].get("name", "") if eid is not None else ""
            d.update(navigation_time_s=20.0, distance_remaining_m=remaining,
                     eta_s=round(remaining / self.p["nominal_speed"]), recoveries=self.recoveries,
                     progress_text=progress_text(name, remaining, self.recoveries))
            if eid is not None:
                d["current_edge_id"] = eid
                if name:
                    d["current_edge_name"] = name
        if self.closed:
            d["closed_edges_active"] = sorted(self.closed)
        return d

    def pause_navigation(self, a):
        if self.active:
            self.active["state"] = "PAUSED"
        return {"success": True, "message": "已暂停，目标保留。"}

    def resume_navigation(self, a):
        if not self.active or self.active["state"] != "PAUSED":
            return {"success": False, "message": "没有暂停任务。"}
        self.active["state"] = "ACTIVE"
        return {"success": True, "message": "从当前位置重新规划。"}

    def cancel_navigation(self, a):
        t = self.tasks.get(a["task_id"]) if a.get("task_id") else self.active
        if t is None or t is not self.active:
            return {"canceled": False, "final_state": t["state"] if t else ""}
        t["state"] = "CANCELED"
        self.active = None
        return {"canceled": True, "final_state": "CANCELED"}

    def set_navigation_speed(self, a):
        cur = float(getattr(self, "_speed_m_s", 1.0))
        ladder = (0.2, 0.4, 0.6, 1.0, 1.3, 1.5)
        gear_defaults = {"low": 0.5, "medium": 1.0, "high": 1.3}
        action = a.get("action", "set")
        if action == "faster":
            target = next((v for v in ladder if v >= cur + 0.15), 1.5)
        elif action == "slower":
            target = next((v for v in reversed(ladder) if v <= cur - 0.15), 0.2)
        elif a.get("target_m_s") is not None:
            target = max(0.2, min(1.5, float(a["target_m_s"])))
        elif a.get("gear") in gear_defaults:
            target = gear_defaults[a["gear"]]
        else:
            return {"success": False, "error": "请指定目标速度或挡位。"}
        self._speed_m_s = target
        gear = "low" if target <= 0.6 else ("medium" if target <= 1.0 else "high")
        label = {"low": "低速档", "medium": "中速档", "high": "高速档"}[gear]
        return {"success": True, "forward_m_s": target, "gear": gear, "gear_label": label,
                "message": f"前进速度上限已设为 {target:g} m/s（{label}）。"}

    def auto_relocalize(self, a):
        if a.get("action") == "cancel":
            return {"canceled": True, "message": "已停止自动重定位。"}
        return {"success": True, "localized": True, "stage": "pivot_scan",
                "message": "已找到当前位置，定位完成，可以开始导航了。"}

    def close_road(self, a):
        ids = list(a.get("edge_ids") or [])
        if not ids or any(e not in self.pkg.edges for e in ids):
            return {"applied": False}
        self.closed.update(ids)
        return {"applied": True, "expires_at_s": int(60 * (a.get("ttl_min") or self.p["default_close_ttl_min"]))}

    def reopen_road(self, a):
        ids = [e for e in (a.get("edge_ids") or []) if e in self.closed]
        self.closed.difference_update(ids)
        return {"applied": bool(ids), "reopened_edge_ids": ids}
