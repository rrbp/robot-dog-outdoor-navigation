"""Tool backend over ROS 2: place_registry / nav_executive services -> plain dicts for the LLM.

Only fields the services return are passed on; optional groups whose has_* flag is false and empty
strings are left out, so the LLM never sees a value without a source.
"""
import json
import threading

from dog_nav_interfaces import srv as S
from std_srvs.srv import Trigger

EVENTS_FOR_LLM = 10      # status record events passed to the LLM (record keeps max_events)


def _wait(future, timeout):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return future.result() if done.wait(timeout) else None


def nav_status_dict(s):
    d = {"task_id": s.task_id, "place_id": s.place_id, "place_name": s.place_name, "state": s.state,
         "progress_text": s.progress_text, "elapsed_s": round(s.elapsed_s, 1), "localization_state": s.localization_state}
    if s.has_feedback:
        d.update(navigation_time_s=round(s.navigation_time_s, 1), distance_remaining_m=round(s.distance_remaining_m, 1),
                 eta_s=round(s.eta_s), recoveries=s.recoveries, progress_text=s.progress_text)
    if s.has_current_edge:
        d["current_edge_id"] = s.current_edge_id
        if s.current_edge_name:
            d["current_edge_name"] = s.current_edge_name
    if s.closed_edges_active:
        d["closed_edges_active"] = list(s.closed_edges_active)
    if s.has_last_error:
        d.update(last_error_code=s.last_error_code, last_error_msg=s.last_error_msg)
    if s.failure_reason:
        d["failure_reason"] = s.failure_reason
    d["events"] = [{"t": e.t.sec, "type": e.type, "detail": json.loads(e.detail_json or "{}")}
                   for e in list(s.events)[-EVENTS_FOR_LLM:]]
    return d


class RosBackend:
    SERVICES = {
        "pause_navigation": (Trigger, "/nav_executive/pause_navigation"),
        "resume_navigation": (Trigger, "/nav_executive/resume_navigation"),
        "list_places": (S.ListPlaces, "/place_registry/list_places"),
        "find_place": (S.FindPlace, "/place_registry/find_place"),
        "get_place_info": (S.GetPlaceInfo, "/place_registry/get_place_info"),
        "find_road": (S.FindRoad, "/nav_executive/find_road"),
        "get_robot_state": (S.GetRobotState, "/nav_executive/get_robot_state"),
        "preview_route": (S.PreviewRoute, "/nav_executive/preview_route"),
        "start_navigation": (S.StartNavigation, "/nav_executive/start_navigation"),
        "get_navigation_status": (S.GetNavStatus, "/nav_executive/get_nav_status"),
        "cancel_navigation": (S.CancelNavigation, "/nav_executive/cancel_navigation"),
        "close_road": (S.CloseRoad, "/nav_executive/close_road"),
        "reopen_road": (S.ReopenRoad, "/nav_executive/reopen_road"),
    }

    def __init__(self, node, callback_group=None, timeout_s=15.0):
        self.node = node
        self.timeout_s = timeout_s
        self.submitted_ns = 0  # set by the single Agent worker at turn entry
        self.motion = node.create_client(S.AgentMotion, "/nav_executive/agent_motion",
                                         callback_group=callback_group)
        self.clients = {name: node.create_client(typ, srv, callback_group=callback_group)
                        for name, (typ, srv) in self.SERVICES.items()}

    def call(self, name, args):
        if self.submitted_ns and name in ("start_navigation", "resume_navigation", "cancel_navigation", "pause_navigation"):
            if not self.motion.wait_for_service(timeout_sec=2.0):
                return {"error": "Agent 导航控制接口未连接。"}
            if name == "start_navigation" and args.get("replace_current_task"):
                operation = "start_or_replace"
            elif name == "start_navigation" and args.get("preserve_current_task"):
                operation = "start_occupied_recovery"
            else:
                operation = name
            request = S.AgentMotion.Request(submitted_ns=self.submitted_ns, operation=operation,
                                            target=str(args.get("place_id") or args.get("task_id") or ""))
            result = _wait(self.motion.call_async(request), self.timeout_s)
            if result is None:
                return {"error": "导航操作响应超时，未确认执行结果。"}
            if name == "start_navigation":
                return {"accepted": result.success, "task_id": result.task_id, "reject_reason": result.message}
            if name == "cancel_navigation":
                return {"canceled": result.success, "final_state": result.message}
            return {"success": result.success, "message": result.message}
        if name == "set_navigation_speed":
            return {"success": False, "error": "当前模式暂不支持语音调速，请在实机控制台中使用。"}
        if name == "auto_relocalize":
            return {"success": False, "localized": False, "error": "当前模式暂不支持自动重定位，请在实机控制台中使用。"}
        if name == "start_navigation" and args.get("preserve_current_task"):
            return {"accepted": False, "reject_reason": "MISSING_REQUEST_TIMESTAMP"}
        typ, srv = self.SERVICES[name]
        client = self.clients[name]
        if not client.wait_for_service(timeout_sec=2.0):
            return {"error": f"服务 {srv} 不可用"}
        req = typ.Request()
        if name in ("find_place", "find_road"):
            req.query = str(args.get("query", ""))
        elif name in ("get_place_info", "preview_route", "start_navigation"):
            req.place_id = str(args.get("place_id", ""))
        elif name in ("get_navigation_status", "cancel_navigation"):
            req.task_id = str(args.get("task_id") or "")
        elif name == "close_road":
            req.edge_ids = [int(e) for e in args["edge_ids"]]
            req.reason = str(args.get("reason", ""))
            req.ttl_min = float(args.get("ttl_min") or 0.0)
        elif name == "reopen_road":
            req.edge_ids = [int(e) for e in args["edge_ids"]]
        res = _wait(client.call_async(req), self.timeout_s)
        if res is None:
            return {"error": f"服务 {srv} 超时"}
        if name in ("pause_navigation", "resume_navigation"):
            return {"success": res.success, "message": res.message}
        return getattr(self, "_" + name)(res)

    @staticmethod
    def _list_places(r):
        d = {"map_version": r.map_version, "places": [
            {"place_id": p.place_id, "name": p.name, "navigation_ready": p.has_approach_pose}
            for p in r.places]}
        if r.error:
            d["error"] = r.error
        return d

    @staticmethod
    def _find_place(r):
        candidates = []
        for c in r.candidates:
            item = {"place_id": c.place_id, "name": c.name,
                    "matched_by": c.matched_by, "score": round(c.score, 2)}
            if c.has_approach_node:
                item["approach_node_id"] = c.approach_node_id
            candidates.append(item)
        return {"candidates": candidates, "ambiguous": r.ambiguous}

    @staticmethod
    def _get_place_info(r):
        if not r.found:
            return {"found": False}
        p = r.place
        place = {"place_id": p.place_id, "name": p.name, "aliases": list(p.aliases), "category": p.category,
                 "navigation_ready": p.has_approach_pose}
        if p.has_approach_node:
            place["approach_node_id"] = p.approach_node_id
        if p.has_approach_pose:
            place["approach_pose"] = {"x": p.approach_pose.x, "y": p.approach_pose.y, "yaw": p.approach_pose.theta}
        if p.description:
            place["description"] = p.description
        if p.area_polygon.points:
            place["area_polygon"] = [[q.x, q.y] for q in p.area_polygon.points]
        return {"found": True, "place": place}

    @staticmethod
    def _find_road(r):
        if r.error:
            return {"error": r.error}
        segs = []
        for s in r.segments:
            d = {"edge_ids": list(s.edge_ids), "name": s.name, "class": s.road_class}
            if s.start_node_name:
                d["start_node_name"] = s.start_node_name
            if s.end_node_name:
                d["end_node_name"] = s.end_node_name
            segs.append(d)
        return {"segments": segs, "multiple_segments": r.multiple_segments}

    @staticmethod
    def _get_robot_state(r):
        d = {"localization_state": r.localization_state, "map_version": r.map_version}
        if r.has_pose:
            d["pose"] = {"x": round(r.pose.x, 2), "y": round(r.pose.y, 2), "yaw": round(r.pose.theta, 2)}
        if r.has_nearest_node:
            d["nearest_node_id"] = r.nearest_node_id
            if r.nearest_node_name:
                d["nearest_node_name"] = r.nearest_node_name
        if r.has_at_place:
            d.update(at_place_id=r.at_place_id, at_place_name=r.at_place_name)
        if r.has_battery:
            d["battery_pct"] = round(r.battery_pct)
        if r.active_task_id:
            d["active_task_id"] = r.active_task_id
        return d

    @staticmethod
    def _preview_route(r):
        if r.error:
            return {"error": r.error, "closed_edges_in_effect": list(r.closed_edges_in_effect)}
        return {"node_ids": list(r.node_ids), "edge_ids": list(r.edge_ids), "length_m": round(r.length_m, 1),
                "est_duration_s": round(r.est_duration_s), "closed_edges_in_effect": list(r.closed_edges_in_effect)}

    @staticmethod
    def _start_navigation(r):
        d = {"accepted": r.accepted}
        if r.task_id:
            d["task_id"] = r.task_id
        if r.reject_reason:
            d["reject_reason"] = r.reject_reason
        return d

    @staticmethod
    def _get_navigation_status(r):
        return nav_status_dict(r.status) if r.found else {"found": False}

    @staticmethod
    def _cancel_navigation(r):
        return {"canceled": r.canceled, "final_state": r.final_state}

    @staticmethod
    def _close_road(r):
        if r.error:
            return {"error": r.error}
        # expires_at is node-clock time; the LLM gets it as seconds only (ttl was given by the user / default)
        return {"applied": r.applied, "expires_at_s": r.expires_at.sec} if r.applied else {"applied": False}

    @staticmethod
    def _reopen_road(r):
        if r.error:
            return {"error": r.error}
        return {"applied": r.applied, "reopened_edge_ids": list(r.reopened_edge_ids)}
