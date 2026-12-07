"""Hard rules enforced in code, independent of the prompt (manual 8.1 rule 6).

- place_id / edge_ids / task_id passed by the LLM must have been returned by a tool earlier in this
  conversation (session). "Earlier turn" is allowed on purpose: the manual's own flow
  "导航中改去图书馆" asks the user first and uses find_place's place_id in the next turn.
- start_navigation needs a successful preview_route of the same place in this session.
  Route length never requires another confirmation turn.
- edge_ids for close_road / reopen_road must be one whole segment returned by find_road.
- when find_place returned ambiguous=true in this user turn, start_navigation to any of those
  candidates is blocked until a later turn (the user must choose; added after the phase-4 evaluation,
  where Qwen3.5-4B picked a candidate by itself).
"""


class Guard:
    def __init__(self, confirm_distance_m=None):
        # Accept legacy callers; distance no longer creates a confirmation gate.
        self.turn = 0
        self.resume_requested = False
        self.place_ids = set()
        self.segments = []            # list of edge-id sets from find_road
        self.task_ids = set()
        self.previews = {}            # place_id -> {"turn", "length_m", "ok"}
        self.ambiguous_ids = {}       # turn -> place_ids from an ambiguous find_place in that turn

    def new_turn(self):
        self.turn += 1

    def check(self, tool, args):
        """Return an error string for the LLM, or None when the call may run."""
        if tool == "resume_navigation" and not self.resume_requested:
            return "请用户明确说继续导航或恢复导航；普通对话不能恢复运动。"
        if tool in ("get_place_info", "preview_route", "start_navigation"):
            pid = args.get("place_id")
            if pid not in self.place_ids:
                return "place_id 必须来自本次对话中 find_place 的返回结果，请先调用 find_place"
        if tool == "start_navigation":
            p = self.previews.get(args["place_id"])
            if p is None or not p["ok"]:
                return "出发前必须先对同一地点成功调用 preview_route"
            if args["place_id"] in self.ambiguous_ids.get(self.turn, set()):
                return "find_place 的结果有歧义，必须先把候选名称告诉用户，等用户选择后再出发，不能自己选"
        if tool in ("close_road", "reopen_road"):
            ids = args.get("edge_ids") or []
            if not ids or set(ids) not in self.segments:
                return "edge_ids 必须是本次对话中 find_road 返回的某一段的完整 edge_ids"
        if tool in ("get_navigation_status", "cancel_navigation"):
            tid = args.get("task_id") or ""
            if tid and tid not in self.task_ids:
                return "task_id 必须来自工具返回结果；不确定就不填，表示当前任务"
        return None

    def record(self, tool, args, result):
        """Remember ids that tools returned."""
        if tool == "find_place":
            ids = {c["place_id"] for c in result.get("candidates", [])}
            self.place_ids.update(ids)
            if result.get("ambiguous"):
                self.ambiguous_ids.setdefault(self.turn, set()).update(ids)
        elif tool == "get_place_info" and result.get("found"):
            self.place_ids.add(result["place"]["place_id"])
        elif tool == "get_robot_state":
            if result.get("at_place_id"):
                self.place_ids.add(result["at_place_id"])
            if result.get("active_task_id"):
                self.task_ids.add(result["active_task_id"])
        elif tool == "find_road":
            self.segments.extend(set(s["edge_ids"]) for s in result.get("segments", []))
        elif tool == "preview_route":
            self.previews[args["place_id"]] = {"turn": self.turn, "length_m": result.get("length_m", 0.0),
                                               "ok": not result.get("error")}
        elif tool == "start_navigation" and result.get("task_id"):
            self.task_ids.add(result["task_id"])
        elif tool == "get_navigation_status" and result.get("task_id"):
            self.task_ids.add(result["task_id"])
