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

import re


_QUOTES_RE = re.compile(r'[“"「『][^”"」』]*[”"」』]')
_NON_GO_RE = re.compile(r"不要|别|不用|不能|如果|假如|翻译|复述|朗读|多远|多久|几分钟|距离|时间|查询|查看|介绍|在哪|吗|[?？]")
_CLAUSE_GO_RE = re.compile(
    r"(?:小浙[，, ]*)?(?:请|麻烦)?(?:你)?(?:现在|直接|先|赶紧|快)?(?:帮我|给我)?"
    r"(?:带(?:我|我们)(?:前往|去|到)|(?:我要|我想|我们|直接|你)?(?:去|到)|导航(?:前往|去|到|至)?|前往|改去|换去|改到)"
    r"([^，,。！？!?；;“”「」]+)"
)
_OPPOSITE_GROUPS = (
    ("东", "西"),
    ("南", "北"),
    ("前", "后"),
    ("左", "右"),
    ("一", "二", "三", "四", "五", "六", "七", "八", "九", "十"),
)


def _has_opposite_conflict(a, b):
    for group in _OPPOSITE_GROUPS:
        in_a = {ch for ch in group if ch in a}
        in_b = {ch for ch in group if ch in b}
        if in_a and in_b and in_a != in_b:
            return True
    return False


def _destination_matches(destination, name, query):
    if not destination:
        return False
    name = (name or "").strip()
    query = (query or "").strip()
    if destination in (name, query):
        return True
    if name and (name in destination or destination in name) and not _has_opposite_conflict(destination, name):
        return True
    if name and not _has_opposite_conflict(destination, name):
        shared = len(set(destination) & set(name))
        need = max(2, (min(len(destination), len(name)) + 1) // 2)
        if shared >= need:
            return True
    return False


def requested_destination(text):
    """Affirmative destination for motion / switch / occupied-start recovery."""
    unquoted = _QUOTES_RE.sub(" ", text or "").strip()
    if not unquoted or _NON_GO_RE.search(unquoted):
        return ""
    if (re.search(r"速度|挡位|档位|米每秒|m/s|高速[档挡]|中速[档挡]|低速[档挡]|重定位|重新定位|定位一下|自己(?:的)?位置", unquoted)
            and not re.search(r"带(?:我|我们)|导航|前往|改去|换去", unquoted)):
        return ""
    command = re.sub(r"不去[^，,。！？!?；;]+了[，,]?\s*", "", unquoted)
    clauses = [c.strip() for c in re.split(r"[，,。！!；;]", command) if c.strip()]
    for clause in reversed(clauses):
        clause = clause.rstrip("吧啊呀哦呢了 ").strip()
        match = _CLAUSE_GO_RE.search(clause)
        if match:
            dest = match.group(1).strip().rstrip("吧啊呀哦呢了 ").strip()
            if dest and dest not in ("那里", "那边", "这儿", "那儿", "这", "那", "哪里", "哪儿", "哪"):
                return dest
    return ""


class Guard:
    def __init__(self, confirm_distance_m=None):
        # Accept legacy callers; distance no longer creates a confirmation gate.
        self.turn = 0
        self.resume_requested = False
        self.pause_requested = False
        self.destination = ""
        self.matched_destination = None
        self.switch_destination = None
        self.switch_preview_ok = False
        self.place_ids = set()
        self.segments = []            # list of edge-id sets from find_road
        self.task_ids = set()
        self.previews = {}            # place_id -> {"turn", "length_m", "ok"}
        self.ambiguous_ids = {}       # turn -> place_ids from an ambiguous find_place in that turn

    def new_turn(self, text=""):
        self.turn += 1
        self.destination = requested_destination(text)
        self.matched_destination = None
        self.switch_destination = None
        self.switch_preview_ok = False

    def check(self, tool, args):
        """Return an error string for the LLM, or None when the call may run."""
        if tool == "cancel_navigation" and self.destination and not self.switch_preview_ok:
            return "更换目标前，应先对新目标成功预览路线。当前任务保留。"
        if tool == "resume_navigation" and not self.resume_requested:
            return "本轮未要求继续或恢复导航。明确要去某地点时，应重新查询地点、预览路线并提交新导航任务。"
        if tool == "pause_navigation" and not self.pause_requested:
            return "本轮未明确要求暂停导航或遥控接管。请按用户原意处理；意思不清楚时询问用户。"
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
            candidates = result.get("candidates") or []
            if candidates and not result.get("ambiguous", True):
                first = candidates[0]
                query = args.get("query", "").strip()
                if _destination_matches(self.destination, first.get("name"), query):
                    self.switch_destination = first["place_id"]
                    self.matched_destination = first["place_id"]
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
            self.switch_preview_ok = not result.get("error") and args["place_id"] == self.switch_destination
            self.previews[args["place_id"]] = {"turn": self.turn, "length_m": result.get("length_m", 0.0),
                                               "ok": not result.get("error")}
        elif tool == "start_navigation" and result.get("task_id"):
            self.task_ids.add(result["task_id"])
        elif tool == "get_navigation_status" and result.get("task_id"):
            self.task_ids.add(result["task_id"])
