"""Conversation history compaction for agent_core.

Why: on Thor the 30B model reads uncached prompt text at ~1.4k tokens/s (Marlin FP8) and a user turn
makes ~3 LLM calls. The history must stay bounded (16k context), but every change to earlier messages
costs a full re-read (see Compactor). A fixed "last 2 turns" window was too short, and dropping old tool
exchanges entirely made the model copy the "answer without tools" pattern it then saw in the history.

What: the history is append-only until it exceeds `history_token_budget`; then, in one step, the newest
turns stay full (within FULL_SHARE of the target), older ones become compact while the target allows,
and the oldest whole turns that still do not fit (or are beyond `history_max_turns`) are dropped and
summarised by a memo.

  full     messages exactly as they happened (the newest `history_full_turns_min` turns always)
  compact  same messages, but each tool result (and the status record in event messages) is replaced by
           a short version built BY CODE from that result: ids, names and key numbers stay, bulky
           fields (route node lists, polygons, event logs, poses) go, and it says which turn it is from
  dropped  removed; one memo message quotes what the user said in those turns and lists what earlier
           tool results said about places, roads, closures and the last task

Nothing here is written by the LLM: every value in a compact result or in the memo was in a tool result
(manual 2.2: the LLM never produces status fields). The guard keeps its own record of returned ids, so
ids from dropped turns stay valid.
"""
import json

COMPACT_NOTE = "（第{turn}轮的结果，已精简；位置、进度、电量等实时信息可能已变化，需要时重新调用工具）"
MEMO_HEAD = "[会话备忘] 以下由程序根据本次对话更早的工具结果整理，这些早期对话已省略："
MSG_OVERHEAD_TOKENS = 6
MEMO_UTTERANCES = 20       # user utterances from dropped turns quoted in the memo (they are short)
TARGET_SHARE = 0.5         # a compaction step shrinks the history to this share of budget / max_turns
FULL_SHARE = 0.6           # within that, full turns may use this share; the rest is for compact turns


def estimate_tokens(text):
    """Rough token count without a tokenizer: CJK ~1 token per char, ASCII ~3.5 chars per token."""
    ascii_n = sum(1 for c in text if ord(c) < 128)
    return int(ascii_n / 3.5 + (len(text) - ascii_n) * 0.9) + 1


def message_tokens(m):
    n = estimate_tokens(m.get("content") or "")
    for c in m.get("tool_calls") or []:
        n += estimate_tokens(c["function"]["name"] + (c["function"].get("arguments") or ""))
    return n + MSG_OVERHEAD_TOKENS


def _pick(d, keys):
    return {k: d[k] for k in keys if k in d}


def compact_status(s):
    if not s.get("task_id"):
        return s
    out = _pick(s, ["task_id", "place_id", "place_name", "state", "distance_remaining_m", "eta_s",
                    "current_edge_name", "failure_reason", "localization_state"])
    if s.get("recoveries"):
        out["recoveries"] = s["recoveries"]
    return out


def compact_result(tool, r):
    """Short version of one tool result, built only from that result's own fields."""
    if not isinstance(r, dict) or "error" in r and tool != "preview_route":
        return r
    if tool == "find_place":
        return {"candidates": [_pick(c, ["place_id", "name"]) for c in r.get("candidates", [])],
                "ambiguous": r.get("ambiguous", False)}
    if tool == "get_place_info":
        if not r.get("found"):
            return r
        return {"found": True, "place": _pick(r["place"], ["place_id", "name", "category", "description"])}
    if tool == "find_road":
        return {"segments": [_pick(s, ["edge_ids", "name", "start_node_name", "end_node_name"])
                             for s in r.get("segments", [])],
                "multiple_segments": r.get("multiple_segments", False)}
    if tool == "get_robot_state":
        return _pick(r, ["localization_state", "nearest_node_name", "at_place_id", "at_place_name",
                         "battery_pct", "active_task_id"])
    if tool == "preview_route":
        return _pick(r, ["error"]) if r.get("error") else _pick(r, ["length_m", "est_duration_s"])
    if tool == "get_navigation_status":
        return compact_status(r)
    return r            # start / cancel / close / reopen results are already short


class Memo:
    """Facts from tool results, kept for the memo that replaces dropped turns."""

    def __init__(self):
        self.places = {}          # place_id -> name
        self.roads = {}           # tuple(edge_ids) -> name
        self.closed = {}          # tuple(edge_ids) -> name, closed in this session and not reopened
        self.last_task = None     # (task_id, place_id)

    def record(self, tool, args, r):
        if not isinstance(r, dict) or r.get("error"):
            return
        if tool == "find_place":
            self.places.update({c["place_id"]: c["name"] for c in r.get("candidates", [])})
        elif tool == "get_place_info" and r.get("found"):
            self.places[r["place"]["place_id"]] = r["place"]["name"]
        elif tool == "get_robot_state" and r.get("at_place_id"):
            self.places[r["at_place_id"]] = r.get("at_place_name", r["at_place_id"])
        elif tool == "find_road":
            self.roads.update({tuple(s["edge_ids"]): s["name"] for s in r.get("segments", [])})
        elif tool == "close_road" and r.get("applied"):
            ids = tuple(args.get("edge_ids") or [])
            self.closed[ids] = self.roads.get(ids, "")
        elif tool == "reopen_road" and r.get("applied"):
            gone = set(r.get("reopened_edge_ids") or [])
            self.closed = {k: v for k, v in self.closed.items() if not gone.issuperset(k)}
        elif tool == "start_navigation" and r.get("accepted"):
            self.last_task = (r.get("task_id", ""), args.get("place_id", ""))

    def render(self, earlier_user=()):
        def ids(k):
            return ",".join(str(e) for e in k)
        parts = []
        if earlier_user:
            parts.append("用户更早说过的话（按顺序）：" + " / ".join(f"「{u}」" for u in earlier_user[-MEMO_UTTERANCES:]))
        if self.places:
            parts.append("找到过的地点（名称 / place_id）：" + "、".join(f"{n}/{p}" for p, n in self.places.items()))
        if self.roads:
            parts.append("找到过的路段（名称 / edge_ids）：" + "、".join(f"{n}/[{ids(k)}]" for k, n in self.roads.items()))
        if self.closed:
            parts.append("本次对话中关闭且尚未恢复的路段：" + "、".join(f"{n}/[{ids(k)}]" for k, n in self.closed.items()))
        if self.last_task:
            parts.append(f"最近一次发起的导航任务：{self.last_task[0]}（目的地 {self.last_task[1]}）")
        parts.append("位置、进度、电量等实时信息请重新调用工具获取。")
        return MEMO_HEAD + "\n" + "\n".join(f"- {p}" for p in parts)


def _render(m, level):
    """One stored history message -> message dict for the API at the given level."""
    out = {k: v for k, v in m.items() if not k.startswith("_")}
    if level == "compact":
        if m["role"] == "tool" and "_tool" in m:
            out["content"] = COMPACT_NOTE.format(turn=m["_turn"]) + json.dumps(
                compact_result(m["_tool"], m["_result"]), ensure_ascii=False)
        elif "_event" in m:
            etype, detail, status = m["_event"]
            out["content"] = (f"[系统事件] {etype} {json.dumps(detail, ensure_ascii=False)}\n"
                              f"状态记录（第{m['_turn']}轮，已精简）：{json.dumps(compact_status(status), ensure_ascii=False)}")
    return out


def _levels(turns, budget, full_min, max_turns):
    """Newest first: full while within FULL_SHARE of the budget, then compact while the whole budget
    allows; the rest is dropped. (Without the share, a few big full turns used the whole budget and
    older turns were dropped instead of compacted.)"""
    levels, used = {}, 0
    for i, (t, msgs) in enumerate(reversed(turns)):
        if i >= max_turns:
            break
        full = sum(message_tokens(_render(m, "full")) for m in msgs)
        compact = sum(message_tokens(_render(m, "compact")) for m in msgs)
        if i < full_min or ("compact" not in levels.values() and used + full <= budget * FULL_SHARE):
            levels[t], used = "full", used + full
        elif i >= full_min and used + compact <= budget:
            levels[t], used = "compact", used + compact
        else:
            break                                  # this and all older turns are dropped
    return levels, used


class Compactor:
    """Decides, per turn, full / compact / dropped, and keeps those decisions between requests.

    vLLM reuses the already-computed prefix of a prompt (prefix caching). An append-only history is
    therefore cheap: each request only processes what was added (a 28-turn test session: 7.2k-token
    prompts, still 0.85 s per turn). Changing an early message makes vLLM re-read everything after it;
    the old sliding 40-message window did that on every request once a session was long (2 s -> 10 s),
    and re-deciding the levels on every request did it too (1.8 s).

    So the levels are frozen: new turns are appended in full and nothing earlier changes until the
    history exceeds `budget`; then all turns are re-levelled at once to fit TARGET_SHARE of the budget
    (one full re-read, about every 8-10 turns), and frozen again.
    """

    def __init__(self, budget, full_min, max_turns):
        self.budget, self.max_turns = budget, max_turns
        self.full_min = max(1, full_min)           # the current turn is always sent
        self.levels = {}                           # turn -> "full" | "compact" (frozen)
        self.floor = 0                             # turns before this are dropped
        self.memo_text = ""                        # memo for the dropped turns, frozen like the levels
        self.compactions = 0

    def build(self, history, memo):
        """History (stored messages with private "_" keys) -> (API messages, stats dict).

        Turns are never split: a turn is the user / event message with everything that followed it.
        """
        turns = []
        for m in history:
            if m["_turn"] < self.floor:
                continue
            if not turns or m["_turn"] != turns[-1][0]:
                turns.append((m["_turn"], []))
            turns[-1][1].append(m)
        levels = {t: self.levels.get(t, "full") for t, _ in turns}
        used = sum(message_tokens(_render(m, levels[t])) for t, msgs in turns for m in msgs)
        if used > self.budget or len(turns) > self.max_turns:
            levels, used = _levels(turns, int(self.budget * TARGET_SHARE), self.full_min,
                                   max(self.full_min, int(self.max_turns * TARGET_SHARE)))
            self.floor = min(levels)
            turns = [(t, msgs) for t, msgs in turns if t >= self.floor]
            self.compactions += 1
            # memo written once per compaction step (it sits at the front: changing it would make
            # every later request re-read the whole prompt)
            said = [m["content"] for m in history if m["_turn"] < self.floor and m["role"] == "user"
                    and "_event" not in m and not m["content"].startswith("[系统校验]")]
            self.memo_text = memo.render(said) if self.floor > min(m["_turn"] for m in history) else ""
        self.levels = levels
        out = []
        dropped = len({m["_turn"] for m in history if m["_turn"] < self.floor})
        if dropped and self.memo_text:
            out.append({"role": "user", "content": self.memo_text})
        for t, msgs in turns:
            out.extend(_render(m, levels[t]) for m in msgs)
        stats = {"turns": len(turns) + dropped, "full": sum(v == "full" for v in levels.values()),
                 "compact": sum(v == "compact" for v in levels.values()), "dropped": dropped,
                 "history_tokens_est": used, "compactions": self.compactions}
        return out, stats
