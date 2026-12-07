"""Evaluate agent_core against the local LLM with the mock backend (manual phase 4).

Run:  ros2 run dog_nav_agent evaluate --testset eval/testset.yaml --out eval/results/<name>.md
           [--base-url http://127.0.0.1:8000/v1] [--params <agent_params.yaml>]
Report: tool-sequence accuracy, argument accuracy, guard blocks, latency per turn, failing turns
and every reply text (so wording and invented facts can be reviewed by a person).
"""
import argparse
import collections
import json
import os
import statistics
import time

import yaml
from ament_index_python.packages import get_package_share_directory

from dog_nav_agent.agent import AgentCore
from dog_nav_agent.llm import LLM
from dog_nav_agent.mock_backend import MockBackend


def load_params(path):
    with open(path) as f:
        return yaml.safe_load(f)["/**"]["ros__parameters"]


def seq_ok(actual, turn):
    options = [turn.get("expect", [])] + turn.get("alt", [])
    if turn.get("unordered"):
        return any(collections.Counter(actual) == collections.Counter(o) for o in options)
    return any(actual == o for o in options)


def args_ok(calls, turn):
    for tool, want in (turn.get("args") or {}).items():
        got = [c["args"] for c in calls if c["name"] == tool and not c["blocked"]]
        if not got:
            continue                     # tool absent: already counted as a sequence error
        for a in got:
            for k, v in want.items():
                if k == "edge_ids":
                    if sorted(a.get(k) or []) != sorted(v):
                        return False
                elif a.get(k) != v:
                    return False
    return True


def main():
    share = get_package_share_directory("dog_nav_bringup")
    ap = argparse.ArgumentParser()
    ap.add_argument("--testset", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--base-url", default="http://127.0.0.1:8000/v1")
    ap.add_argument("--params", default=os.path.join(share, "config", "agent_params.yaml"))
    ap.add_argument("--only", default="")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="override an agent parameter, e.g. --set history_token_budget=0")
    a = ap.parse_args()

    base = load_params(a.params)
    for kv in a.set:
        k, v = kv.split("=", 1)
        base[k] = yaml.safe_load(v)
    map_dir = os.path.join(base["map_root"], "current")
    llm = LLM(a.base_url, timeout_s=float(base["llm_timeout_s"]))
    cases = yaml.safe_load(open(a.testset, encoding="utf-8"))
    if a.only:
        cases = [c for c in cases if c["id"] in a.only.split(",")]

    rows, latencies, llm_calls = [], [], []
    for case in cases:
        params = dict(base, **case.get("params", {}))
        backend = MockBackend(map_dir, params, case.get("scenario", {}))
        agent = AgentCore(backend, llm, params)
        for i, turn in enumerate(case["turns"]):
            t0 = time.time()
            if "event" in turn:
                if turn["event"] == "task_finished" and backend.active:
                    # the mock does not drive; a finished task ends and the robot is at its destination
                    t = backend.active
                    t["state"] = turn.get("detail", {}).get("state", "SUCCEEDED")
                    backend.active = None
                    if t["state"] == "SUCCEEDED":
                        ap = backend.pkg.place(t["place_id"])["approach_pose"]
                        backend.pose = (ap["x"], ap["y"], ap.get("yaw", 0.0))
                status = backend.get_navigation_status({})
                out = agent.handle_event(turn["event"], turn.get("detail", {}), status)
                label = f"[事件] {turn['event']}"
            else:
                out = agent.user_turn(turn["say"])
                label = turn["say"]
            wall = time.time() - t0
            executed = [c["name"] for c in out["calls"] if not c["blocked"]]
            row = {"id": f"{case['id']}#{i + 1}", "say": label, "expect": turn.get("expect", []),
                   "actual": executed, "blocked": [(c["name"], c["blocked"]) for c in out["calls"] if c["blocked"]],
                   "seq_ok": seq_ok(executed, turn) and all(s in out["reply"] for s in turn.get("reply_has", [])),
                   "args_ok": args_ok(out["calls"], turn),
                   "has_args": bool(turn.get("args")), "reply": out["reply"], "llm_error": out["llm_error"],
                   "calls": [(c["name"], c["args"]) for c in out["calls"]], "wall_s": round(wall, 2),
                   "llm_calls": out["llm_calls"], "prompt_tokens": out["prompt_tokens"],
                   "hist": agent.last_stats}
            rows.append(row)
            latencies.append(wall)
            llm_calls.append(out["llm_calls"])
            print(f"{'OK ' if row['seq_ok'] and row['args_ok'] else 'BAD'} {row['id']:10s} {wall:5.2f}s "
                  f"prompt={out['prompt_tokens']:5d} {executed} {row['reply'][:40]}", flush=True)

    n = len(rows)
    seq = sum(r["seq_ok"] for r in rows)
    with_args = [r for r in rows if r["has_args"]]
    argn = sum(r["args_ok"] for r in with_args)
    errors = sum(bool(r["llm_error"]) for r in rows)
    blocked = sum(len(r["blocked"]) for r in rows)
    lat = sorted(latencies)
    toks = [r["prompt_tokens"] for r in rows]
    k = max(1, min(5, n // 3))
    hist_cfg = ", ".join(f"{h}={base.get(h)}" for h in
                         ("history_token_budget", "history_full_turns_min", "history_max_turns"))
    lines = [f"# Agent evaluation: {llm.model}", "",
             f"- test set: `{a.testset}`, {len(cases)} cases, {n} turns; LLM `{a.base_url}` temperature 0",
             f"- history: {hist_cfg}" + (f"; overrides: {', '.join(a.set)}" if a.set else ""),
             f"- prompt tokens per turn (largest request): mean {statistics.mean(toks):.0f}, max {max(toks)}; "
             f"first {k} turns mean latency {statistics.mean(latencies[:k]):.2f} s, last {k} turns "
             f"{statistics.mean(latencies[-k:]):.2f} s",
             f"- **tool sequence correct: {seq}/{n} = {100 * seq / n:.1f}%**",
             f"- **arguments correct (turns with expected args): {argn}/{len(with_args)} = "
             f"{100 * argn / max(1, len(with_args)):.1f}%**",
             f"- calls blocked by guard: {blocked}; LLM errors/timeouts: {errors}",
             f"- latency per turn (s): mean {statistics.mean(lat):.2f}, median {statistics.median(lat):.2f}, "
             f"p90 {lat[int(0.9 * (n - 1))]:.2f}, max {lat[-1]:.2f}; LLM calls per turn mean "
             f"{statistics.mean(llm_calls):.2f}", "",
             "## Failing turns", "", "| turn | utterance | expected | actual | blocked | reply |", "|---|---|---|---|---|---|"]
    for r in rows:
        if not (r["seq_ok"] and r["args_ok"]):
            lines.append(f"| {r['id']} | {r['say']} | {', '.join(r['expect']) or '—'} | "
                         f"{', '.join(f'{c}({json.dumps(x, ensure_ascii=False)})' for c, x in r['calls']) or '—'} | "
                         f"{'; '.join(f'{b[0]}: {b[1]}' for b in r['blocked']) or ''} | {r['reply'].replace('|', '/')} |")
    lines += ["", "## All replies", "",
              "| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |",
              "|---|---|---|---|---|---|---|"]
    for r in rows:
        h = r["hist"]
        lines.append(f"| {r['id']} | {r['say']} | {', '.join(r['actual']) or '—'} | {r['wall_s']} | "
                     f"{r['prompt_tokens']} | {h.get('full', '')}/{h.get('compact', '')}/{h.get('dropped', '')} | "
                     f"{r['reply'].replace('|', '/').replace(chr(10), ' ')} |")
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines[:11]))
