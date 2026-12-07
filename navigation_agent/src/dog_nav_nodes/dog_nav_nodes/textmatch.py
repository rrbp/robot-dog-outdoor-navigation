"""Text matching for find_place / find_road (manual 4.3).

Order: exact_name (score 1.0) -> alias (0.95) -> fuzzy (difflib ratio, or containment bonus, < 0.9).
Embedding matching is not implemented yet (no embedding model on the box), so "embedding" is never returned.
"""
import difflib
import re

_STRIP = re.compile(r"[\s　，。！？、,.!?；;：:\"'“”‘’（）()《》<>]+")


def norm(text):
    return _STRIP.sub("", text or "").lower()


def score(query, name, aliases=()):
    """Return (score, matched_by) of query against one item; score 0.0 when nothing matches."""
    q = norm(query)
    if not q:
        return 0.0, "fuzzy"
    if q == norm(name):
        return 1.0, "exact_name"
    if any(q == norm(a) for a in aliases):
        return 0.95, "alias"
    best = 0.0
    for s in (name, *aliases):
        t = norm(s)
        if not t:
            continue
        r = difflib.SequenceMatcher(None, q, t).ratio()
        if t in q or q in t:                       # "带我去东门" contains "东门"
            short, longer = sorted((len(q), len(t)))
            r = max(r, 0.6 + 0.3 * short / longer)
        best = max(best, r)
    return round(min(best, 0.89), 3), "fuzzy"


def rank(query, items, min_score, ambiguity_margin, limit=3):
    """items: iterable of (key, name, aliases). Returns (top list of (key, score, matched_by), ambiguous)."""
    scored = []
    for key, name, aliases in items:
        s, how = score(query, name, aliases)
        if s >= min_score:
            scored.append((key, s, how))
    scored.sort(key=lambda r: -r[1])
    top = scored[:limit]
    ambiguous = len(top) >= 2 and (top[0][1] - top[1][1]) < ambiguity_margin
    return top, ambiguous
