"""Resolve a place mentioned in a finalized voice request against the active catalog."""
import re

REQUEST = re.compile(r"(?:^|[，,。；;\s])(?:请)?(?:去|前往)|(?:我(?:们)?(?:要|想)?|导航|带我(?:们)?|领我(?:们)?)去|导航到|带我(?:们)?到")
OTHER_INTENT = re.compile(r"不去|不要|不想|别去|不用|如果|假如|等会|等下|先别|取消|暂停|停车|停下|接管|"
                          r"翻译|朗读|引用|怎么|多远|多久|能否|能不能|可不可以|是不是|昨天|刚才|下次|明天|"
                          r"待会|过会|一会|附近|距离|[?？吗“”「」]")


def resolve_voice_place(text, query, result, catalog):
    """Reuse the old single-name spelling match, only after ordinary lookup missed."""
    if result.get("candidates") != [] or result.get("error") or OTHER_INTENT.search(text):
        return result
    directions = list(REQUEST.finditer(text))
    if not directions or not query:
        return result
    places = catalog()
    if places.get("error"):
        return places
    from dog_nav_nodes.textmatch import score

    items = places["places"]
    if any(p["name"] in text for p in items):
        return result
    candidates = {}
    for direction in directions:
        tail = text[direction.end():]
        for place in items:
            name = place["name"]
            fragment = tail[:len(name)]
            if len(name) < 2 or len(fragment) != len(name):
                continue
            max_diff = 1 if len(name) <= 3 else min(2, len(name) // 2)
            mismatches = sum(a != b for a, b in zip(fragment, name))
            if mismatches == 0 or mismatches > max_diff or (len(name) - mismatches) < max(1, (len(name) + 1) // 2):
                continue
            if fragment not in query:
                continue
            value, method = score(fragment, name)
            candidates[place["place_id"]] = {
                "place_id": place["place_id"], "name": name, "score": value,
                "matched_by": method, "matched_text": fragment,
            }
    if not candidates:
        return result
    return {"candidates": list(candidates.values()), "ambiguous": len(candidates) > 1}
