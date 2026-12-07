"""Embed prepared trajectory metadata in a local-only, file://-usable viewer."""

import json
from pathlib import Path

ROOT = Path(__file__).parent
OUTPUT = ROOT / "output/cross_session_480map_300query/alignment"

# Images remain relative files; JSON is embedded so opening HTML needs no server/fetch.
data = json.loads((OUTPUT / "data.json").read_text(encoding="utf-8"))
template = (ROOT / "manual_alignment_viewer.html").read_text(encoding="utf-8")
payload = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
(OUTPUT / "index.html").write_text(template.replace("__ALIGNMENT_DATA__", payload), encoding="utf-8")
print(OUTPUT / "index.html")
