#!/usr/bin/env python3
"""Serve the fixed navigation grid and its editable annotation sidecar, without ROS."""
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
from threading import Lock

import yaml

sys.path.insert(0, str(Path(__file__).parents[1]))
from outdoor_navigation.map_catalog import export_catalog


ROOT = Path(__file__).parents[2]
HOST = "0.0.0.0"
PORT = 8769
MAP_META = ROOT / "maps/lite3_480s_stride4/map_meta.yaml"
HTML_FILE = Path(__file__).parents[1] / "viewer/annotation_editor.html"
ANNOTATIONS_LOCK = Lock()


class AnnotationEditor(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            content = HTML_FILE.read_bytes()
            content_type = "text/html; charset=utf-8"
        elif self.path == "/map.pgm":
            content = MAP_IMAGE.read_bytes()
            content_type = "image/x-portable-graymap"
        elif self.path == "/api/map":
            content = json.dumps({
                "map_version": META["map_version"], "frame": META["frame"],
                "frame_id": META["frame_id"], "units": META["units"],
                "bundle_schema": META["bundle_schema"], "places": "/api/places",
                "resolution": GRID["resolution"], "origin": GRID["origin"],
                "image": "/map.pgm", "annotations_path": str(ANNOTATIONS_FILE),
            }, ensure_ascii=False).encode("utf-8")
            content_type = "application/json; charset=utf-8"
        elif self.path == "/api/annotations":
            # Read each time so an explicit reload also sees edits saved by RViz.
            document = yaml.safe_load(ANNOTATIONS_FILE.read_text(encoding="utf-8")) if ANNOTATIONS_FILE.exists() else {
                "frame": META["frame"], "units": "m", "map_version": META["map_version"], "annotations": [],
            }
            content = json.dumps(document, ensure_ascii=False).encode("utf-8")
            content_type = "application/json; charset=utf-8"
        elif self.path == "/api/places":
            with ANNOTATIONS_LOCK:
                content = export_catalog(MAP_META).read_bytes()
            content_type = "application/json; charset=utf-8"
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def do_POST(self):
        if self.path != "/api/annotations":
            self.send_error(404)
            return
        # JSON-only writes keep ordinary cross-origin form submissions out; no CORS.
        if self.headers.get_content_type() != "application/json":
            self.send_error(415, "Use application/json")
            return
        request = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        document = {
            "frame": META["frame"], "units": "m", "map_version": META["map_version"],
            "annotations": [{
                **item,
                "name": item["name"], "type": item["type"],
                "vertices": item["vertices"],
                "map_version": META["map_version"],
            } for item in request["annotations"]],
        }
        # Serialize shared temporary files, never socket reads/writes: an idle client
        # must not block other requests or concurrent catalog exports.
        with ANNOTATIONS_LOCK:
            ANNOTATIONS_FILE.parent.mkdir(parents=True, exist_ok=True)
            temporary = ANNOTATIONS_FILE.with_suffix(".yaml.tmp")
            temporary.write_text(yaml.safe_dump(document, sort_keys=False, allow_unicode=True), encoding="utf-8")
            temporary.replace(ANNOTATIONS_FILE)
            export_catalog(MAP_META)
        content = json.dumps({
            "saved": True, "path": str(ANNOTATIONS_FILE),
            "count": len(document["annotations"]), "map_version": META["map_version"],
        }, ensure_ascii=False).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)


if __name__ == "__main__":
    META = yaml.safe_load(MAP_META.read_text(encoding="utf-8"))
    ANNOTATIONS_FILE = MAP_META.parent / META["annotations"]
    grid_path = MAP_META.parent / META["nav_grid"]
    GRID = yaml.safe_load(grid_path.read_text(encoding="utf-8"))
    MAP_IMAGE = grid_path.parent / GRID["image"]
    # Browsers may pre-open a connection without sending an HTTP request.
    server = ThreadingHTTPServer((HOST, PORT), AnnotationEditor)
    print(f"Annotation editor: http://{HOST}:{PORT}/ (use the board IP remotely)", flush=True)
    print(f"Map: {MAP_META} [{META['map_version']}]", flush=True)
    print(f"Annotations: {ANNOTATIONS_FILE}", flush=True)
    print("Trusted network only: no authentication. No ROS, sensors or motion.", flush=True)
    server.serve_forever()
