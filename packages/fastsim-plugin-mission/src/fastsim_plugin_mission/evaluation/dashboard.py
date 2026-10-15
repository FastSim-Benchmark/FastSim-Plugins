"""Read-only local dashboard over canonical batch artifacts, with live RGB."""

from __future__ import annotations

import json
import mimetypes
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .artifacts import read_json
from .camera_capture import camera_map


def handler(batch):
    root = Path(batch).resolve()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            route = urllib.parse.urlsplit(self.path).path
            runner = read_json(root / "runner-status.json", {})
            manifest = read_json(root / "manifest.json", {})
            base = Path(runner.get("scoring_directory", str(root / "episode-001"))).resolve()
            if not base.is_relative_to(root):
                self.send_error(400)
                return
            run = Path(runner.get("run_directory", str(base))).resolve()
            if not run.is_relative_to(root):
                self.send_error(400)
                return
            cameras = manifest.get("cameras") or {p.name: p.name for p in (run / "rgb").glob("*") if p.is_dir()}
            cameras = camera_map(cameras)
            if route == "/":
                data = Path(__file__).with_name("web").joinpath("dashboard.html").read_bytes()
                mime = "text/html; charset=utf-8"
            elif route == "/status":
                report = read_json(
                    base / "scoring-live.json",
                    dict(actions={}, runtime_status="preparing", sample_id=runner.get("sample_id")),
                )
                report.update(
                    batch=read_json(root / "summary.json", {}),
                    runner=runner,
                    episode_id=runner.get("episode_id"),
                    cameras=cameras,
                    identity=manifest.get("display", {}).get("title", "Mission Evaluation · 0.1.25"),
                )
                if report.get("run_id") is None:
                    report["run_id"] = read_json(run / "run-live.json", {}).get("run_id")
                data = json.dumps(report, ensure_ascii=False).encode()
                mime = "application/json"
            elif route.startswith("/rgb/"):
                name = urllib.parse.unquote(route[len("/rgb/") :])
                if name not in cameras:
                    self.send_error(404)
                    return
                files = sorted((run / "rgb" / name).glob("*.jpg"))
                data = None
                for path in files[-2:][::-1]:
                    candidate = path.read_bytes()
                    if candidate.endswith(b"\xff\xd9"):
                        data = candidate
                        break
                if data is None:
                    self.send_error(404)
                    return
                mime = "image/jpeg"
            elif route in {"/source", "/spec"}:
                path = base / "admission" / ("source.yaml" if route == "/source" else "evaluation-spec.yaml")
                data = path.read_bytes() if path.exists() else b"Preparing..."
                mime = "text/plain; charset=utf-8"
            elif route in {
                "/summary.json",
                "/summary.png",
                "/report.md",
                "/episodes.csv",
                "/atomic-results.csv",
                "/atomic-summary.csv",
                "/all-episodes.mp4",
            }:
                path = root / route[1:]
                if not path.is_file():
                    self.send_error(404)
                    return
                # Stream large videos; no read_bytes on potentially multi-GB artifacts.
                self.send_response(200)
                self.send_header("Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream")
                self.send_header("Content-Length", str(path.stat().st_size))
                self.end_headers()
                with path.open("rb") as stream:
                    while chunk := stream.read(1024 * 1024):
                        self.wfile.write(chunk)
                return
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

    return Handler


def serve(batch, *, host="127.0.0.1", port=8765):
    server = ThreadingHTTPServer((host, port), handler(batch))
    server.serve_forever()
