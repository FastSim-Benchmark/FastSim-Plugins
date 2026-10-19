"""Read-only local dashboard over canonical batch artifacts, with live RGB."""

from __future__ import annotations

import json
import hashlib
import mimetypes
import os
import re
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .._contract import PLUGIN_VERSION
from .artifacts import read_json
from .camera_capture import camera_map

DASHBOARD_SERVICE = "fastsim.mission-evaluation.dashboard/1"


def template_bytes():
    return Path(__file__).with_name("web").joinpath("dashboard.html").read_bytes()


def template_version():
    return hashlib.sha256(template_bytes()).hexdigest()


def read_status(batch, *, runner=None):
    root = Path(batch).resolve()
    runner = read_json(root / "runner-status.json", {}) if runner is None else runner
    manifest = read_json(root / "manifest.json", {})
    base = Path(runner.get("scoring_directory", str(root / "episode-001"))).resolve()
    run = Path(runner.get("run_directory", str(base))).resolve()
    if not base.is_relative_to(root) or not run.is_relative_to(root):
        raise ValueError("Dashboard episode directory escapes batch")
    cameras = manifest.get("cameras") or {p.name: p.name for p in (run / "rgb").glob("*") if p.is_dir()}
    report = read_json(base / "scoring-live.json", dict(actions={}, runtime_status="preparing"))
    report.update(
        batch=read_json(root / "summary.json", {}),
        batch_directory=str(root),
        runner=runner,
        episode_id=runner.get("episode_id"),
        sample_id=report.get("sample_id", runner.get("sample_id")),
        cameras=camera_map(cameras),
        identity=manifest.get("display", {}).get("title", f"Mission Evaluation · {PLUGIN_VERSION}"),
        evaluation_mode=manifest.get("evaluation_mode", "model_inference"),
        dashboard_template_version=template_version(),
    )
    if report.get("run_id") is None:
        report["run_id"] = read_json(run / "run-live.json", {}).get("run_id")
    return report


def handler(batch, *, state_file=None):
    fixed_root = Path(batch).resolve()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            root = fixed_root
            if state_file is not None:
                root = Path(read_json(state_file)["batch_directory"]).resolve()
            route = urllib.parse.urlsplit(self.path).path
            if route == "/health":
                data = json.dumps(
                    dict(
                        service=DASHBOARD_SERVICE,
                        pid=os.getpid(),
                        batch_directory=str(root),
                        state_file=str(state_file) if state_file else None,
                    )
                ).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
                return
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
                data = template_bytes()
                version = hashlib.sha256(data).hexdigest()
                data = data.replace(
                    b"<meta charset=",
                    ('<meta name="dashboard-template-version" content="' + version + '"><meta charset=').encode(),
                    1,
                )
                mime = "text/html; charset=utf-8"
            elif route == "/status":
                data = json.dumps(read_status(root), ensure_ascii=False).encode()
                mime = "application/json"
            elif route.startswith("/rgb/"):
                requested_run = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query).get("run_id", [None])[0]
                actual_run = read_json(run / "run-live.json", {}).get("run_id")
                if actual_run is None:
                    actual_run = read_json(base / "scoring-live.json", {}).get("run_id")
                if requested_run is not None and requested_run != actual_run:
                    self.send_error(409, "The active evaluation run changed")
                    return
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
                "/dashboard.png",
                "/dashboard.html",
                "/report.md",
                "/episodes.csv",
                "/atomic-results.csv",
                "/atomic-summary.csv",
                "/all-episodes.mp4",
            } or re.fullmatch(r"/episode/\d{3,}/(?:dashboard\.(?:png|html)|evaluation\.mp4)", route):
                parts = route.split("/")
                path = root / (f"episode-{parts[2]}/{parts[3]}" if route.startswith("/episode/") else route[1:])
                path = path.resolve()
                if not path.is_relative_to(root):
                    self.send_error(400)
                    return
                if not path.is_file():
                    self.send_error(404)
                    return
                # Stream large videos; no read_bytes on potentially multi-GB artifacts.
                self.send_response(200)
                self.send_header("Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream")
                self.send_header("Content-Length", str(path.stat().st_size))
                self.send_header("Cache-Control", "no-store")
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


def serve(batch, *, host="127.0.0.1", port=8766, state_file=None):
    server = ThreadingHTTPServer((host, port), handler(batch, state_file=state_file))
    server.serve_forever()
