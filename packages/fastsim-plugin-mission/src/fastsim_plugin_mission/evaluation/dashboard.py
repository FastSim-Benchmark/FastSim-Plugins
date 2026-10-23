"""Read-only local dashboard over canonical batch artifacts, with live RGB."""

from __future__ import annotations

import json
import hashlib
import math
import mimetypes
import os
import re
import time
import urllib.parse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .._contract import PLUGIN_VERSION
from .artifacts import read_json
from .camera_capture import camera_map

DASHBOARD_SERVICE = "fastsim.mission-evaluation.dashboard/1"
_RGB_TAIL_BYTES = 64 * 1024


def template_bytes():
    return Path(__file__).with_name("web").joinpath("dashboard.html").read_bytes()


def template_version():
    return hashlib.sha256(template_bytes()).hexdigest()


def _updated(path, now):
    try:
        modified = path.stat().st_mtime
    except OSError:
        return dict(updated_at=None, updated_age_s=None)
    return dict(updated_at=datetime.fromtimestamp(modified, timezone.utc).isoformat(),
                updated_age_s=max(0.0, now - modified))


def _recent_rgb_frames(run, run_id, cameras, now):
    """Read a bounded JSONL tail; incomplete or different-run frames are ignored."""
    if run_id is None:
        return {}
    try:
        with (run / "rgb-timestamps.jsonl").open("rb") as stream:
            size = stream.seek(0, os.SEEK_END)
            offset = max(0, size - _RGB_TAIL_BYTES)
            stream.seek(offset)
            data = stream.read(_RGB_TAIL_BYTES)
    except OSError:
        return {}
    if offset:
        data = data.partition(b"\n")[2]
    frames = {}
    for line in data.splitlines(keepends=True):
        if not line.endswith(b"\n"):
            continue
        try:
            row = json.loads(line)
        except (ValueError, UnicodeError):
            continue
        if not isinstance(row, dict) or row.get("run_id") != run_id:
            continue
        name = row.get("camera")
        if not isinstance(name, str) or name not in cameras:
            continue
        tick, sim_time = row.get("tick"), row.get("sim_time_s")
        if (type(tick) is not int or tick < 0 or type(sim_time) not in (int, float)
                or not math.isfinite(sim_time) or sim_time < 0):
            continue
        if name in frames and tick < frames[name]["tick"]:
            continue
        value = dict(run_id=run_id, camera=name, tick=tick, sim_time_s=sim_time,
                     generation=row.get("generation"), updated_at=None, updated_age_s=None)
        # Only stat the recorded image within this run's known camera directory.
        # The JSONL's absolute path never grants access outside the episode.
        filename = Path(str(row.get("path", ""))).name
        if re.fullmatch(r"[0-9]+\.jpg", filename):
            image = (run / "rgb" / name / filename).resolve()
            if image.is_relative_to((run / "rgb" / name).resolve()):
                value.update(_updated(image, now))
        frames[name] = value
    return frames


def _live_progress(run, base, report, runner, run_live):
    now = time.time()
    score_update = _updated(base / "scoring-live.json", now)
    frames = _recent_rgb_frames(run, report.get("run_id"), report["cameras"], now)
    latest = max(frames.values(), key=lambda frame: (frame["sim_time_s"], frame["tick"]), default=None)
    return dict(
        schema="mission-evaluation-live-progress/1", run_id=report.get("run_id"),
        runner_status=runner.get("status"), run_status=run_live.get("status"),
        runtime_status=report.get("runtime_status"), final=report.get("final"),
        stop_reason=runner.get("stop_reason"),
        sim_time_s=report.get("sim_time_s", run_live.get("sim_duration_s")),
        score_updated_at=score_update["updated_at"], score_updated_age_s=score_update["updated_age_s"],
        latest_frame_sim_time_s=latest["sim_time_s"] if latest else None,
        latest_frame_tick=latest["tick"] if latest else None,
        rgb_updated_at=latest["updated_at"] if latest else None,
        rgb_updated_age_s=latest["updated_age_s"] if latest else None,
        frames=frames,
    )


def _video_exports(root, batch):
    """Report files that exist now; never infer export success from a score."""
    def available(path):
        try:
            resolved = path.resolve()
            return resolved.is_relative_to(root) and resolved.is_file() and resolved.stat().st_size > 0
        except OSError:
            return False

    return dict(
        batch=available(root / "all-episodes.mp4"),
        episodes={str(row["episode_id"]): available(root / f"episode-{row['episode_id']:03d}" / "evaluation.mp4")
                  for row in batch.get("episodes", ())
                  if type(row.get("episode_id")) is int and row["episode_id"] > 0},
    )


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
    run_live = read_json(run / "run-live.json", {})
    if report.get("run_id") is None:
        report["run_id"] = run_live.get("run_id")
    report["video_exports"] = _video_exports(root, report["batch"])
    report["live_progress"] = _live_progress(run, base, report, runner, run_live)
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
