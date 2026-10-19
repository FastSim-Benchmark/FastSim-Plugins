"""Freeze the live dashboard template and render a self-contained result image."""

import base64
import importlib.util
import json
import os
import shutil
import time
import tempfile
from contextlib import contextmanager
from pathlib import Path

from .artifacts import atomic_bytes, read_json, sha256, write_json
from .dashboard import read_status


def browser_executable(config):
    if importlib.util.find_spec("playwright") is None:
        raise RuntimeError("Install fastsim-plugin-mission[evaluation-dashboard] for automatic result images")
    explicit = config.get("browser_executable")
    if explicit:
        path = Path(explicit)
        if not path.is_file():
            raise FileNotFoundError(path)
        return str(path.resolve())
    for name in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser"):
        path = shutil.which(name)
        if path:
            return str(Path(path).resolve())
    from playwright.sync_api import sync_playwright

    with sync_playwright() as playwright:
        path = Path(playwright.chromium.executable_path)
    if not path.is_file():
        raise RuntimeError("Install Chromium with: python -m playwright install chromium")
    return str(path)


@contextmanager
def renderer(config):
    from playwright.sync_api import sync_playwright

    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(
            headless=True,
            executable_path=browser_executable(config),
            chromium_sandbox=config.get("browser_sandbox", True),
            args=["--disable-gpu"],
        )
        try:
            page = browser.new_page(viewport=dict(width=1440, height=1000), device_scale_factor=1)
            # This short-lived renderer only reads the generated local page.
            page.route("http://**", lambda route: route.abort())
            page.route("https://**", lambda route: route.abort())
            yield page
        finally:
            browser.close()


def validate_renderer(config):
    from .dashboard_worker import render_png

    with tempfile.TemporaryDirectory(prefix="fastsim-render-check-") as folder:
        html = Path(folder)/"check.html"
        html.write_text('<html data-dashboard-ready="true"><body>Mission result image renderer</body></html>')
        png, _ = render_png(html, config)
        if not png.startswith(b"\x89PNG\r\n\x1a\n"):
            raise RuntimeError("Dashboard renderer did not produce a PNG")


def export_dashboard(output, folder, *, config):
    output, folder = Path(output).resolve(), Path(folder).resolve()
    runner = json.loads((output / "runner-status.json").read_text())
    if folder != output:
        episode = json.loads((folder / "admission/episode.json").read_text())
        runner.update(
            episode_id=episode["episode_id"],
            sample_id=episode["id"],
            run_directory=str(folder),
            scoring_directory=str(folder),
        )
    status = read_status(output, runner=runner)
    if folder != output:
        status["batch"] = read_json(folder / "batch-summary-after-episode.json", status["batch"])
    if not status.get("final"):
        raise ValueError("A dashboard result image requires a settled episode")
    run = Path(runner["run_directory"])
    images = {}
    for camera in status["cameras"]:
        frames = sorted((run / "rgb" / camera).glob("*.jpg"))
        if frames:
            images[camera] = "data:image/jpeg;base64," + base64.b64encode(frames[-1].read_bytes()).decode()
    base = Path(runner["scoring_directory"]) / "admission"
    prefix = os.path.relpath(output, folder).replace(os.sep, "/") + "/"
    payload = dict(
        status=status,
        images=images,
        artifact_prefix=prefix,
        source=(base / "source.yaml").read_text(),
        spec=(base / "evaluation-spec.yaml").read_text(),
    )
    data = json.dumps(payload, ensure_ascii=False, allow_nan=False).replace("<", "\\u003c").replace("&", "\\u0026")
    template = Path(__file__).with_name("web").joinpath("dashboard.html").read_text()
    html = template.replace(
        "<script>", '<script id="snapshot-data" type="application/json">' + data + "</script><script>", 1
    )
    for name in [
        "dashboard.png",
        "dashboard.html",
        "report.md",
        "summary.png",
        "atomic-results.csv",
        "atomic-summary.csv",
        "all-episodes.mp4",
    ]:
        html = html.replace('href="/' + name + '"', 'href="' + prefix + name + '"')
        html = html.replace('href="' + name + '"', 'href="' + prefix + name + '"')
    html_path = folder / "dashboard.html"
    image_path = folder / "dashboard.png"
    atomic_bytes(html_path, html.encode())
    executable = browser_executable(config)
    from .dashboard_worker import render_png

    png, rendering = render_png(html_path, config)
    atomic_bytes(image_path, png)
    audit = dict(
        schema="mission-dashboard-image/1",
        image=str(image_path),
        image_sha256=sha256(image_path),
        html=str(html_path),
        html_sha256=sha256(html_path),
        sample_id=status["sample_id"],
        run_id=status["run_id"],
        episode_id=status["episode_id"],
        sim_time_s=status.get("sim_time_s"),
        completed_count=status["batch"]["completed_count"],
        cameras=list(images),
        browser_executable=executable,
        browser_sandbox=config.get("browser_sandbox", True),
        source="same_template_as_live_dashboard",
        created_wall_s=time.time(),
        renderer=rendering,
    )
    write_json(folder / "dashboard-image.json", audit)
    return audit
