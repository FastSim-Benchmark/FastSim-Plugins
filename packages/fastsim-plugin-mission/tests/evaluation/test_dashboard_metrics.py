import hashlib
import json
import shutil
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from fastsim_plugin_mission.evaluation import dashboard, dashboard_capture


def test_template_version_exposes_server_updates_without_caching_stale_metrics(tmp_path, monkeypatch):
    content = [b'<html><meta charset="utf-8"><body>one</body></html>']
    monkeypatch.setattr(dashboard, "template_bytes", lambda: content[0])
    server = ThreadingHTTPServer(("127.0.0.1", 0), dashboard.handler(tmp_path))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    url = "http://127.0.0.1:" + str(server.server_port)
    try:
        for value in (b"one", b"two"):
            content[0] = b'<html><meta charset="utf-8"><body>' + value + b"</body></html>"
            expected = hashlib.sha256(content[0]).hexdigest()
            with opener.open(url) as reply:
                html = reply.read().decode()
                assert 'content="' + expected + '"' in html
                assert reply.headers["Cache-Control"] == "no-store"
            with opener.open(url + "/status") as reply:
                assert json.load(reply)["dashboard_template_version"] == expected
    finally:
        server.shutdown()
        server.server_close()
        worker.join(2)


def test_browser_formats_real_navigation_and_primitive_metrics_without_undefined():
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
        page.set_content(template)
        text = page.evaluate(
            "a => metricText(a)",
            dict(
                kind="navigation",
                metrics=dict(distance_m=0.0833547618, yaw_error_rad=0.008466331, stable_s=0.1),
                rule=dict(position_tolerance_m=0.15, yaw_tolerance_rad=0.2, hold_s=0.1),
            ),
        )
        assert "8.34 cm / 15.00 cm" in text and "0.49° / 11.46°" in text
        assert "0.10 s / 0.10 s" in text and "undefined" not in text
        text = page.evaluate(
            "a => metricText(a)",
            dict(
                kind="custom",
                metrics=dict(
                    flag=True,
                    state="at_goal",
                    goal=[1, 2, 3],
                    missing=None,
                    error=dict(value=0.2, unit="m", passed=False),
                ),
            ),
        )
        assert "undefined" not in text and "0.20 m 未通过" in text and "at_goal" in text
        assert "[1.00, 2.00, 3.00]" in text


def test_live_page_renders_navigation_decision_metrics_and_refreshes_template(tmp_path, monkeypatch):
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    content = [dashboard.template_bytes()]
    monkeypatch.setattr(dashboard, "template_bytes", lambda: content[0])
    (tmp_path / "episode-001").mkdir()
    report = dict(
        sample_id="sample",
        sim_time_s=35.53,
        actions={
            "nav": dict(
                label="导航1",
                kind="navigation",
                status="completed",
                score=100,
                success=True,
                completion_locked=True,
                completed_at_sim_time_s=35.53,
                metrics=dict(distance_m=0.0833547618, yaw_error_rad=0.008466331, stable_s=0.1),
                rule=dict(position_tolerance_m=0.15, yaw_tolerance_rad=0.2, hold_s=0.1),
            )
        },
    )
    (tmp_path / "episode-001/scoring-live.json").write_text(json.dumps(report))
    server = ThreadingHTTPServer(("127.0.0.1", 0), dashboard.handler(tmp_path))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
            # The offline screenshot renderer blocks HTTP; this test exercises
            # the local live server instead, without changing product defaults.
            page.unroute("http://**")
            page.goto("http://127.0.0.1:" + str(server.server_port))
            page.wait_for_function("document.querySelector('#actions').textContent.includes('8.34 cm')")
            text = page.locator("#actions").inner_text()
            assert "8.34 cm / 15.00 cm" in text and "0.49° / 11.46°" in text
            assert "0.10 s / 0.10 s" in text
            assert all(key not in text for key in ("undefined", "goal_xy_yaw", "base_source", "passed:"))
            # A page already open during a code update must load the new template.
            content[0] = content[0].replace(b"<h1>", b"<h1>template-updated ", 1)
            page.wait_for_function("document.querySelector('h1').textContent.includes('template-updated')")
            assert "8.34 cm / 15.00 cm" in page.locator("#actions").inner_text()
    finally:
        server.shutdown()
        server.server_close()
        worker.join(2)
