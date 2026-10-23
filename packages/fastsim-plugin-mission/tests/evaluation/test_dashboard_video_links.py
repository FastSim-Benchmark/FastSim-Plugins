import json
import shutil
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from fastsim_plugin_mission.evaluation import dashboard, dashboard_capture
from fastsim_plugin_mission.evaluation.artifacts import write_json


def _batch(tmp_path):
    rows = [dict(episode_id=index, validity=validity, actions={}, atomic_task_count=1,
                 total_score=0 if validity == "valid" else None, success=False if validity == "valid" else None)
            for index, validity in ((1, "valid"), (2, "invalid"))]
    summary = dict(completed_count=2, planned_count=2, valid_completed_count=1, invalid_count=1,
                   execution_complete=True, final=False, episodes=rows)
    write_json(tmp_path / "summary.json", summary)
    return summary


def _browser():
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    return dict(browser_executable=executable, browser_sandbox=False)


def test_video_availability_uses_actual_nonempty_exports(tmp_path):
    _batch(tmp_path)
    assert dashboard.read_status(tmp_path)["video_exports"] == dict(batch=False, episodes={"1": False, "2": False})
    first, second = tmp_path / "episode-001/evaluation.mp4", tmp_path / "episode-002/evaluation.mp4"
    first.parent.mkdir()
    second.parent.mkdir()
    first.write_bytes(b"exported")
    second.write_bytes(b"")
    (tmp_path / "all-episodes.mp4").write_bytes(b"combined")
    assert dashboard.read_status(tmp_path)["video_exports"] == dict(batch=True, episodes={"1": True, "2": False})
    assert json.loads((tmp_path / "summary.json").read_text())["episodes"][1]["total_score"] is None


def test_offline_snapshot_keeps_truthful_future_valid_link_but_no_unknown_video_link(tmp_path):
    summary = _batch(tmp_path)
    payload = dict(status=dict(batch=summary, video_exports=dict(batch=False, episodes={"1": False, "2": False}),
                               final=True, validity="invalid", actions={}, cameras={}, sample_id="unknown"),
                   images={}, source="source", spec="spec", artifact_prefix="../")
    template = dashboard.template_bytes().decode().replace(
        "<script>", '<script id="snapshot-data" type="application/json">'
        + json.dumps(payload) + "</script><script>", 1)
    html = tmp_path / "episode-001/dashboard.html"
    html.parent.mkdir()
    html.write_text(template)
    with dashboard_capture.renderer(_browser()) as page:
        page.goto(html.as_uri())
        page.wait_for_function("document.documentElement.dataset.dashboardReady==='true'")
        rows = page.locator("#episodes tr")
        link = rows.nth(0).get_by_role("link", name="视频（导出后可用）", exact=True)
        assert link.get_attribute("href") == "../episode-001/evaluation.mp4"
        assert "视频未导出（诊断）" in rows.nth(1).inner_text()
        assert rows.nth(1).get_by_role("link", name="视频", exact=True).count() == 0
        assert page.locator("#batchvideo").inner_text() == "批次视频未导出"
        assert page.locator("#batchvideo a").count() == 0
        # No re-export or script polling is needed for the retained relative
        # link to resolve to the valid video's later output file.
        video = html.parent / "evaluation.mp4"
        video.write_bytes(b"later export")
        assert Path(page.evaluate("href => new URL(href, location.href).pathname", link.get_attribute("href"))) == video


def test_live_video_links_refresh_after_exports_appear(tmp_path):
    _batch(tmp_path)
    server = ThreadingHTTPServer(("127.0.0.1", 0), dashboard.handler(tmp_path))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        with dashboard_capture.renderer(_browser()) as page:
            page.unroute("http://**")
            page.goto("http://127.0.0.1:" + str(server.server_port))
            page.wait_for_function("document.querySelector('#episodes').textContent.includes('视频未导出（诊断）')")
            assert page.locator("#episodes").get_by_role("link", name="视频", exact=True).count() == 0
            first = tmp_path / "episode-001/evaluation.mp4"
            first.parent.mkdir()
            first.write_bytes(b"exported")
            (tmp_path / "all-episodes.mp4").write_bytes(b"combined")
            page.wait_for_function("document.querySelector('#batchvideo a')!==null")
            assert page.locator("#episodes").get_by_role("link", name="视频", exact=True).count() == 1
            assert "视频未导出（诊断）" in page.locator("#episodes tr").nth(1).inner_text()
            assert page.locator("#batchvideo a").get_attribute("href") == "/all-episodes.mp4"
    finally:
        server.shutdown()
        server.server_close()
        worker.join(2)
