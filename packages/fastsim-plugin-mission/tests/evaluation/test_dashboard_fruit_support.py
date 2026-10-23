"""The page shows the deciding support path and a stopped batch honestly."""
import json
import shutil
import threading
from http.server import ThreadingHTTPServer

import pytest

from fastsim_plugin_mission.evaluation import dashboard, dashboard_capture


@pytest.fixture(scope="module")
def page():
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as value:
        yield value


def test_page_explains_stack_path_and_the_current_direct_support_retention_bounds(page):
    page.set_content(dashboard.template_bytes().decode())
    text = page.evaluate("a=>metricText(a)", dict(kind="containment", metrics=dict(
        inside=True, support_mode="stacked_fruit", support_path=["objects.plate", "objects.banana", "objects.pear"],
        support_gap_m=.0201, boundary_clearance_m=.0436, stable_s=5,
        support_contact=dict(gap_m=.0001)), rule=dict(boundary_margin_m=.002,
        interfruit_gap_min_m=-.010, interfruit_gap_max_m=.003, hold_s=.75)))
    assert "plate→banana→pear" in text and "果间间隙 0.10 mm / [-10, 3] mm" in text
    assert "20.10 mm / [-5, 10]" not in text and "undefined" not in text
    text = page.evaluate("a=>metricText(a)", dict(kind="containment", metrics=dict(
        inside=True, support_mode="direct_plate", support_gap_m=-.0078, boundary_clearance_m=.0081,
        active_support_gap_min_m=-.010, active_support_gap_max_m=.012,
        support_hysteresis_active=True, stable_s=10), rule=dict(boundary_margin_m=.002,
        support_gap_min_m=-.005, support_gap_max_m=.010, hold_s=.75)))
    assert "-7.80 mm / [-10, 12] mm" in text and "保持容差" in text

def test_live_stopped_batch_takes_priority_over_old_running_episode(tmp_path, page):
    episode = tmp_path / "episode-001"
    episode.mkdir()
    (episode / "scoring-live.json").write_text(json.dumps(dict(sim_time_s=63.6, runtime_status="observing", actions={})))
    (episode / "run-live.json").write_text(json.dumps(dict(status="running")))
    (tmp_path / "runner-status.json").write_text(json.dumps(dict(status="stopped_by_user", episode_id=1)))
    server = ThreadingHTTPServer(("127.0.0.1", 0), dashboard.handler(tmp_path))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        page.unroute("http://**")
        page.goto("http://127.0.0.1:"+str(server.server_port))
        page.wait_for_function("document.querySelector('#notice').textContent.includes('已按要求停止')", timeout=5000)
        assert "不会自动开始下一条" in page.locator("#notice").inner_text()
        assert "已停止" in page.locator("#runtime").inner_text()
        assert "已停止" in page.locator("#sample").inner_text()
        assert "模型推理与评分中" not in page.locator("#sample").inner_text()
    finally:
        server.shutdown()
        server.server_close()
        thread.join(2)
