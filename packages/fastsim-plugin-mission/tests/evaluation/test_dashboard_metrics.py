# ruff: noqa: RUF001
import hashlib
import json
import shutil
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from fastsim_plugin_mission.evaluation import dashboard, dashboard_capture
from fastsim_plugin_mission.evaluation.completion_policy import ANY_FLIP_SUCCESS, FRUIT_CURRENT_SUCCESS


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


@pytest.mark.parametrize("any_box", [True, False])
def test_browser_displays_flip_contribution_and_sum_policy(any_box):
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    action = dict(
        label="box_left · 翻转", kind="flip", status="failed", score=25, max_score=50,
        score_contribution=True, success=False,
        metrics=dict(angle_deg=91.3, stable_90_s=.8, stable_180_s=0, earned_score=25),
        rule=dict(angle_tolerance_deg=10, hold_s=.75),
    )
    payload = dict(status=dict(
        sample_id="flip", score_aggregation="sum", actions={"left": action}, final=True,
        total_score=25, atomic_task_count=2, validity="valid", coverage=dict(scored=2, eligible=2),
    ), images={}, source="authored source", spec="flip specification", artifact_prefix="./")
    if any_box:
        payload["status"]["success_policy"] = ANY_FLIP_SUCCESS
    data = json.dumps(payload, ensure_ascii=False)
    template = template.replace(
        "<script>", '<script id="snapshot-data" type="application/json">' + data + '</script><script>', 1,
    )
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
        page.set_content(template)
        page.wait_for_function("document.documentElement.dataset.dashboardReady==='true'")
        text = page.locator("#actions").inner_text()
        assert "25.00 / 50.00" in text and "91.30°" in text and "0.80 s" in text
        assert "2个箱体贡献之和" in page.locator("#scorepolicy").inner_text()
        rule = page.locator("#successpolicy").inner_text()
        assert ("任意一箱180°" in rule and "50分也可成功" in rule) if any_box else "历史规则" in rule
        assert "undefined" not in text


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


@pytest.mark.parametrize("count", [3, 4, 7])
def test_browser_displays_current_fruit_containment_metrics_and_revocable_scores(count):
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    action = dict(
        label="apple · 在盘中", kind="containment", status="completed", score=100/count, max_score=100/count,
        score_contribution=True, current_state_scoring=True, completion_locked=False, success=True,
        metrics=dict(inside=True, boundary_clearance_m=.024, support_gap_m=.002, stable_s=1),
        rule=dict(boundary_margin_m=.002, support_gap_min_m=-.005, support_gap_max_m=.010, hold_s=.75),
    )
    payload = dict(status=dict(
        sample_id="fruit", score_aggregation="sum", success_policy=FRUIT_CURRENT_SUCCESS,
        actions={"apple": action}, final=True, total_score=100/count, atomic_task_count=count, max_score=100,
        fruit_score_contract=dict(fruit_count=count, points_per_fruit=100/count),
        validity="valid", coverage=dict(scored=4, eligible=4),
    ), images={}, source="authored source", spec="fruit specification", artifact_prefix="./")
    template = template.replace("<script>", '<script id="snapshot-data" type="application/json">'
                                + json.dumps(payload, ensure_ascii=False) + '</script><script>', 1)
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
        page.set_content(template)
        page.wait_for_function("document.documentElement.dataset.dashboardReady==='true'")
        text = page.locator("#actions").inner_text()
        score = f"{100/count:.2f}" if count == 4 else f"{100/count:.1f}"
        assert score+" / "+score in text
        assert "24.00 mm / ≥2 mm" in text and "2.00 mm / [-5, 10] mm" in text
        assert "undefined" not in text
        assert f"源YAML中{count}个水果当前在盘贡献" in page.locator("#scorepolicy").inner_text()
        assert "出盘立即撤销" in page.locator("#successpolicy").inner_text()
        assert "不锁存曾经到达" in page.locator("#completionpolicy").inner_text()


def test_browser_distinguishes_root_distance_placement_and_confirmed_grasp():
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
        page.set_content(template)
        text = page.evaluate("a => metricText(a)", dict(
            kind="place", placement_policy="root_distance_only/2",
            metrics=dict(position=dict(value=.071, passed=True),
                         released=dict(passed=False), orientation=dict(value=3.14, passed=False)),
            rule=dict(position_tolerance_m=.1),
        ))
        assert "物体根位置三维距离 7.10 cm / 10.00 cm" in text
        assert "≤8cm 80分" in text
        assert all(word not in text for word in ["松爪", "稳定", "角度", "undefined"])
        text = page.evaluate("a => metricText(a)", dict(
            kind="grasp", success_basis="placement_confirmation", confirmed_by_place_id="box_place_1",
            metrics=dict(state="failed", relative_position_error_m=.4, relative_rotation_error_rad=2),
            rule=dict(position_tolerance_m=.05, rotation_tolerance_rad=.5235987755982988,
                      stability_duration_s=.75),
        ))
        assert "对应放置 box_place_1 成功确认，抓取计100分" in text
        assert "保留独立抓取诊断" in text
        assert "稳定性未通过" not in text and "400.000" not in text
