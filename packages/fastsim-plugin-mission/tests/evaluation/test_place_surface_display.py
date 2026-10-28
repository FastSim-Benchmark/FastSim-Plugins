# ruff: noqa: RUF001
"""Placement metrics keep SI conversions and unavailable geometry truthful."""

import json
import re
import shutil
import subprocess
from copy import deepcopy
from pathlib import Path

import pytest
from PIL import Image

from fastsim_plugin_mission.evaluation import atomic_video, dashboard, dashboard_capture, report


def action(available=True):
    return dict(
        id="place", label="cup · 放置", kind="place", placement_policy="root_distance_and_surface_gap/3",
        status="completed" if available else "unknown", success=True if available else None,
        score=80 if available else None,
        goal_derived=False, goal_provenance=dict(derived=False, method="explicit_source_object_target"),
        metrics=dict(
            position=dict(value=.071, passed=True),
            # Deliberately failed legacy diagnostics must not become new gates.
            released=dict(passed=False), orientation=dict(value=3.14, passed=False),
            surface_proximity=dict(
                gap_m=.00425 if available else None, threshold_m=.005,
                passed=True if available else None, validity="valid" if available else "unavailable",
                reason=None if available else "collision_geometry_service_unavailable",
                source="geometry_surface_proximity", contact_force_measured=False,
                support_entity_id="objects.table",
            ),
        ),
        rule=dict(position_tolerance_m=.1, surface_gap_tolerance_m=.005),
    )


def snapshot_template(item):
    payload = dict(
        status=dict(
            sample_id="surface-display", actions={"place": item}, final=True,
            total_score=item["score"], atomic_task_count=1,
            validity="valid" if item["success"] is not None else "unavailable",
            coverage=dict(scored=int(item["score"] is not None), eligible=1),
        ),
        images={}, source="authored source", spec="source-bound collision support", artifact_prefix="./",
    )
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    return template.replace(
        "<script>", '<script id="snapshot-data" type="application/json">'
        + json.dumps(payload, ensure_ascii=False, allow_nan=False) + '</script><script>', 1,
    )


def assert_clean(text):
    assert not re.search(r"undefined|\bnan\b|\binfinity\b", text, flags=re.IGNORECASE)


def direct_javascript_metric(item):
    """Execute the exact shipped formatter, separately from a rendered DOM."""
    playwright = pytest.importorskip("playwright")
    bundled_node = Path(playwright.__file__).with_name("driver") / "node"
    executable = shutil.which("node") or (str(bundled_node) if bundled_node.is_file() else None)
    if not executable:
        pytest.skip("JavaScript runtime is not installed")
    template = Path(dashboard.__file__).with_name("web").joinpath("dashboard.html").read_text()
    helpers = re.search(r",num=([^;\n]+);", template)
    formatter = re.search(r"(function placeMetric\(a\)\{.*?)(?=\nfunction )", template, flags=re.DOTALL)
    assert helpers is not None and formatter is not None
    program = ("const num=" + helpers[1] + ";\n" + formatter[1]
               + "\nprocess.stdout.write(placeMetric(JSON.parse(require('fs').readFileSync(0,'utf8'))));")
    completed = subprocess.run(
        [executable, "-e", program], input=json.dumps(item, allow_nan=False),
        capture_output=True, text=True, check=True, timeout=10,
    )
    return completed.stdout


@pytest.mark.parametrize("available", [True, False])
def test_shipped_javascript_formatter_converts_si_units_without_legacy_gates(available):
    text = direct_javascript_metric(action(available))
    assert "7.10 cm / 10.00 cm" in text
    assert ("4.250 mm / 5.000 mm" if available else "— mm / 5.000 mm") in text
    assert "几何贴近" in text and "承接对象 objects.table" in text
    assert "已贴近指定承接面" in text if available else "承接面证据不足，暂不可判定" in text
    assert not any(legacy in text for legacy in ("松爪", "朝向", "姿态", "角度", "稳定"))
    assert_clean(text)


@pytest.mark.parametrize("metrics", [
    {},
    dict(position=dict(value=None), surface_proximity=dict(validity="unavailable", gap_m=None)),
])
def test_shipped_javascript_formatter_keeps_missing_geometry_unknown(metrics):
    item = action(False)
    item["metrics"] = deepcopy(metrics)
    text = direct_javascript_metric(item)
    assert "目标表面间隙 — mm / 5.000 mm" in text
    assert "承接面证据不足，暂不可判定" in text and "0.000 mm" not in text
    assert_clean(text)


@pytest.fixture
def browser_page():
    pytest.importorskip("playwright.sync_api")
    executable = shutil.which("google-chrome") or shutil.which("chromium")
    if not executable:
        pytest.skip("Optional dashboard browser is not installed")
    with dashboard_capture.renderer(dict(browser_executable=executable, browser_sandbox=False)) as page:
        yield page


@pytest.mark.parametrize("available", [True, False])
def test_page_converts_metres_and_keeps_unknown_surface_unknown(browser_page, available):
    browser_page.set_content(snapshot_template(action(available)))
    browser_page.wait_for_function("document.documentElement.dataset.dashboardReady==='true'")
    text = browser_page.locator("#actions").inner_text()
    assert "7.10 cm / 10.00 cm" in text
    assert ("4.250 mm / 5.000 mm" if available else "— mm / 5.000 mm") in text
    assert "几何贴近" in text and "承接对象 objects.table" in text
    assert "已贴近指定承接面" in text if available else "承接面证据不足，暂不可判定" in text
    if not available:
        assert "证据不足" in text and "成功" not in text
    assert not any(legacy in text for legacy in ("松爪", "朝向", "姿态", "角度", "稳定"))
    assert_clean(text)


@pytest.mark.parametrize("metrics", [
    {},
    dict(position=dict(value=None), surface_proximity=dict(validity="unavailable", gap_m=None)),
])
def test_page_missing_geometry_never_fabricates_zero_gap(browser_page, metrics):
    item = action(False)
    item["metrics"] = deepcopy(metrics)
    browser_page.set_content(snapshot_template(item))
    browser_page.wait_for_function("document.documentElement.dataset.dashboardReady==='true'")
    text = browser_page.locator("#actions").inner_text()
    assert "目标表面间隙 — mm / 5.000 mm" in text
    assert "承接面证据不足，暂不可判定" in text
    assert "0.000 mm" not in text and "undefined" not in text
    assert_clean(text)


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"), reason="video encoder unavailable")
@pytest.mark.parametrize("available", [True, False])
def test_encoded_video_hud_uses_geometric_gap_without_release_or_pose_gate(tmp_path, monkeypatch, available):
    run, scoring = tmp_path / "run", tmp_path / "scoring"
    run.mkdir()
    scoring.mkdir()
    item = action(available)
    final = dict(actions={"place": item}, total_score=item["score"], success=item["success"],
                 scoring_contract="source-bound collision surface proximity, not contact force")
    (run / "run-result.json").write_text(json.dumps(dict(sample_id="surface-display", sim_duration_s=4/60)))
    (scoring / "scoring-final.json").write_text(json.dumps(final))
    (scoring / "scoring-timeline.jsonl").write_text(json.dumps(dict(final, sim_time_s=0))+"\n")
    captures = []
    for tick in (0, 2, 4):
        image = run / f"head-{tick}.png"
        Image.new("RGB", (64, 48), "#336699").save(image)
        captures.append(dict(camera="head", tick=tick, path=str(image)))
    (run / "rgb-timestamps.jsonl").write_text("".join(json.dumps(row)+"\n" for row in captures))
    captions = []
    draw_factory = atomic_video.ImageDraw.Draw

    class CaptureDraw:
        def __init__(self, *args, **kwargs):
            self.draw = draw_factory(*args, **kwargs)

        def text(self, xy, text, **kwargs):
            captions.append(text)
            return self.draw.text(xy, text, **kwargs)

    monkeypatch.setattr(atomic_video.ImageDraw, "Draw", CaptureDraw)
    destination = tmp_path / "surface-display.mp4"
    audit = atomic_video.export(run, scoring, destination, cameras=["head"])
    assert audit["frames"] == 2 and audit["decoded_without_errors"]
    assert destination.stat().st_size > 0
    expected = ("位置 7.10 cm；表面间隙 4.250 mm / 5 mm（几何）" if available
                else "位置 7.10 cm；表面间隙 未知 / 5 mm（几何）")
    assert expected in captions
    assert not any("松爪" in text or "姿态" in text or "角度" in text for text in captions)
    for text in captions:
        assert_clean(text)


@pytest.mark.parametrize("available", [True, False])
def test_exported_report_contains_actual_metric_values_and_unknown_reason(tmp_path, monkeypatch, available):
    item = action(available)
    summary = dict(
        completed_count=1, planned_count=1, mean_score=item["score"],
        success_rate=1.0 if available else None, success_count=int(available), failure_count=0,
        invalid_count=int(not available),
        atomic_tasks={"place": dict(
            label=item["label"], kind="place", mean_score=item["score"], max_score=100,
            success_rate=1.0 if available else None, success_count=int(available),
            valid_completed_count=int(available), unknown_count=int(not available), pending_count=0,
        )},
        episodes=[dict(
            episode_id=1, sample_id="surface-display", atomic_task_count=1,
            actions={"place": item}, total_score=item["score"], success=item["success"],
        )],
    )
    manifest = dict(specs={"surface-display": dict(atoms=[item])})
    monkeypatch.setattr(report, "export_image", lambda *args: None)
    report.export_report(tmp_path, summary, manifest)
    text = (tmp_path / "report.md").read_text()
    assert "几何贴近判断，不是物理接触力测量" in text
    assert "不额外要求姿态、松爪或稳定时长" in text
    assert re.search(r"7\.10\s*cm", text), "Report omits the actual position error"
    if available:
        assert re.search(r"4\.250?\s*mm", text), "Report omits the actual geometry gap"
    else:
        assert "collision_geometry_service_unavailable" in text
        assert "未知" in text
    assert re.search(r"5(?:\.0+)?\s*mm", text), "5 mm threshold must not be printed as 0.005 mm"
    assert_clean(text)
