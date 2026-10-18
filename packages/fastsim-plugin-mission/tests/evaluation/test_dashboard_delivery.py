import base64
import json
import os
from contextlib import contextmanager

import pytest

from fastsim_plugin_mission.evaluation import dashboard_capture, dashboard_service
from fastsim_plugin_mission.evaluation.artifacts import read_json, write_json
from fastsim_plugin_mission.evaluation.dashboard import DASHBOARD_SERVICE, read_status


def test_dashboard_is_enabled_by_default_and_validates_overrides():
    value = dashboard_service.settings()
    assert value["enabled"] and value["export_image"] and value["port"] == 8766
    assert value["browser_sandbox"] is True
    assert dashboard_service.settings({"enabled": False})["enabled"] is False
    with pytest.raises(ValueError, match="port"):
        dashboard_service.settings({"port": True})
    with pytest.raises(ValueError, match="Unknown"):
        dashboard_service.settings({"host": "0.0.0.0"})


@pytest.mark.parametrize("active", [False, True])
def test_persistent_dashboard_handoff_keeps_active_evaluations_safe(tmp_path, monkeypatch, active):
    monkeypatch.setattr(dashboard_service.tempfile, "gettempdir", lambda: str(tmp_path))
    runtime = tmp_path / f"fastsim-mission-dashboard-{os.getuid()}"
    runtime.mkdir()
    state = runtime / "port-8766.json"
    previous, current = tmp_path / "previous", tmp_path / "current"
    current.mkdir()
    write_json(previous / "runner-status.json", dict(status="running" if active else "complete"))
    write_json(state, dict(batch_directory=str(previous)))
    health = dict(service=DASHBOARD_SERVICE, pid=123, batch_directory=str(previous), state_file=str(state))
    monkeypatch.setattr(dashboard_service, "_health", lambda url: health)
    if active:
        with pytest.raises(RuntimeError, match="active evaluation"):
            dashboard_service.ensure_dashboard(current, dashboard_service.settings())
        assert read_json(state)["batch_directory"] == str(previous)
    else:
        receipt = dashboard_service.ensure_dashboard(current, dashboard_service.settings())
        assert receipt["pid"] == 123 and receipt["url"] == "http://127.0.0.1:8766/"
        assert read_json(state)["batch_directory"] == str(current)


def test_result_image_freezes_the_same_template_run_and_local_rgb(tmp_path, monkeypatch):
    from PIL import Image

    episode = tmp_path / "episode-001"
    write_json(tmp_path / "manifest.json", dict(cameras={"front": "sensors.front.rgb"}))
    write_json(tmp_path / "summary.json", dict(completed_count=2, planned_count=2))
    write_json(episode / "batch-summary-after-episode.json", dict(completed_count=1, planned_count=2))
    write_json(
        tmp_path / "runner-status.json",
        dict(
            status="complete",
            episode_id=1,
            sample_id="sample",
            scoring_directory=str(episode),
            run_directory=str(episode),
        ),
    )
    write_json(episode / "scoring-live.json", dict(final=True, run_id="new-run", sample_id="sample", sim_time_s=23))
    write_json(episode / "admission/episode.json", dict(episode_id=1, id="sample"))
    (episode / "admission/source.yaml").write_text('label: "</script><script>bad()</script>"')
    (episode / "admission/evaluation-spec.yaml").write_text("atoms: []")
    frames = episode / "rgb/front"
    frames.mkdir(parents=True)
    Image.new("RGB", (4, 4), "red").save(frames / "00000000.jpg")
    latest = frames / "00000002.jpg"
    Image.new("RGB", (4, 4), "blue").save(latest)

    class Page:
        def goto(self, uri, **kwargs):
            assert uri.endswith("dashboard.html")

        def wait_for_function(self, condition, **kwargs):
            assert "dashboardReady" in condition

        def screenshot(self, **kwargs):
            assert kwargs["full_page"] is True
            return b"\x89PNG\r\n\x1a\nimage"

    @contextmanager
    def renderer(config):
        yield Page()

    monkeypatch.setattr(dashboard_capture, "renderer", renderer)
    monkeypatch.setattr(dashboard_capture, "browser_executable", lambda config: "chromium")
    audit = dashboard_capture.export_dashboard(tmp_path, episode, config={})
    html = (episode / "dashboard.html").read_text()
    payload = json.loads(html.split('id="snapshot-data" type="application/json">')[1].split("</script>")[0])
    assert payload["status"]["run_id"] == "new-run"
    assert payload["images"]["front"] == "data:image/jpeg;base64," + base64.b64encode(latest.read_bytes()).decode()
    assert payload["source"].startswith('label: "</script>')
    assert "<script>bad()" not in html
    assert 'href="../dashboard.png"' in html
    assert audit["source"] == "same_template_as_live_dashboard"
    assert audit["run_id"] == "new-run" and audit["completed_count"] == 1
    assert read_status(tmp_path)["batch_directory"] == str(tmp_path)


def test_dashboard_rejects_episode_directories_outside_batch(tmp_path):
    write_json(tmp_path / "runner-status.json", dict(scoring_directory=str(tmp_path.parent)))
    with pytest.raises(ValueError, match="escapes batch"):
        read_status(tmp_path)
