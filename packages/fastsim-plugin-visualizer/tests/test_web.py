from __future__ import annotations

from types import SimpleNamespace

from fastapi.testclient import TestClient

from fastsim_plugin_visualizer import web as web_module
from fastsim_plugin_visualizer.config import WebConfig
from fastsim_plugin_visualizer.model import (
    VisualizerLifecycle,
    VisualizerSnapshot,
    VisualizerStatus,
)
from fastsim_plugin_visualizer.web import VisualizerWebServer


class VisualizationService:
    def __init__(self) -> None:
        self.primitives: tuple[object, ...] = (SimpleNamespace(layer="planning_geometry"),)

    def clear(self, **kwargs: object) -> dict[str, object]:
        count = len(self.primitives)
        self.primitives = ()
        return {"cleared_count": count, **kwargs}

    def publish(self, primitives: object, **_: object) -> dict[str, object]:
        self.primitives = tuple(primitives)  # type: ignore[arg-type]
        return {"accepted_count": len(self.primitives)}

    def snapshot(self) -> object:
        return SimpleNamespace(active_primitives=self.primitives)


def _snapshot() -> VisualizerSnapshot:
    status = VisualizerStatus(
        lifecycle=VisualizerLifecycle.STARTED,
        enabled=True,
        native_overlay=True,
        planning_geometry=True,
        active_primitives=3,
        metric_samples=5,
        events=2,
        geometry_items=8,
        dropped_geometry_items=0,
        last_error=None,
    )
    return VisualizerSnapshot(
        1,
        100,
        status,
        {"tick": 12, "entities": []},
        None,
        {"application_state": "running"},
        {"overview": {"sequence": 7, "width": 640, "height": 480, "tick": 12}},
    )


def test_web_workstation_serves_static_snapshot_realtime_and_layer_clear() -> None:
    visualization = VisualizationService()
    server = VisualizerWebServer(
        snapshot=_snapshot,
        visualization=visualization,
        camera_frame=lambda name: (7, b"jpeg") if name == "overview" else None,
        config=WebConfig(enabled=True, update_hz=60.0),
    )

    with TestClient(server.app) as client:
        index = client.get("/")
        assert index.status_code == 200
        assert "FastSim <span>Visualizer</span>" in index.text
        script = client.get("/app.js")
        assert script.status_code == 200
        assert "lifecycleEnvelope.value || lifecycleEnvelope" in script.text

        snapshot = client.get("/api/v1/snapshot")
        assert snapshot.status_code == 200
        assert snapshot.json()["status"]["active_primitives"] == 3
        assert snapshot.json()["cameras"]["overview"]["sequence"] == 7

        camera = client.get("/api/v1/cameras/overview/frame.jpg?sequence=7")
        assert camera.status_code == 200
        assert camera.headers["content-type"] == "image/jpeg"
        assert camera.content == b"jpeg"
        assert client.get("/api/v1/cameras/missing/frame.jpg").status_code == 404

        hidden = client.put("/api/v1/layers/planning_geometry/visibility", params={"visible": "false"})
        assert hidden.status_code == 200
        assert hidden.json() == {"layer": "planning_geometry", "visible": False, "primitive_count": 1}
        assert server.is_layer_visible("planning_geometry") is False
        shown = client.put("/api/v1/layers/planning_geometry/visibility", params={"visible": "true"})
        assert shown.status_code == 200
        assert server.is_layer_visible("planning_geometry") is True
        assert len(visualization.primitives) == 1

        cleared = client.delete("/api/v1/layers/planning_geometry")
        assert cleared.status_code == 200
        assert cleared.json()["cleared_count"] == 1

        with client.websocket_connect("/api/v1/realtime") as socket:
            assert socket.receive_json()["scene"]["tick"] == 12


def test_operator_proxy_is_explicit_and_bounded(monkeypatch) -> None:
    visualization = VisualizationService()
    unavailable = VisualizerWebServer(
        snapshot=_snapshot,
        visualization=visualization,
        config=WebConfig(enabled=True),
    )
    with TestClient(unavailable.app) as client:
        assert client.post("/api/v1/operator/pause").status_code == 503
        assert client.post("/api/v1/operator/unknown").status_code == 404

    calls: list[tuple[str, str, int]] = []
    monkeypatch.setattr(
        web_module,
        "_operator_request",
        lambda url, action, count: (calls.append((url, action, count)) or (202, b'{"state":"accepted"}')),
    )
    available = VisualizerWebServer(
        snapshot=_snapshot,
        visualization=visualization,
        config=WebConfig(enabled=True, operator_url="http://127.0.0.1:8010"),
    )
    with TestClient(available.app) as client:
        response = client.post("/api/v1/operator/step", params={"count": 4})
        assert response.status_code == 202
        assert response.json() == {"state": "accepted"}
        assert client.post("/api/v1/operator/step", params={"count": 1001}).status_code == 422
        assert client.get("/api/v1/snapshot").json()["ui"]["operator_available"] is True
    assert calls == [("http://127.0.0.1:8010", "step", 4)]
