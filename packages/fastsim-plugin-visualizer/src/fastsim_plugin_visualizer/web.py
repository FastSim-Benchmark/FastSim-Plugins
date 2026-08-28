"""Optional realtime web transport for Visualizer snapshots."""

from __future__ import annotations

import asyncio
import json
import urllib.error
import urllib.request
import uuid
from collections.abc import Callable, Mapping
from dataclasses import fields, is_dataclass
from enum import Enum
from pathlib import Path
from typing import Any

from .config import WebConfig
from .model import VisualizerSnapshot


class VisualizerWebServer:
    def __init__(
        self,
        *,
        snapshot: Callable[[], VisualizerSnapshot],
        visualization: Any,
        camera_frame: Callable[[str], tuple[int, bytes] | None] | None = None,
        config: WebConfig,
    ) -> None:
        try:
            import uvicorn
            from fastapi import FastAPI, WebSocket, WebSocketDisconnect
            from fastapi.responses import Response
            from fastapi.staticfiles import StaticFiles
        except ImportError:
            raise RuntimeError(
                "Visualizer Web is enabled but its dependencies are not installed; "
                "install 'fastsim-plugin-visualizer[web]'"
            ) from None
        globals()["WebSocket"] = WebSocket
        self._snapshot = snapshot
        self._visualization = visualization
        self._camera_frame = camera_frame
        self._config = config
        self._uvicorn = uvicorn
        self._server: Any | None = None
        self._hidden_layers: dict[str, tuple[object, ...]] = {}
        app = FastAPI(title="FastSim Visualizer", docs_url=None, redoc_url=None)

        @app.get("/api/v1/status")
        async def status() -> object:
            return _json_value(self._snapshot().status)

        @app.get("/api/v1/snapshot")
        async def snapshot_route() -> object:
            return self._snapshot_document()

        @app.post("/api/v1/operator/{action}")
        async def operator(action: str, count: int = 1) -> object:
            if action not in {"pause", "resume", "step", "reset"}:
                return Response(
                    content=json.dumps({"error": "unsupported_operator_action"}),
                    status_code=404,
                    media_type="application/json",
                )
            if not 1 <= count <= 1_000:
                return Response(
                    content=json.dumps({"error": "step_count_out_of_range"}),
                    status_code=422,
                    media_type="application/json",
                )
            if self._config.operator_url is None:
                return Response(
                    content=json.dumps(
                        {
                            "error": "operator_unavailable",
                            "message": "configure web.operator_url to a FastSim Server control plane",
                        }
                    ),
                    status_code=503,
                    media_type="application/json",
                )
            status, payload = await asyncio.to_thread(
                _operator_request,
                self._config.operator_url,
                action,
                count,
            )
            return Response(content=payload, status_code=status, media_type="application/json")

        @app.delete("/api/v1/layers/{layer}")
        async def clear_layer(layer: str) -> object:
            self._hidden_layers.pop(layer, None)
            return _json_value(self._visualization.clear(layer=layer))

        @app.put("/api/v1/layers/{layer}/visibility")
        async def layer_visibility(layer: str, visible: bool) -> object:
            if visible:
                primitives = self._hidden_layers.pop(layer, ())
                if primitives:
                    self._visualization.publish(primitives, event_id="visualizer.layer.show")
                return {"layer": layer, "visible": True, "primitive_count": len(primitives)}
            snapshot = self._visualization.snapshot()
            primitives = tuple(item for item in snapshot.active_primitives if item.layer == layer)
            self._hidden_layers[layer] = primitives
            self._visualization.clear(layer=layer)
            return {"layer": layer, "visible": False, "primitive_count": len(primitives)}

        @app.get("/api/v1/cameras/{name}/frame.jpg")
        async def camera_jpeg(name: str) -> object:
            frame = None if self._camera_frame is None else self._camera_frame(name)
            if frame is None:
                return Response(status_code=404)
            sequence, payload = frame
            return Response(
                content=payload,
                media_type="image/jpeg",
                headers={
                    "Cache-Control": "public,max-age=31536000,immutable",
                    "X-FastSim-Camera-Sequence": str(sequence),
                },
            )

        @app.websocket("/api/v1/realtime")
        async def realtime(socket: WebSocket) -> None:
            await socket.accept()
            interval = 1.0 / self._config.update_hz
            try:
                while True:
                    payload = json.dumps(self._snapshot_document(), separators=(",", ":"))
                    await socket.send_text(payload)
                    await asyncio.sleep(interval)
            except (WebSocketDisconnect, RuntimeError):
                return

        static_root = Path(__file__).with_name("static")
        app.mount("/", StaticFiles(directory=static_root, html=True), name="workstation")
        self.app = app

    def _snapshot_document(self) -> dict[str, object]:
        value = _json_value(self._snapshot())
        assert isinstance(value, dict)
        value["ui"] = {
            "hidden_layers": {
                name: len(primitives) for name, primitives in sorted(self._hidden_layers.items())
            },
            "operator_available": self._config.operator_url is not None,
        }
        return value

    def is_layer_visible(self, layer: str) -> bool:
        """Return whether a producer-owned live layer should currently republish."""

        return layer not in self._hidden_layers

    async def serve(self) -> None:
        config = self._uvicorn.Config(
            self.app,
            host=self._config.host,
            port=self._config.port,
            log_level="warning",
            access_log=False,
        )
        server = self._uvicorn.Server(config)
        self._server = server
        await server.serve()

    def request_stop(self) -> None:
        if self._server is not None:
            self._server.should_exit = True


def _json_value(value: object) -> object:
    if value is None or type(value) in (bool, int, float, str):
        return value
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value) and not isinstance(value, type):
        return {item.name: _json_value(getattr(value, item.name)) for item in fields(value)}
    if isinstance(value, Mapping):
        return {str(key): _json_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_value(item) for item in value]
    return str(value)


def _operator_request(base_url: str, action: str, count: int) -> tuple[int, bytes]:
    body = json.dumps({"count": count} if action == "step" else {}).encode("utf-8")
    request = urllib.request.Request(
        f"{base_url}/api/v1/run/{action}",
        data=body,
        method="POST",
        headers={
            "Content-Type": "application/json",
            "Idempotency-Key": f"visualizer-{action}-{uuid.uuid4().hex}",
        },
    )
    try:
        with urllib.request.urlopen(request, timeout=10.0) as response:
            return response.status, response.read(1_048_576)
    except urllib.error.HTTPError as error:
        return error.code, error.read(1_048_576)
    except (OSError, urllib.error.URLError) as error:
        return 502, json.dumps(
            {"error": "operator_connection_failed", "message": str(error)[:512]}
        ).encode("utf-8")


__all__ = ("VisualizerWebServer",)
