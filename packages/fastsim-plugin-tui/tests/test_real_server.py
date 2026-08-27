from __future__ import annotations

import asyncio
import socket
from typing import Any

import pytest
from pydantic import SecretStr

from fastsim_plugin_tui.client import FastSimHttpClient
from fastsim_plugin_tui.config import ClientConfig
from fastsim_plugin_tui.models import JointPathInput
from fastsim_plugin_tui.telemetry import TelemetryService

fastsim_server = pytest.importorskip("fastsim_plugin_server")
uvicorn = pytest.importorskip("uvicorn")
try:
    from test_server import FakeApplication
except ImportError:
    pytest.skip("FastSim Server source-test support is not on PYTHONPATH", allow_module_level=True)

_TOKEN = "fastsim-tui-real-server-token-0000000000000000"


async def _wait_until(predicate: Any, *, timeout: float = 3.0) -> None:
    async with asyncio.timeout(timeout):
        while not predicate():
            await asyncio.sleep(0.01)


async def test_real_server_076_http_websocket_auth_channels_control_and_shutdown() -> None:
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(("127.0.0.1", 0))
    listener.listen(128)
    listener.setblocking(False)
    port = int(listener.getsockname()[1])
    origin = f"http://127.0.0.1:{port}"
    application = FakeApplication()
    settings = fastsim_server.ServerSettings(
        host="127.0.0.1",
        port=port,
        browser_origins=(origin,),
        bearer_token=_TOKEN,
        realtime_heartbeat_interval_s=1.0,
        realtime_heartbeat_ack_timeout_s=0.5,
        realtime_heartbeat_miss_limit=1,
    )
    api = fastsim_server.create_http_app(application, settings=settings)
    server = uvicorn.Server(
        uvicorn.Config(api, host="127.0.0.1", port=port, log_level="error", access_log=False, lifespan="on")
    )
    server_task = asyncio.create_task(server.serve(sockets=[listener]), name="tui-test-real-server")
    service: TelemetryService | None = None
    try:
        await _wait_until(lambda: server.started)
        config = ClientConfig(
            base_url=origin,
            token=SecretStr(_TOKEN),
            realtime_origin=origin,
            reconnect_initial_s=0.05,
            reconnect_max_s=0.1,
        )
        service = TelemetryService(FastSimHttpClient(config))
        await service.start()
        await _wait_until(lambda: service.latest.slot_generation == 1)
        assert service.latest.connection_state == "connected"
        assert service.latest.discovery["api_version"] == "fastsim-http/1"

        prepared = await service.client.lifecycle("prepare", generation=1)
        operation_id = str(prepared["operation_id"])
        await _wait_until(
            lambda: service.latest.lifecycle_state in {"prepared", "failed"},
            timeout=5.0,
        )
        assert (await service.client.operation(operation_id))["state"] == "succeeded"

        await service.set_view("scene")
        await _wait_until(lambda: "scene/catalog" in service.latest.stream_sequences)
        assert "objects.block" in repr(service.latest.scene_catalog)
        await service.set_view("plugins")
        await _wait_until(lambda: "plugin/status" in service.latest.stream_sequences)
        await service.set_view("operations")
        await _wait_until(lambda: "operation" in service.latest.stream_sequences)
        await service.set_view("logs")
        await _wait_until(lambda: "log" in service.latest.stream_sequences)
        await service.set_view("metrics")
        await _wait_until(lambda: "metrics" in service.latest.stream_sequences)
        assert service.latest.metrics["schema"] == "fastsim-process-metrics/1"

        frame = await service.client.camera_encoded("sensors.front")
        assert (frame.width, frame.height, frame.media_type) == (2, 2, "image/jpeg")
        submitted = await service.client.submit_joint_path(
            JointPathInput(actor="robots.droid", group="arm", path=[[0.1, -0.2]], dt=1 / 60),
            generation=1,
        )
        assert submitted["kind"] == "control.joint_path"

        await asyncio.sleep(1.2)
        assert service.latest.connection_state == "connected"
        assert api.state.fastsim_controller.realtime.active_sessions == 1
    finally:
        if service is not None:
            await service.stop()
        server.should_exit = True
        await asyncio.wait_for(server_task, timeout=5.0)
        listener.close()
    assert api.state.fastsim_controller.realtime.active_sessions == 0
