from __future__ import annotations

import asyncio
from pathlib import Path

import httpx
import pytest
from conftest import FakeFastSimServer
from pydantic import SecretStr, ValidationError

from fastsim_plugin_tui.client import FastSimHttpClient
from fastsim_plugin_tui.config import ClientConfig
from fastsim_plugin_tui.errors import ApiFailure, ProtocolFailure, TransportFailure
from fastsim_plugin_tui.models import (
    ConsoleSnapshot,
    ControlFrameInput,
    JointPathInput,
    PhysicalTrackInput,
    PhysicalTracksInput,
)


@pytest.mark.parametrize(
    "url",
    ["file:///tmp/server", "http://user:secret@localhost:8000", "http://localhost:8000?x=1", "localhost:8000"],
)
def test_config_rejects_unsafe_server_urls(url: str) -> None:
    with pytest.raises(ValidationError):
        ClientConfig(base_url=url)


async def test_connect_validates_protocol_and_auth(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", token=SecretStr("secret"))
    async with FastSimHttpClient(config, transport=fake_server.transport) as client:
        discovery, capabilities, launch = await client.connect()
        assert discovery["api_version"] == "fastsim-http/1"
        assert capabilities["writes"] == {"control": True, "configuration": True}
        assert launch["slot_generation"] == 4
        assert client.stats.started == 3
        assert 1 <= client.stats.max_in_flight <= 3
    assert all(request.headers["Authorization"] == "Bearer secret" for request in fake_server.requests)
    assert all(request.headers["User-Agent"] == "fastsim-tui/0.1.2" for request in fake_server.requests)


async def test_protocol_mismatch_fails_closed() -> None:
    async def handler(request: httpx.Request) -> httpx.Response:
        del request
        return httpx.Response(200, json={"api_version": "another-api/1"})

    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test"), transport=httpx.MockTransport(handler)
    ) as client:
        with pytest.raises(ProtocolFailure, match="fastsim-http/1"):
            await client.connect()


async def test_lifecycle_control_camera_and_cancel(fake_server: FakeFastSimServer) -> None:
    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test"), transport=fake_server.transport
    ) as client:
        paused = await client.lifecycle("pause", generation=4)
        assert paused["kind"] == "lifecycle.pause"
        control = await client.submit_joint_path(
            JointPathInput(actor="robots.droid", group="arm", path=[[0.1, -0.2]], dt=1 / 60), generation=4
        )
        assert control["kind"] == "control.joint_path"
        targets = await client.control_targets()
        assert targets["targets"][0]["entity_id"] == "robots.droid"
        tracks = await client.submit_tracks(
            PhysicalTracksInput(
                tracks=[
                    PhysicalTrackInput(
                        entity_id="robots.droid",
                        resource_group="arm",
                        controller="joint.passthrough@1",
                        command_space="joint.position@1",
                        frames=[
                            ControlFrameInput(
                                time_from_start_s=0.0,
                                axes=["joint_1", "joint_2"],
                                values=[0.1, -0.2],
                                units=["rad", "rad"],
                            )
                        ],
                    )
                ]
            ),
            generation=4,
        )
        assert tracks["kind"] == "control.tracks"
        frame = await client.camera_rgb("sensors.front")
        assert (frame.width, frame.height, frame.tick) == (2, 2, fake_server.tick)
        assert frame.data[:3] == bytes([255, 0, 0])
        encoded = await client.camera_encoded("sensors.front")
        assert encoded.media_type == "image/jpeg"
        assert (encoded.width, encoded.height) == (2, 2)
        assert encoded.data.startswith(b"\xff\xd8")
        ticket = await client.realtime_ticket(client_id="terminal-client", origin="http://server.test")
        assert ticket["schema"] == "fastsim-realtime-ticket/1"
        cancelled = await client.cancel_operation("00000000-0000-0000-0000-000000000001")
        assert cancelled["state"] == "cancelled"
        with pytest.raises(ValueError, match="sensors"):
            await client.camera_rgb("../private")


@pytest.mark.parametrize("action", ["prepare", "start", "pause", "resume", "step", "reset", "stop", "close"])
async def test_every_lifecycle_action_uses_public_generation_header(
    action: str, fake_server: FakeFastSimServer
) -> None:
    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test"), transport=fake_server.transport
    ) as client:
        result = await client.lifecycle(action, generation=4, count=3)
    assert result["kind"] == f"lifecycle.{action}"
    request = fake_server.requests[-1]
    assert request.url.path == f"/api/v1/run/{action}"
    assert request.headers["X-FastSim-Slot-Generation"] == "4"
    if action == "step":
        assert request.content == b'{"count":3}'


async def test_server_path_launch_is_explicit_and_idempotent(fake_server: FakeFastSimServer) -> None:
    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test"), transport=fake_server.transport
    ) as client:
        result = await client.launch_server_path(root="demos", config_path="fundamental/01/run.yaml")
    assert result["kind"] == "run.launch"
    request = fake_server.requests[-1]
    assert request.headers["Idempotency-Key"].startswith("tui-")
    assert b'"kind":"server_path"' in request.content


async def test_upload_is_bounded_and_utf8(tmp_path: Path, fake_server: FakeFastSimServer) -> None:
    good = tmp_path / "run.yaml"
    good.write_text("schema: fastsim.run@1\n", encoding="utf-8")
    bad = tmp_path / "run.txt"
    bad.write_text("no", encoding="utf-8")
    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test", max_json_bytes=1024), transport=fake_server.transport
    ) as client:
        result = await client.launch_upload(good)
        assert result["kind"] == "run.launch"
        with pytest.raises(ValueError, match="YAML, JSON, or TOML"):
            await client.launch_upload(bad)


async def test_get_retries_but_mutation_does_not() -> None:
    counts = {"get": 0, "post": 0}

    async def handler(request: httpx.Request) -> httpx.Response:
        if request.method == "GET":
            counts["get"] += 1
            if counts["get"] < 3:
                return httpx.Response(503, json={"error": {"code": "busy", "message": "busy", "retryable": True}})
            return httpx.Response(200, json={"ok": True})
        counts["post"] += 1
        raise httpx.ConnectError("lost", request=request)

    config = ClientConfig(
        base_url="http://server.test",
        get_retry_attempts=3,
        retry_initial_s=0.01,
        request_timeout_s=1.0,
        connect_timeout_s=1.0,
    )
    async with FastSimHttpClient(config, transport=httpx.MockTransport(handler)) as client:
        assert await client.get_json("/safe") == {"ok": True}
        with pytest.raises(TransportFailure):
            await client.post_json("/unsafe", payload={})
    assert counts == {"get": 3, "post": 1}


async def test_timeout_and_response_limit_are_enforced() -> None:
    async def slow(request: httpx.Request) -> httpx.Response:
        del request
        await asyncio.sleep(0.05)
        return httpx.Response(200, json={"ok": True})

    config = ClientConfig(
        base_url="http://server.test", request_timeout_s=0.01, connect_timeout_s=0.01, get_retry_attempts=1
    )
    async with FastSimHttpClient(config, transport=httpx.MockTransport(slow)) as client:
        with pytest.raises(TransportFailure, match="failed after"):
            await client.get_json("/slow")

    async def large(request: httpx.Request) -> httpx.Response:
        del request
        return httpx.Response(200, content=b"{" + b" " * 2048 + b"}")

    bounded = ClientConfig(base_url="http://server.test", max_json_bytes=1024, get_retry_attempts=1)
    async with FastSimHttpClient(bounded, transport=httpx.MockTransport(large)) as client:
        with pytest.raises(ProtocolFailure):
            await client.get_json("/large")


async def test_consumed_metrics_and_camera_time_reject_non_finite_values() -> None:
    async def metrics(request: httpx.Request) -> httpx.Response:
        if request.url.path == "/api/v1/metrics/process":
            return httpx.Response(200, content=b'{"pid":1,"cpu_percent":1e999,"rss_bytes":10}')
        if request.url.path == "/api/v1/cameras/sensors.front/jpeg":
            return httpx.Response(
                200,
                content=b"jpeg",
                headers={
                    "Content-Type": "image/jpeg",
                    "X-FastSim-Width": "1",
                    "X-FastSim-Height": "1",
                    "X-FastSim-Generation": "1",
                    "X-FastSim-Tick": "1",
                    "X-FastSim-Sim-Time-S": "inf",
                },
            )
        return httpx.Response(500)

    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test"), transport=httpx.MockTransport(metrics)
    ) as client:
        with pytest.raises(ProtocolFailure, match="cpu_percent"):
            await client.process_metrics()
        with pytest.raises(ProtocolFailure, match="non-finite"):
            await client.camera_encoded("sensors.front")

    snapshot = ConsoleSnapshot(state={"state": {"sim_time_s": float("inf"), "fps": float("nan")}})
    assert snapshot.sim_time_s is None
    assert snapshot.fps is None


async def test_api_error_is_structured() -> None:
    async def handler(request: httpx.Request) -> httpx.Response:
        del request
        return httpx.Response(
            409,
            json={
                "schema": "fastsim-http-error/1",
                "request_id": "request-7",
                "error": {"code": "stale_slot_generation", "message": "stale generation", "retryable": False},
            },
        )

    async with FastSimHttpClient(
        ClientConfig(base_url="http://server.test"), transport=httpx.MockTransport(handler)
    ) as client:
        with pytest.raises(ApiFailure) as captured:
            await client.post_json("/api/v1/run/pause")
    assert captured.value.code == "stale_slot_generation"
    assert captured.value.request_id == "request-7"
