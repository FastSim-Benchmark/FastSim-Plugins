from __future__ import annotations

import asyncio
import hashlib
import time
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.realtime_protocol import REALTIME_SCHEMA, TICKET_SCHEMA, WEBSOCKET_SUBPROTOCOL

_ORIGIN = "http://127.0.0.1:8000"
_WS_URL = "ws://127.0.0.1:8000/api/v1/realtime"


def _browser_headers(origin: str = _ORIGIN) -> dict[str, str]:
    return {
        "Origin": origin,
        "Sec-Fetch-Site": "same-origin" if origin == _ORIGIN else "cross-site",
        "Sec-Fetch-Mode": "cors",
        "Sec-Fetch-Dest": "empty",
    }


def _ticket(client: TestClient, *, client_id: str = "web-test", origin: str = _ORIGIN) -> str:
    response = client.post(
        "/api/v1/realtime/tickets",
        headers=_browser_headers(origin),
        json={"schema": TICKET_SCHEMA, "client_id": client_id, "protocol": REALTIME_SCHEMA, "future": True},
    )
    assert response.status_code == 201
    assert response.headers["cache-control"] == "no-store"
    return str(response.json()["ticket"])


@contextmanager
def _session(client: TestClient, *, ticket: str, client_id: str = "web-test", origin: str = _ORIGIN) -> Iterator[Any]:
    with client.websocket_connect(
        _WS_URL,
        subprotocols=[WEBSOCKET_SUBPROTOCOL],
        headers={"Origin": origin},
    ) as websocket:
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "session.open",
                "request_id": "session-1",
                "ticket": ticket,
                "client": {"id": client_id, "name": "FastSim Web", "version": "test"},
            }
        )
        accepted = websocket.receive_json()
        assert accepted["type"] == "session.accepted"
        yield websocket


def _prepare(client: TestClient) -> None:
    operation_id = client.post("/api/v1/run/prepare").json()["operation_id"]
    for _ in range(100):
        if client.get(f"/api/v1/operations/{operation_id}").json()["state"] == "succeeded":
            return
        time.sleep(0.005)
    raise AssertionError("prepare did not complete")


def test_ticket_is_digest_only_single_use_and_exact_origin_bound() -> None:
    other_origin = "http://localhost:8000"
    api = create_http_app(FakeApplication(), settings=ServerSettings(browser_origins=(other_origin,)))
    controller = api.state.fastsim_controller
    with TestClient(api, base_url=_ORIGIN) as client:
        token = _ticket(client)
        assert len(token) >= 43
        assert token not in repr(controller.realtime.tickets._records)
        assert hashlib.sha256(token.encode("ascii")).digest() in controller.realtime.tickets._records

        with _session(client, ticket=token):
            pass

        with (
            pytest.raises(WebSocketDisconnect) as reused,
            client.websocket_connect(
                _WS_URL,
                subprotocols=[WEBSOCKET_SUBPROTOCOL],
                headers={"Origin": _ORIGIN},
            ) as websocket,
        ):
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "session.open",
                    "request_id": "reuse",
                    "ticket": token,
                    "client": {"id": "web-test"},
                }
            )
            websocket.receive_json()
        assert reused.value.code == 4401

        wrong_origin_ticket = _ticket(client)
        with (
            pytest.raises(WebSocketDisconnect) as wrong_origin,
            client.websocket_connect(
                "ws://localhost:8000/api/v1/realtime",
                subprotocols=[WEBSOCKET_SUBPROTOCOL],
                headers={"Origin": other_origin},
            ) as websocket,
        ):
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "session.open",
                    "request_id": "wrong-origin",
                    "ticket": wrong_origin_ticket,
                    "client": {"id": "web-test"},
                }
            )
            websocket.receive_json()
        assert wrong_origin.value.code == 4401


@pytest.mark.parametrize(
    ("url", "origin", "protocol", "code"),
    (
        ("ws://example.invalid:8000/api/v1/realtime", _ORIGIN, WEBSOCKET_SUBPROTOCOL, 4403),
        (_WS_URL, "http://localhost:8000", WEBSOCKET_SUBPROTOCOL, 4403),
        (_WS_URL, _ORIGIN, "other.protocol", 4400),
    ),
)
def test_websocket_preflight_rejects_host_origin_and_subprotocol(
    url: str,
    origin: str,
    protocol: str,
    code: int,
) -> None:
    api = create_http_app(FakeApplication())
    with (
        TestClient(api, base_url=_ORIGIN) as client,
        pytest.raises(WebSocketDisconnect) as caught,
        client.websocket_connect(url, subprotocols=[protocol], headers={"Origin": origin}),
    ):
        pass
    assert caught.value.code == code


def test_run_state_scene_and_log_snapshots_match_rest_codecs_and_are_pay_for_play() -> None:
    fake = FakeApplication()
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    controller = api.state.fastsim_controller
    assert controller.realtime.sampler_tasks == 0
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        rest = {
            "launch": client.get("/api/v1/launch").json(),
            "run": client.get("/api/v1/run").json(),
            "state": client.get("/api/v1/state").json(),
            "scenario": client.get("/api/v1/scenario/scene").json(),
            "catalog": client.get("/api/v1/scene/catalog").json(),
            "scene_state": client.get("/api/v1/scene/state").json(),
        }
        with _session(client, ticket=_ticket(client)) as websocket:
            requests = (
                ("run", None, ("run",)),
                ("state", 1, ("state",)),
                ("scene", 1, ("scene/scenario", "scene/catalog", "scene/state")),
                ("log", None, ("log",)),
            )
            snapshots: dict[str, dict[str, object]] = {}
            for channel, generation, streams in requests:
                message: dict[str, object] = {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": f"sub-{channel}",
                    "channel": channel,
                    "options": {"delta": True},
                }
                if generation is not None:
                    message["expected_generation"] = generation
                websocket.send_json(message)
                assert websocket.receive_json()["type"] == "subscription.accepted"
                for expected_stream in streams:
                    value = websocket.receive_json()
                    assert value["stream"] == expected_stream
                    snapshots[expected_stream] = value
            assert snapshots["run"]["payload"]["value"] == {
                "launch": rest["launch"],
                "run": rest["run"],
            }
            assert snapshots["state"]["payload"]["value"] == rest["state"]
            assert snapshots["scene/scenario"]["payload"]["value"] == rest["scenario"]
            assert snapshots["scene/catalog"]["payload"]["value"] == rest["catalog"]
            assert snapshots["scene/state"]["payload"]["value"] == rest["scene_state"]
            assert set(snapshots["log"]["payload"]["value"]) == {"entry"}
            assert controller.realtime.sampler_tasks >= 3
    assert controller.realtime.sampler_tasks == 0


def test_subscription_idempotency_stale_generation_and_duplicate_json_are_bounded() -> None:
    api = create_http_app(FakeApplication())
    with TestClient(api, base_url=_ORIGIN) as client, _session(client, ticket=_ticket(client)) as websocket:
        stale = {
            "schema": REALTIME_SCHEMA,
            "type": "subscription.open",
            "request_id": "stale",
            "channel": "state",
            "expected_generation": 2,
            "options": {},
        }
        websocket.send_json(stale)
        assert websocket.receive_json()["error"]["code"] == "stale_slot_generation"

        request = {
            "schema": REALTIME_SCHEMA,
            "type": "subscription.open",
            "request_id": "run-idem",
            "channel": "run",
            "options": {},
        }
        websocket.send_json(request)
        accepted = websocket.receive_json()
        websocket.receive_json()
        websocket.send_json(request)
        assert websocket.receive_json() == accepted
        websocket.send_text(
            '{"schema":"fastsim-realtime/1","type":"stream.resync","type":"subscription.close",'
            '"request_id":"duplicate"}'
        )
        assert websocket.receive_json()["error"]["code"] == "malformed_message"


def test_heartbeat_closes_after_two_consecutive_misses() -> None:
    api = create_http_app(
        FakeApplication(),
        settings=ServerSettings(
            realtime_heartbeat_interval_s=1.0,
            realtime_heartbeat_ack_timeout_s=0.5,
            realtime_heartbeat_miss_limit=2,
        ),
    )
    with (
        TestClient(api, base_url=_ORIGIN) as client,
        pytest.raises(WebSocketDisconnect) as caught,
        _session(client, ticket=_ticket(client)) as websocket,
    ):
        assert websocket.receive_json()["type"] == "session.heartbeat"
        assert websocket.receive_json()["type"] == "session.heartbeat"
        websocket.receive_json()
    assert caught.value.code == 4408


@pytest.mark.asyncio
async def test_stream_sampling_is_serialized_for_concurrent_subscription_starts() -> None:
    fake = FakeApplication()
    api = create_http_app(fake)
    controller = api.state.fastsim_controller
    active = 0
    maximum = 0

    async def source(stream: str, options: object) -> Any:
        nonlocal active, maximum
        active += 1
        maximum = max(maximum, active)
        await asyncio.sleep(0.02)
        active -= 1
        return await controller._realtime_sample(stream, {})

    controller.realtime._sample_source = source
    await controller.open()
    try:
        await asyncio.gather(
            controller.realtime._sample_once("run"),
            controller.realtime._sample_once("run"),
        )
    finally:
        await controller.close()
    assert maximum == 1
