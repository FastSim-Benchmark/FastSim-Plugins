from __future__ import annotations

import asyncio
import hashlib
import threading
import time
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.realtime import Sample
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


@contextmanager
def _resumed_session(
    client: TestClient,
    *,
    ticket: str,
    server_epoch: str,
    cursors: dict[str, int],
) -> Iterator[tuple[Any, dict[str, Any]]]:
    with client.websocket_connect(
        _WS_URL,
        subprotocols=[WEBSOCKET_SUBPROTOCOL],
        headers={"Origin": _ORIGIN},
    ) as websocket:
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "session.open",
                "request_id": "session-resume",
                "ticket": ticket,
                "client": {"id": "web-test"},
                "resume": {"server_epoch": server_epoch, "cursors": cursors},
            }
        )
        accepted = websocket.receive_json()
        assert accepted["type"] == "session.accepted"
        yield websocket, accepted


def _prepare(client: TestClient) -> None:
    operation_id = client.post("/api/v1/run/prepare").json()["operation_id"]
    for _ in range(100):
        if client.get(f"/api/v1/operations/{operation_id}").json()["state"] == "succeeded":
            return
        time.sleep(0.005)
    raise AssertionError("prepare did not complete")


def _receive_until(websocket: Any, predicate: Any, *, limit: int = 100) -> dict[str, Any]:
    for _index in range(limit):
        message = websocket.receive_json()
        if predicate(message):
            return message
    raise AssertionError("expected realtime message did not arrive")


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


def test_wildcard_listener_realtime_requires_and_accepts_exact_trusted_host() -> None:
    origin = "http://127.0.0.1:8090"
    server_url = "https://127.0.0.1:8443"
    websocket_url = "wss://127.0.0.1:8443/api/v1/realtime"
    token = "wildcard-realtime-token-with-at-least-32-characters"
    common = {
        "host": "0.0.0.0",
        "port": 8443,
        "bearer_token": token,
        "browser_origins": (origin,),
    }

    closed_api = create_http_app(FakeApplication(), settings=ServerSettings(**common))
    with (
        TestClient(closed_api, base_url=server_url) as client,
        pytest.raises(WebSocketDisconnect) as rejected,
        client.websocket_connect(
            websocket_url,
            subprotocols=[WEBSOCKET_SUBPROTOCOL],
            headers={"Origin": origin},
        ),
    ):
        pass
    assert rejected.value.code == 4403

    open_api = create_http_app(
        FakeApplication(),
        settings=ServerSettings(**common, trusted_hosts=("127.0.0.1",)),
    )
    with TestClient(open_api, base_url=server_url) as client:
        ticket_response = client.post(
            "/api/v1/realtime/tickets",
            headers={
                **_browser_headers(origin),
                "Authorization": f"Bearer {token}",
            },
            json={
                "schema": TICKET_SCHEMA,
                "client_id": "wildcard-web-test",
                "protocol": REALTIME_SCHEMA,
                "future": True,
            },
        )
        assert ticket_response.status_code == 201
        with client.websocket_connect(
            websocket_url,
            subprotocols=[WEBSOCKET_SUBPROTOCOL],
            headers={"Origin": origin},
        ) as websocket:
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "session.open",
                    "request_id": "wildcard-session",
                    "ticket": ticket_response.json()["ticket"],
                    "client": {"id": "wildcard-web-test"},
                }
            )
            assert websocket.receive_json()["type"] == "session.accepted"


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


def test_realtime_run_document_reconciles_async_application_failure() -> None:
    from fastsim.api import ApplicationFailureRecord, ApplicationSnapshot, ApplicationState
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    fake = FakeApplication()
    api = create_http_app(fake)
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        fake.snapshot_value = ApplicationSnapshot(
            run_id="demo",
            plan_digest="a" * 64,
            state=ApplicationState.FAILED,
            runtime=RuntimeSnapshot(
                run_id="demo",
                state=RuntimeState.CLOSED,
                tick=21,
                sim_time_seconds=0.33,
                wall_time_seconds=1.2,
                generation=1,
            ),
            plugins=None,
            failures=(
                ApplicationFailureRecord(
                    operation="runtime.step",
                    error_type="RuntimeStepError",
                    message="private failure detail",
                    fatal=True,
                ),
            ),
            application_thread_id=123,
        )
        with _session(client, ticket=_ticket(client)) as websocket:
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": "sub-run-failure",
                    "channel": "run",
                    "options": {"delta": True},
                }
            )
            assert websocket.receive_json()["type"] == "subscription.accepted"
            snapshot = _receive_until(
                websocket,
                lambda value: value.get("type") == "stream.snapshot" and value.get("stream") == "run",
            )

        run = snapshot["payload"]["value"]["run"]
        assert run["lifecycle_state"] == "failed"
        assert run["ready"] is False
        assert run["accepting_work"] is False
        assert run["allowed_lifecycle_actions"] == ["close"]
        assert fake.snapshot_calls == 1


def test_metrics_realtime_subscription_is_inactive_until_requested_and_bounded() -> None:
    class StubMetrics:
        def __init__(self) -> None:
            self.calls = 0

        async def sample(self) -> dict[str, object]:
            self.calls += 1
            return {
                "schema": "fastsim-process-metrics/1",
                "sampled_at": f"2026-08-27T00:00:0{self.calls}Z",
                "pid": 42,
                "cpu_percent": float(self.calls),
                "rss_bytes": 4096,
                "gpu_memory_bytes": None,
                "gpu_memory_available": False,
                "gpu_memory_unavailable_reason": "pynvml_not_installed",
                "gpu_device_count": None,
            }

        async def close(self) -> None:
            return None

    api = create_http_app(FakeApplication())
    controller = api.state.fastsim_controller
    metrics = StubMetrics()
    controller.process_metrics = metrics
    assert metrics.calls == 0
    assert controller.realtime.sampler_tasks == 0

    with TestClient(api, base_url=_ORIGIN) as client, _session(client, ticket=_ticket(client)) as websocket:
        assert metrics.calls == 0
        assert controller.realtime.sampler_tasks == 0

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "metrics-too-fast",
                "channel": "metrics",
                "options": {"max_hz": 5.1},
            }
        )
        assert websocket.receive_json()["error"]["code"] == "malformed_message"
        assert metrics.calls == 0

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "metrics-default",
                "channel": "metrics",
                "options": {},
            }
        )
        accepted = websocket.receive_json()
        assert accepted["type"] == "subscription.accepted"
        assert accepted["channel"] == "metrics"
        assert accepted["streams"] == ["metrics"]
        assert accepted["options"] == {"max_hz": 1.0, "delta": False}
        snapshot = websocket.receive_json()
        assert snapshot["stream"] == "metrics"
        assert snapshot["generation"] == 0
        assert snapshot["payload"]["value"]["schema"] == "fastsim-process-metrics/1"
        assert metrics.calls >= 1
        assert controller.realtime.sampler_tasks == 1

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.close",
                "request_id": "metrics-close",
                "subscription_id": accepted["subscription_id"],
            }
        )
        assert websocket.receive_json()["type"] == "subscription.closed"

    assert controller.realtime.sampler_tasks == 0


def test_idle_realtime_session_survives_dynamic_launch_and_retries_run_scoped_snapshots() -> None:
    class DynamicFakeApplication(FakeApplication):
        async def close(self, timeout: float | None = None) -> None:
            del timeout
            self.exited += 1

    compile_started = threading.Event()
    release_compile = threading.Event()
    fake = DynamicFakeApplication()

    def factory(_: object) -> FakeApplication:
        compile_started.set()
        assert release_compile.wait(2.0)
        return fake

    api = create_http_app(None, application_factory=factory)
    with TestClient(api, base_url=_ORIGIN) as client, _session(client, ticket=_ticket(client)) as websocket:
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "run-before-launch",
                "channel": "run",
                "options": {},
            }
        )
        _receive_until(
            websocket,
            lambda value: value.get("type") == "subscription.accepted"
            and value.get("request_id") == "run-before-launch",
        )

        launched = client.post(
            "/api/v1/run/launch",
            headers={"Idempotency-Key": "realtime-launch-race"},
            json={
                "schema": "fastsim-run-launch/1",
                "source": {
                    "kind": "upload",
                    "filename": "run.yaml",
                    "content": "schema: fastsim/2\n",
                },
                "target_state": "running",
            },
        )
        assert launched.status_code == 202
        assert compile_started.wait(1.0)
        changed = _receive_until(websocket, lambda value: value.get("type") == "generation.changed")
        generation = changed["payload"]["generation"]
        assert generation == 1

        for channel in ("state", "scene"):
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": f"launch-{channel}",
                    "channel": channel,
                    "expected_generation": generation,
                    "options": {},
                }
            )
            accepted = _receive_until(
                websocket,
                lambda value, channel=channel: value.get("type") == "subscription.accepted"
                and value.get("request_id") == f"launch-{channel}",
            )
            assert accepted["channel"] == channel

        release_compile.set()
        operation_id = launched.json()["operation_id"]
        for _index in range(200):
            operation = client.get(f"/api/v1/operations/{operation_id}").json()
            if operation["state"] == "succeeded":
                break
            time.sleep(0.01)
        else:
            raise AssertionError("dynamic launch did not complete")

        expected = {"state", "scene/scenario", "scene/catalog", "scene/state"}
        observed: dict[str, dict[str, Any]] = {}
        while expected - observed.keys():
            message = websocket.receive_json()
            stream = message.get("stream")
            if message.get("type") == "stream.snapshot" and stream in expected:
                observed[stream] = message
        assert set(observed) == expected
        assert all(value["generation"] == generation for value in observed.values())
        assert observed["scene/catalog"]["payload"]["value"]["entities"][0]["entity_id"] == "objects.block"


@pytest.mark.asyncio
async def test_identical_scene_state_is_republished_across_generations() -> None:
    api = create_http_app(FakeApplication())
    controller = api.state.fastsim_controller
    await controller.open()
    try:
        value = {"state": {"tick": 4, "objects.block.pose": [0.0, 0.0, 0.5]}}
        assert await controller.realtime._publish_sample_value(
            "scene/state",
            Sample(value=value, generation=1, run_id="run-1", tick=4),
        )
        assert await controller.realtime._publish_sample_value(
            "scene/state",
            Sample(value=value, generation=2, run_id="run-2", tick=4),
        )
        state = controller.realtime._stream_states["scene/state"]
        assert state.sequence == 2
        assert state.sample is not None
        assert state.sample.generation == 2
    finally:
        await controller.close()


def test_scene_resume_never_replays_previous_generation_and_refreshes_identical_once_streams() -> None:
    class DynamicFakeApplication(FakeApplication):
        async def close(self, timeout: float | None = None) -> None:
            del timeout
            self.exited += 1

    applications: list[DynamicFakeApplication] = []

    def factory(_: object) -> DynamicFakeApplication:
        application = DynamicFakeApplication()
        applications.append(application)
        return application

    def launch(client: TestClient, key: str) -> dict[str, Any]:
        response = client.post(
            "/api/v1/run/launch",
            headers={"Idempotency-Key": key},
            json={
                "schema": "fastsim-run-launch/1",
                "source": {
                    "kind": "upload",
                    "filename": "run.yaml",
                    "content": "schema: fastsim/2\n",
                },
                "target_state": "running",
            },
        )
        assert response.status_code == 202
        operation_id = response.json()["operation_id"]
        for _index in range(200):
            operation = client.get(f"/api/v1/operations/{operation_id}").json()
            if operation["state"] in {"succeeded", "failed"}:
                assert operation["state"] == "succeeded", operation
                return operation
            time.sleep(0.005)
        raise AssertionError("launch did not complete")

    api = create_http_app(None, application_factory=factory)
    with TestClient(api, base_url=_ORIGIN) as client:
        with _session(client, ticket=_ticket(client)) as websocket:
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": "run-idle",
                    "channel": "run",
                    "options": {},
                }
            )
            run_accepted = _receive_until(
                websocket,
                lambda value: value.get("type") == "subscription.accepted"
                and value.get("request_id") == "run-idle",
            )
            del run_accepted
            launch(client, "resume-launch-1")
            changed = _receive_until(websocket, lambda value: value.get("type") == "generation.changed")
            assert changed["payload"]["generation"] == 1
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": "scene-generation-1",
                    "channel": "scene",
                    "expected_generation": 1,
                    "options": {},
                }
            )
            _receive_until(
                websocket,
                lambda value: value.get("type") == "subscription.accepted"
                and value.get("request_id") == "scene-generation-1",
            )
            first_generation: dict[str, dict[str, Any]] = {}
            while {"scene/scenario", "scene/catalog", "scene/state"} - first_generation.keys():
                message = websocket.receive_json()
                stream = message.get("stream")
                if message.get("type") == "stream.snapshot" and stream in {
                    "scene/scenario",
                    "scene/catalog",
                    "scene/state",
                }:
                    first_generation[stream] = message
            server_epoch = first_generation["scene/scenario"]["server_epoch"]
            assert all(message["generation"] == 1 for message in first_generation.values())

        closed = client.post(
            "/api/v1/run/close",
            headers={
                "Idempotency-Key": "resume-close-1",
                "X-FastSim-Slot-Generation": "1",
            },
        )
        close_id = closed.json()["operation_id"]
        for _index in range(200):
            if client.get(f"/api/v1/operations/{close_id}").json()["state"] == "succeeded":
                break
            time.sleep(0.005)
        else:
            raise AssertionError("close did not complete")
        launch(client, "resume-launch-2")
        assert len(applications) == 2

        cursors = {stream: 0 for stream in ("scene/scenario", "scene/catalog", "scene/state")}
        with _resumed_session(
            client,
            ticket=_ticket(client),
            server_epoch=server_epoch,
            cursors=cursors,
        ) as (websocket, accepted):
            assert accepted["slot_generation"] == 2
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": "scene-generation-2",
                    "channel": "scene",
                    "expected_generation": 2,
                    "options": {},
                }
            )
            _receive_until(
                websocket,
                lambda value: value.get("type") == "subscription.accepted"
                and value.get("request_id") == "scene-generation-2",
            )
            second_generation: dict[str, dict[str, Any]] = {}
            while {"scene/scenario", "scene/catalog", "scene/state"} - second_generation.keys():
                message = websocket.receive_json()
                stream = message.get("stream")
                if message.get("type") == "stream.snapshot" and stream in {
                    "scene/scenario",
                    "scene/catalog",
                    "scene/state",
                }:
                    assert message["generation"] == 2
                    second_generation[stream] = message
            assert set(second_generation) == {"scene/scenario", "scene/catalog", "scene/state"}


def test_failed_launch_ends_every_run_scoped_subscription_and_sampler() -> None:
    compile_started = threading.Event()
    release_compile = threading.Event()

    def factory(_: object) -> FakeApplication:
        compile_started.set()
        assert release_compile.wait(2.0)
        raise RuntimeError("private compile failure")

    api = create_http_app(None, application_factory=factory)
    controller = api.state.fastsim_controller
    with TestClient(api, base_url=_ORIGIN) as client, _session(client, ticket=_ticket(client)) as websocket:
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "run-launch-failure",
                "channel": "run",
                "options": {},
            }
        )
        _receive_until(
            websocket,
            lambda value: value.get("type") == "subscription.accepted"
            and value.get("request_id") == "run-launch-failure",
        )
        response = client.post(
            "/api/v1/run/launch",
            headers={"Idempotency-Key": "realtime-failed-launch"},
            json={
                "schema": "fastsim-run-launch/1",
                "source": {
                    "kind": "upload",
                    "filename": "run.yaml",
                    "content": "schema: fastsim/2\n",
                },
                "target_state": "running",
            },
        )
        assert response.status_code == 202
        assert compile_started.wait(1.0)
        changed = _receive_until(websocket, lambda value: value.get("type") == "generation.changed")
        generation = changed["payload"]["generation"]
        subscription_ids: set[str] = set()
        for channel in ("state", "scene", "control_state", "control_applied", "plugin"):
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": f"failed-{channel}",
                    "channel": channel,
                    "expected_generation": generation,
                    "options": {},
                }
            )
            accepted = _receive_until(
                websocket,
                lambda value, channel=channel: value.get("type") == "subscription.accepted"
                and value.get("request_id") == f"failed-{channel}",
            )
            subscription_ids.add(accepted["subscription_id"])

        release_compile.set()
        operation_id = response.json()["operation_id"]
        for _index in range(200):
            operation = client.get(f"/api/v1/operations/{operation_id}").json()
            if operation["state"] in {"failed", "succeeded"}:
                assert operation["state"] == "failed"
                break
            time.sleep(0.005)
        else:
            raise AssertionError("failed launch did not become terminal")

        ended: set[str] = set()
        while subscription_ids - ended:
            message = websocket.receive_json()
            if message.get("type") == "subscription.ended" and message.get("subscription_id") in subscription_ids:
                assert message["reason"] == "launch_failed"
                ended.add(message["subscription_id"])
        assert ended == subscription_ids
        assert not set(controller.realtime._channel_demands) & {
            "state",
            "scene",
            "control_state",
            "control_applied",
            "plugin",
        }
        assert not set(controller.realtime._samplers) & {
            "state",
            "scene/scenario",
            "scene/catalog",
            "scene/state",
            "control_state",
            "control_applied",
            "plugin/status",
            "plugin/event",
        }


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
