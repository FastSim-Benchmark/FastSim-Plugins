from __future__ import annotations

import time
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

import pytest
from fastapi.testclient import TestClient
from fastsim.control import (
    ActuatorResource,
    AppliedControlFrame,
    AppliedTrackCommand,
    ControlAuditEnvelope,
    ControlAuditGap,
    ControlAuditHub,
    ControlAuditKind,
    ControlAuditOverloadPolicy,
    ResourceGroupId,
)
from fastsim.runtime import EntityId
from test_server import FakeApplication, FakeControl

from fastsim_plugin_server import control_applied as control_applied_module
from fastsim_plugin_server import create_http_app
from fastsim_plugin_server.control_applied import (
    CONTROL_APPLIED_BATCH_SCHEMA,
    control_applied_batches,
    drain_control_applied_batch,
)
from fastsim_plugin_server.realtime import _SessionQueue, _SlowClient
from fastsim_plugin_server.realtime_protocol import REALTIME_SCHEMA, TICKET_SCHEMA, WEBSOCKET_SUBPROTOCOL

_ORIGIN = "http://127.0.0.1:8000"
_WS_URL = "ws://127.0.0.1:8000/api/v1/realtime"


def _frame(tick: int = 17, *, generation: int = 1) -> AppliedControlFrame:
    return AppliedControlFrame(
        chunk_id="chunk-audit",
        session_id="session-audit",
        generation=generation,
        apply_tick=tick,
        apply_sim_time_s=tick / 60,
        elapsed_s=0.1,
        commands=(
            AppliedTrackCommand(
                track_id="arm",
                resource=ActuatorResource(EntityId("robots.droid"), ResourceGroupId("arm")),
                controller="joint.passthrough@1",
                command_space="joint.position@1",
                axes=("joint_1",),
                values=(0.125,),
                units=("rad",),
                frame=None,
            ),
        ),
    )


def _ticket(client: TestClient) -> str:
    response = client.post(
        "/api/v1/realtime/tickets",
        headers={
            "Origin": _ORIGIN,
            "Sec-Fetch-Site": "same-origin",
            "Sec-Fetch-Mode": "cors",
            "Sec-Fetch-Dest": "empty",
        },
        json={"schema": TICKET_SCHEMA, "client_id": "control-test", "protocol": REALTIME_SCHEMA},
    )
    assert response.status_code == 201
    return str(response.json()["ticket"])


@contextmanager
def _session(client: TestClient) -> Iterator[Any]:
    with client.websocket_connect(
        _WS_URL,
        subprotocols=[WEBSOCKET_SUBPROTOCOL],
        headers={"Origin": _ORIGIN},
    ) as websocket:
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "session.open",
                "request_id": "session-control",
                "ticket": _ticket(client),
                "client": {"id": "control-test"},
            }
        )
        assert websocket.receive_json()["type"] == "session.accepted"
        yield websocket


@contextmanager
def _resumed_session(
    client: TestClient,
    *,
    server_epoch: str,
    cursors: dict[str, int],
) -> Iterator[Any]:
    with client.websocket_connect(
        _WS_URL,
        subprotocols=[WEBSOCKET_SUBPROTOCOL],
        headers={"Origin": _ORIGIN},
    ) as websocket:
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "session.open",
                "request_id": "session-control-resume",
                "ticket": _ticket(client),
                "client": {"id": "control-test"},
                "resume": {"server_epoch": server_epoch, "cursors": cursors},
            }
        )
        accepted = websocket.receive_json()
        assert accepted["type"] == "session.accepted"
        yield websocket


def _prepare(client: TestClient) -> None:
    operation_id = client.post("/api/v1/run/prepare").json()["operation_id"]
    for _index in range(200):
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


def test_control_applied_batch_shape_preserves_envelopes_and_explicit_gaps() -> None:
    frame = _frame()
    envelope = ControlAuditEnvelope(
        sequence=7,
        record_sequence=11,
        kind=ControlAuditKind.APPLIED_FRAME,
        generation=1,
        sim_tick=17,
        sim_time_s=17 / 60,
        received_monotonic_ns=123_456,
        payload=frame,
        estimated_size_bytes=512,
    )
    gap = ControlAuditGap(
        reason="audit.queue_full.drop_oldest",
        first_source_sequence=8,
        last_source_sequence=9,
        first_record_sequence=12,
        last_record_sequence=13,
        generation=1,
        first_tick=18,
        last_tick=19,
        item_count=2,
        byte_count=1024,
    )

    assert control_applied_batches((envelope, gap)) == (
        {
            "schema": CONTROL_APPLIED_BATCH_SCHEMA,
            "items": [
                {
                    "schema": envelope.schema_version,
                    "kind": "applied_frame",
                    "sequence": 7,
                    "record_sequence": 11,
                    "generation": 1,
                    "sim_tick": 17,
                    "sim_time_s": 17 / 60,
                    "received_monotonic_ns": 123_456,
                    "estimated_size_bytes": 512,
                    "payload": {
                        "apply_sim_time_s": 17 / 60,
                        "apply_tick": 17,
                        "chunk_id": "chunk-audit",
                        "commands": [
                            {
                                "axes": ["joint_1"],
                                "command_space": "joint.position@1",
                                "controller": "joint.passthrough@1",
                                "dtype": "float64",
                                "frame": None,
                                "resource": {"entity_id": "robots.droid", "group": "arm"},
                                "track_id": "arm",
                                "units": ["rad"],
                                "values": [0.125],
                            }
                        ],
                        "elapsed_s": 0.1,
                        "generation": 1,
                        "schema_version": "fastsim-applied-control-frame/1",
                        "session_id": "session-audit",
                    },
                },
                {
                    "schema": gap.schema_version,
                    "kind": "gap",
                    "stream_id": gap.stream_id,
                    "reason": "audit.queue_full.drop_oldest",
                    "first_source_sequence": 8,
                    "last_source_sequence": 9,
                    "first_record_sequence": 12,
                    "last_record_sequence": 13,
                    "generation": 1,
                    "first_tick": 18,
                    "last_tick": 19,
                    "item_count": 2,
                    "byte_count": 1024,
                },
            ],
            "first_source_sequence": 7,
            "last_source_sequence": 9,
            "item_count": 2,
        },
    )


def test_control_applied_worker_drains_64_items_in_order_one_bounded_batch_per_round(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(control_applied_module, "CONTROL_APPLIED_MAX_BATCH_BYTES", 2_000)
    hub = ControlAuditHub()
    subscription = hub.subscribe(
        64,
        1_048_576,
        ControlAuditOverloadPolicy.DROP_OLDEST,
        kinds=(ControlAuditKind.APPLIED_FRAME,),
    )
    for tick in range(1, 65):
        hub.publish_applied_frame(_frame(tick))

    pending = None
    observed: list[int] = []
    rounds = 0
    while pending is not None or subscription.queued_items:
        drained = drain_control_applied_batch(subscription, pending)
        rounds += 1
        assert drained.batch is not None
        assert control_applied_module._json_size(drained.batch) <= 2_000
        observed.extend(
            int(item["sequence"])
            for item in drained.batch["items"]
            if isinstance(item, dict)
        )
        pending = drained.pending
    assert observed == list(range(1, 65))
    assert 1 < rounds < 64


@pytest.mark.asyncio
async def test_reliable_realtime_queue_fails_closed_at_its_two_mib_slow_client_bound() -> None:
    queue = _SessionQueue()
    message = {"schema": REALTIME_SCHEMA, "type": "stream.snapshot", "blob": "x" * 1_100_000}
    await queue.put(message, reliable=True)
    with pytest.raises(_SlowClient):
        await queue.put(message, reliable=True)
    assert queue.high_water_messages == 1
    assert queue.high_water_bytes < 2 * 1024 * 1024
    await queue.close()


class _AuditControl(FakeControl):
    def __init__(self) -> None:
        super().__init__()
        self.audit = ControlAuditHub()
        self.subscription_arguments: list[tuple[int, int, ControlAuditOverloadPolicy | str]] = []

    async def subscribe_applied_frames(
        self,
        *,
        capacity: int,
        max_item_bytes: int,
        overload: ControlAuditOverloadPolicy | str,
    ) -> object:
        self.subscription_arguments.append((capacity, max_item_bytes, overload))
        return self.audit.subscribe(
            capacity,
            max_item_bytes,
            ControlAuditOverloadPolicy(overload),
            kinds=(ControlAuditKind.APPLIED_FRAME,),
        )


def test_control_applied_is_demand_only_reliable_generation_scoped_and_shared() -> None:
    fake = FakeApplication()
    control = _AuditControl()
    fake.control = control
    api = create_http_app(fake)
    controller = api.state.fastsim_controller
    assert control.audit.subscriber_count == 0

    with TestClient(api, base_url=_ORIGIN) as client, _session(client) as websocket:
        capabilities = client.get("/api/v1/capabilities").json()
        assert capabilities["reads"]["control_applied"] is True
        assert capabilities["features"]["control_applied"]["gap_preserving"] is True
        assert control.audit.subscriber_count == 0
        _prepare(client)

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "control-too-fast",
                "channel": "control_applied",
                "expected_generation": 1,
                "options": {"max_hz": 30.1},
            }
        )
        assert websocket.receive_json()["error"]["code"] == "malformed_message"
        assert control.audit.subscriber_count == 0

        accepted: list[dict[str, Any]] = []
        for index in (1, 2):
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": f"control-{index}",
                    "channel": "control_applied",
                    "expected_generation": 1,
                    "options": {},
                }
            )
            value = _receive_until(
                websocket,
                lambda message, index=index: message.get("type") == "subscription.accepted"
                and message.get("request_id") == f"control-{index}",
            )
            accepted.append(value)
        assert accepted[0]["options"] == {"max_hz": 30.0, "delta": False}
        assert accepted[0]["streams"] == ["control_applied"]
        assert control.subscription_arguments == [
            (64, 1_048_576, ControlAuditOverloadPolicy.DROP_OLDEST)
        ]
        assert control.audit.subscriber_count == 1

        control.audit.publish_applied_frame(_frame())
        snapshots = [
            _receive_until(
                websocket,
                lambda message: message.get("type") == "stream.snapshot"
                and message.get("stream") == "control_applied",
            )
            for _index in range(2)
        ]
        for snapshot in snapshots:
            assert snapshot["generation"] == 1
            assert snapshot["payload"]["value"]["schema"] == CONTROL_APPLIED_BATCH_SCHEMA
            assert snapshot["payload"]["value"]["items"][0]["kind"] == "applied_frame"
            assert snapshot["payload"]["value"]["items"][0]["payload"]["apply_tick"] == 17

        control.audit.publish_applied_frame(_frame(18, generation=2))
        reset_snapshots = [
            _receive_until(
                websocket,
                lambda message: message.get("type") == "stream.snapshot"
                and message.get("stream") == "control_applied"
                and message.get("payload", {}).get("value", {}).get("last_source_sequence") == 2,
            )
            for _index in range(2)
        ]
        for snapshot in reset_snapshots:
            assert snapshot["generation"] == 1
            item = snapshot["payload"]["value"]["items"][0]
            assert item["generation"] == 2
            assert item["payload"]["generation"] == 2

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.close",
                "request_id": "close-control-1",
                "subscription_id": accepted[0]["subscription_id"],
            }
        )
        _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.closed"
            and message.get("request_id") == "close-control-1",
        )
        assert control.audit.subscriber_count == 1

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.close",
                "request_id": "close-control-2",
                "subscription_id": accepted[1]["subscription_id"],
            }
        )
        _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.closed"
            and message.get("request_id") == "close-control-2",
        )
        assert control.audit.subscriber_count == 0

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "control-fenced",
                "channel": "control_applied",
                "expected_generation": 1,
                "options": {},
            }
        )
        fenced = _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.accepted"
            and message.get("request_id") == "control-fenced",
        )
        assert control.audit.subscriber_count == 1
        controller._slot_generation = 2
        client.portal.call(controller.realtime.generation_changed, 2)
        ended = _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.ended"
            and message.get("subscription_id") == fenced["subscription_id"],
        )
        assert ended["reason"] == "generation_changed"
        assert control.audit.subscriber_count == 0

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "control-slot-2-core-1",
                "channel": "control_applied",
                "expected_generation": 2,
                "options": {},
            }
        )
        slot_two = _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.accepted"
            and message.get("request_id") == "control-slot-2-core-1",
        )
        assert slot_two["channel"] == "control_applied"
        assert control.audit.subscriber_count == 1
        control.audit.publish_applied_frame(_frame(19, generation=1))
        slot_two_snapshot = _receive_until(
            websocket,
            lambda message: message.get("type") == "stream.snapshot"
            and message.get("stream") == "control_applied"
            and message.get("generation") == 2,
        )
        assert slot_two_snapshot["payload"]["value"]["items"][0]["generation"] == 1
        assert slot_two_snapshot["payload"]["value"]["items"][0]["payload"]["apply_tick"] == 19

        close = client.post("/api/v1/run/close")
        assert close.status_code == 202
        close_id = close.json()["operation_id"]
        for _index in range(200):
            operation = client.get(f"/api/v1/operations/{close_id}").json()
            if operation["state"] == "succeeded":
                break
            time.sleep(0.005)
        else:
            raise AssertionError("close did not complete")
        terminal = _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.ended"
            and message.get("subscription_id") == slot_two["subscription_id"],
        )
        assert terminal["reason"] == "run_terminal"
        assert control.audit.subscriber_count == 0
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

    assert controller.realtime.sampler_tasks == 0


def test_missing_control_applied_capability_is_protocol_visible_without_dropping_session() -> None:
    fake = FakeApplication()
    api = create_http_app(fake)
    controller = api.state.fastsim_controller
    with TestClient(api, base_url=_ORIGIN) as client, _session(client) as websocket:
        _prepare(client)
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "missing-control-applied",
                "channel": "control_applied",
                "expected_generation": 1,
                "options": {},
            }
        )
        missing = websocket.receive_json()
        assert missing["type"] == "error"
        assert missing["error"]["code"] == "capability_unavailable"
        assert "control_applied" not in controller.realtime._channel_demands
        assert "control_applied" not in controller.realtime._subscribers

        control = _AuditControl()
        fake.control = control
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "recovered-control-applied",
                "channel": "control_applied",
                "expected_generation": 1,
                "options": {},
            }
        )
        recovered = _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.accepted"
            and message.get("request_id") == "recovered-control-applied",
        )
        assert control.audit.subscriber_count == 1
        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.close",
                "request_id": "recovered-control-close",
                "subscription_id": recovered["subscription_id"],
            }
        )
        _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.closed"
            and message.get("request_id") == "recovered-control-close",
        )
        assert control.audit.subscriber_count == 0

        websocket.send_json(
            {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": "session-still-alive",
                "channel": "run",
                "options": {},
            }
        )
        assert _receive_until(
            websocket,
            lambda message: message.get("type") == "subscription.accepted"
            and message.get("request_id") == "session-still-alive",
        )["channel"] == "run"


def test_control_applied_core_demand_is_shared_across_independent_websocket_sessions() -> None:
    fake = FakeApplication()
    control = _AuditControl()
    fake.control = control
    api = create_http_app(fake)
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        with _session(client) as first, _session(client) as second:
            subscriptions: list[tuple[Any, dict[str, Any]]] = []
            for index, websocket in enumerate((first, second), start=1):
                websocket.send_json(
                    {
                        "schema": REALTIME_SCHEMA,
                        "type": "subscription.open",
                        "request_id": f"shared-control-{index}",
                        "channel": "control_applied",
                        "expected_generation": 1,
                        "options": {},
                    }
                )
                accepted = _receive_until(
                    websocket,
                    lambda message, index=index: message.get("type") == "subscription.accepted"
                    and message.get("request_id") == f"shared-control-{index}",
                )
                subscriptions.append((websocket, accepted))
            assert control.audit.subscriber_count == 1
            assert len(control.subscription_arguments) == 1

            for remaining, (websocket, accepted) in zip((1, 0), subscriptions, strict=True):
                websocket.send_json(
                    {
                        "schema": REALTIME_SCHEMA,
                        "type": "subscription.close",
                        "request_id": f"shared-close-{remaining}",
                        "subscription_id": accepted["subscription_id"],
                    }
                )
                _receive_until(
                    websocket,
                    lambda message, remaining=remaining: message.get("type") == "subscription.closed"
                    and message.get("request_id") == f"shared-close-{remaining}",
                )
                assert control.audit.subscriber_count == remaining


def test_control_applied_resume_resets_history_instead_of_replaying_large_reliable_batches() -> None:
    fake = FakeApplication()
    control = _AuditControl()
    fake.control = control
    api = create_http_app(fake)
    controller = api.state.fastsim_controller
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        with _session(client) as websocket:
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": "control-before-resume",
                    "channel": "control_applied",
                    "expected_generation": 1,
                    "options": {},
                }
            )
            original = _receive_until(
                websocket,
                lambda message: message.get("type") == "subscription.accepted"
                and message.get("request_id") == "control-before-resume",
            )
            control.audit.publish_applied_frame(_frame(17))
            first = _receive_until(
                websocket,
                lambda message: message.get("type") == "stream.snapshot"
                and message.get("stream") == "control_applied",
            )
            server_epoch = first["server_epoch"]
            cursor = first["sequence"]
            assert not controller.realtime._history.get("control_applied")
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.close",
                    "request_id": "close-before-resume",
                    "subscription_id": original["subscription_id"],
                }
            )
            _receive_until(
                websocket,
                lambda message: message.get("type") == "subscription.closed"
                and message.get("request_id") == "close-before-resume",
            )
        assert control.audit.subscriber_count == 0

        with _resumed_session(
            client,
            server_epoch=server_epoch,
            cursors={"control_applied": cursor},
        ) as websocket:
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.open",
                    "request_id": "control-after-resume",
                    "channel": "control_applied",
                    "expected_generation": 1,
                    "options": {},
                }
            )
            _receive_until(
                websocket,
                lambda message: message.get("type") == "subscription.accepted"
                and message.get("request_id") == "control-after-resume",
            )
            reset = _receive_until(
                websocket,
                lambda message: message.get("type") == "stream.reset"
                and message.get("stream") == "control_applied",
            )
            assert reset["payload"]["reason"] == "history_unavailable"
            control.audit.publish_applied_frame(_frame(18))
            fresh = _receive_until(
                websocket,
                lambda message: message.get("type") == "stream.snapshot"
                and message.get("stream") == "control_applied",
            )
            assert fresh["payload"]["value"]["items"][0]["payload"]["apply_tick"] == 18
            assert not controller.realtime._history.get("control_applied")
