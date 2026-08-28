from __future__ import annotations

import asyncio
import json
from collections import defaultdict
from typing import Any, cast

import pytest
from conftest import FakeFastSimServer

from fastsim_plugin_tui import realtime as realtime_module
from fastsim_plugin_tui.client import FastSimHttpClient
from fastsim_plugin_tui.config import ClientConfig
from fastsim_plugin_tui.errors import ProtocolFailure
from fastsim_plugin_tui.realtime import CHANNEL_STREAMS, FastSimRealtimeClient


class FakeSocket:
    def __init__(self, *, generation: int = 4, epoch: str = "epoch-1") -> None:
        self.generation = generation
        self.epoch = epoch
        self.incoming: asyncio.Queue[str | BaseException] = asyncio.Queue()
        self.sent: list[dict[str, Any]] = []
        self.closed = False
        self._revision: defaultdict[str, int] = defaultdict(int)
        self._sequence = 0

    async def __aenter__(self) -> FakeSocket:
        return self

    async def __aexit__(self, *_: object) -> None:
        await self.close()

    async def close(self) -> None:
        self.closed = True

    async def send(self, encoded: str) -> None:
        message = json.loads(encoded)
        self.sent.append(message)
        message_type = message["type"]
        if message_type == "session.open":
            await self.push(
                {
                    "schema": "fastsim-realtime/1",
                    "type": "session.accepted",
                    "request_id": message["request_id"],
                    "session_id": "session-1",
                    "server_epoch": self.epoch,
                    "slot_generation": self.generation,
                    "heartbeat": {"interval_s": 10.0, "ack_timeout_s": 2.0, "miss_limit": 2},
                    "limits": {"subscriptions": 32},
                    "resume": {"status": "accepted", "reset_streams": []},
                }
            )
        elif message_type == "subscription.open":
            channel = message["channel"]
            await self.push(
                {
                    "schema": "fastsim-realtime/1",
                    "type": "subscription.accepted",
                    "request_id": message["request_id"],
                    "subscription_id": f"sub-{channel}-{len(self.sent)}",
                    "channel": channel,
                    "streams": list(CHANNEL_STREAMS[channel]),
                    "options": message.get("options", {}),
                }
            )
            for stream in CHANNEL_STREAMS[channel]:
                await self.snapshot(stream, _stream_value(stream, self.generation))
        elif message_type == "subscription.close":
            await self.push(
                {
                    "schema": "fastsim-realtime/1",
                    "type": "subscription.closed",
                    "request_id": message["request_id"],
                    "subscription_id": message["subscription_id"],
                }
            )
        elif message_type == "stream.resync":
            await self.snapshot(message["stream"], _stream_value(message["stream"], self.generation))

    async def recv(self) -> str:
        value = await self.incoming.get()
        if isinstance(value, BaseException):
            raise value
        return value

    async def push(self, value: dict[str, Any]) -> None:
        await self.incoming.put(json.dumps(value))

    async def snapshot(self, stream: str, value: object) -> None:
        self._revision[stream] += 1
        self._sequence += 1
        await self.push(
            {
                "schema": "fastsim-realtime/1",
                "type": "stream.snapshot",
                "server_epoch": self.epoch,
                "stream": stream,
                "sequence": self._sequence,
                "generation": self.generation if stream not in {"run", "metrics", "operation", "log"} else 0,
                "payload": {"revision": self._revision[stream], "value": value},
            }
        )

    async def fail(self) -> None:
        await self.incoming.put(ConnectionError("connection dropped"))


class Connector:
    def __init__(self, *sockets: FakeSocket) -> None:
        self.sockets = list(sockets)
        self.calls: list[tuple[str, dict[str, object]]] = []

    def __call__(self, url: str, **kwargs: object) -> FakeSocket:
        self.calls.append((url, kwargs))
        return self.sockets.pop(0)


def test_realtime_decoder_rejects_non_standard_non_finite_constants() -> None:
    with pytest.raises(ProtocolFailure):
        realtime_module._decode('{"schema":"fastsim-realtime/1","value":NaN}')


def _stream_value(stream: str, generation: int) -> dict[str, object]:
    values: dict[str, dict[str, object]] = {
        "run": {
            "run": {
                "present": True,
                "slot_generation": generation,
                "lifecycle_state": "running",
                "ready": True,
                "allowed_lifecycle_actions": ["pause", "reset", "stop", "close"],
            },
            "launch": {"state": "occupied", "generation": generation},
        },
        "state": {"state": {"generation": 2, "tick": 20, "sim_time_s": 0.3}},
        "scene/scenario": {"scene": {}},
        "scene/catalog": {"entities": [{"entity_id": "objects.block", "kind": "rigid_body"}]},
        "scene/state": {"state": {"generation": 2, "tick": 20}},
        "control_state": {"state": {"queue_depth": 0}},
        "control_applied": {"items": [{"sequence": 1, "run_id": "demo", "tick": 20}]},
        "plugin/status": {"status": {"instances": []}},
        "plugin/event": {"events": [{"sequence": 1, "run_id": "demo", "topic": "ready"}]},
        "operation": {"operations": []},
        "log": {"entries": [{"sequence": 1, "run_id": "demo", "level": "INFO"}]},
        "metrics": {"pid": 42, "cpu_percent": 1.0, "rss_bytes": 4096},
    }
    return values[stream]


async def _wait_until(predicate: Any, *, timeout: float = 1.0) -> None:
    async with asyncio.timeout(timeout):
        while not predicate():
            await asyncio.sleep(0.005)


async def test_realtime_demand_heartbeat_generation_and_delta(monkeypatch: Any, fake_server: FakeFastSimServer) -> None:
    socket = FakeSocket()
    connector = Connector(socket)
    monkeypatch.setattr(realtime_module.websockets, "connect", connector)
    config = ClientConfig(base_url="http://server.test", reconnect_initial_s=0.05, reconnect_max_s=0.1)
    client = FastSimHttpClient(config, transport=fake_server.transport)
    realtime = FastSimRealtimeClient(
        client,
        config,
        discovery={"api_version": "fastsim-http/1"},
        capabilities={"features": {"realtime": {"enabled": True, "protocol": "fastsim-realtime/1"}}},
        slot_generation=4,
    )
    await realtime.start()
    await _wait_until(lambda: "run" in realtime.active_channels and "run" in realtime.latest.streams)
    assert realtime.desired_channels == frozenset({"run"})
    opening = next(message for message in socket.sent if message["type"] == "session.open")
    assert opening["client"]["version"] == "0.1.2"

    await realtime.set_channels({"scene": {"delta": True, "max_hz": 10.0}})
    await _wait_until(lambda: "scene/catalog" in realtime.latest.streams)
    assert realtime.desired_channels == frozenset({"run", "scene"})
    catalog_before = cast(dict[str, Any], realtime.latest.streams["scene/catalog"])
    with pytest.raises(TypeError):
        cast(Any, realtime.latest.streams)["unexpected"] = {}
    catalog_revision = socket._revision["scene/catalog"]
    socket._revision["scene/catalog"] += 1
    socket._sequence += 1
    await socket.push(
        {
            "schema": "fastsim-realtime/1",
            "type": "stream.delta",
            "server_epoch": socket.epoch,
            "stream": "scene/catalog",
            "sequence": socket._sequence,
            "generation": socket.generation,
            "payload": {
                "base_revision": catalog_revision,
                "revision": catalog_revision + 1,
                "patch": [{"op": "replace", "path": "/entities/0/kind", "value": "updated_body"}],
            },
        }
    )
    await _wait_until(
        lambda: cast(dict[str, Any], realtime.latest.streams["scene/catalog"])["entities"][0]["kind"] == "updated_body"
    )
    assert catalog_before["entities"][0]["kind"] == "rigid_body"
    await socket.push(
        {
            "schema": "fastsim-realtime/1",
            "type": "session.heartbeat",
            "nonce": "heartbeat-1",
        }
    )
    await _wait_until(lambda: any(message.get("type") == "session.heartbeat_ack" for message in socket.sent))

    socket.generation = 5
    await socket.push(
        {
            "schema": "fastsim-realtime/1",
            "type": "generation.changed",
            "payload": {"generation": 5},
        }
    )
    await _wait_until(lambda: realtime.latest.slot_generation == 5)
    await _wait_until(
        lambda: any(
            message.get("type") == "subscription.open"
            and message.get("channel") == "scene"
            and message.get("expected_generation") == 5
            for message in socket.sent
        )
    )
    await realtime.set_channels({"log": {"delta": False, "max_hz": 4.0}})
    await _wait_until(
        lambda: (
            any(message.get("type") == "subscription.close" for message in socket.sent)
            and "scene" not in realtime.active_channels
        )
    )
    await realtime.stop()
    await client.close()
    assert socket.closed is True


async def test_realtime_reconnect_resumes_cursors(monkeypatch: Any, fake_server: FakeFastSimServer) -> None:
    first = FakeSocket()
    second = FakeSocket()
    connector = Connector(first, second)
    monkeypatch.setattr(realtime_module.websockets, "connect", connector)
    config = ClientConfig(base_url="http://server.test", reconnect_initial_s=0.05, reconnect_max_s=0.1)
    client = FastSimHttpClient(config, transport=fake_server.transport)
    realtime = FastSimRealtimeClient(
        client,
        config,
        discovery={"api_version": "fastsim-http/1"},
        capabilities={"features": {"realtime": {"enabled": True, "protocol": "fastsim-realtime/1"}}},
        slot_generation=4,
    )
    await realtime.start()
    await _wait_until(lambda: "run" in realtime.latest.streams)
    await first.fail()
    await _wait_until(lambda: len(connector.calls) == 2)
    await _wait_until(lambda: realtime.latest.connection_state == "connected")
    opening = next(message for message in second.sent if message["type"] == "session.open")
    assert opening["resume"]["server_epoch"] == "epoch-1"
    assert opening["resume"]["cursors"]["run"] > 0
    assert fake_server.counts[("POST", "/api/v1/realtime/tickets")] == 2
    await realtime.stop()
    await client.close()
