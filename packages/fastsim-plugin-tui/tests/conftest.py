from __future__ import annotations

import json
from collections import Counter
from io import BytesIO
from typing import Any
from uuid import UUID

import httpx
import pytest
from PIL import Image


class FakeFastSimServer:
    def __init__(self) -> None:
        self.requests: list[httpx.Request] = []
        self.counts: Counter[tuple[str, str]] = Counter()
        self.tick = 18
        self.lifecycle = "running"
        self.event_sequence = 1
        self.transport = httpx.MockTransport(self.handle)
        image = Image.new("RGB", (2, 2))
        image.putdata([(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255)])
        encoded = BytesIO()
        image.save(encoded, format="JPEG", quality=95)
        self.jpeg = encoded.getvalue()

    async def handle(self, request: httpx.Request) -> httpx.Response:
        self.requests.append(request)
        key = request.method, request.url.path
        self.counts[key] += 1
        path = request.url.path
        if path == "/api/v1":
            return self.json({"api_version": "fastsim-http/1", "limits": {"json_response_bytes": 2_000_000}})
        if path == "/api/v1/capabilities":
            return self.json(
                {
                    "api_version": "fastsim-http/1",
                    "reads": {
                        "state": True,
                        "control_state": True,
                        "plugin_status": True,
                        "plugin_events": True,
                        "scene": True,
                        "camera_rgb24": True,
                        "camera_jpeg": True,
                    },
                    "writes": {"control": True, "configuration": True},
                    "lifecycle": {
                        "prepare": True,
                        "start": True,
                        "pause": True,
                        "resume": True,
                        "step": True,
                        "reset": True,
                        "stop": True,
                        "close": True,
                    },
                    "features": {
                        "realtime": {
                            "enabled": True,
                            "protocol": "fastsim-realtime/1",
                            "websocket_endpoint": "/api/v1/realtime",
                        }
                    },
                }
            )
        if path == "/api/v1/launch":
            return self.json({"state": "occupied", "slot_generation": 4, "roots": ["demos"]})
        if request.method == "POST" and path == "/api/v1/realtime/tickets":
            assert request.headers["Origin"] == "http://server.test"
            assert request.headers["Sec-Fetch-Site"] == "same-origin"
            assert request.headers["Sec-Fetch-Mode"] == "cors"
            assert request.headers["Sec-Fetch-Dest"] == "empty"
            payload = json.loads(request.content)
            return self.json(
                {
                    "schema": "fastsim-realtime-ticket/1",
                    "ticket": f"ticket-{payload['client_id']}",
                    "expires_in_s": 30,
                    "websocket_endpoint": "/api/v1/realtime",
                },
                status=201,
            )
        if path == "/health/live":
            return self.json({"status": "live"})
        if path == "/health/ready":
            return self.json({"status": "ready", "application_opened": True, "accepting_work": True})
        if path == "/api/v1/run":
            allowed_actions = (
                ["resume", "step", "reset", "stop", "close"]
                if self.lifecycle == "paused"
                else ["pause", "reset", "stop", "close"]
            )
            return self.json(
                {
                    "present": True,
                    "slot_generation": 4,
                    "lifecycle_state": self.lifecycle,
                    "ready": True,
                    "application_opened": True,
                    "accepting_work": True,
                    "run_id": "demo",
                    "allowed_lifecycle_actions": allowed_actions,
                }
            )
        if path == "/api/v1/state":
            self.tick += 1
            return self.json(
                {
                    "state": {
                        "generation": 2,
                        "tick": self.tick,
                        "sim_time_s": self.tick / 60,
                        "values": {
                            "robots.droid.joint_position": [0.1, -0.2],
                            "objects.block.pose": [0.0, 0.0, 0.5],
                        },
                    }
                }
            )
        if path == "/api/v1/control/state":
            return self.json({"state": {"active": None, "queue_depth": 0}})
        if path == "/api/v1/control/targets":
            return self.json(
                {
                    "targets": [
                        {
                            "entity_id": "robots.droid",
                            "resource_group": "arm",
                            "controller_ids": ["joint.passthrough@1"],
                            "command_space_ids": ["joint.position@1"],
                        }
                    ]
                }
            )
        if path == "/api/v1/metrics/process":
            return self.json(
                {
                    "schema": "fastsim-process-metrics/1",
                    "pid": 42,
                    "cpu_percent": 5.0,
                    "rss_bytes": 4096,
                    "gpu_memory_bytes": None,
                    "sampled_at": "2026-08-27T00:00:00Z",
                }
            )
        if path == "/api/v1/logs":
            return self.json({"entries": [], "next_after_sequence": 0, "has_more": False})
        if path == "/api/v1/plugins/status":
            return self.json(
                {
                    "status": {
                        "state": "started",
                        "instances": [{"instance": "record", "use": "plugin://fastsim/record", "state": "running"}],
                    }
                }
            )
        if path == "/api/v1/plugins/events":
            after = int(request.url.params.get("after_sequence", "0"))
            events = []
            if after < self.event_sequence:
                events.append(
                    {
                        "sequence": self.event_sequence,
                        "instance": "record",
                        "topic": "record.ready",
                        "payload": {"path": "episode.fsr"},
                    }
                )
            return self.json(
                {
                    "events": events,
                    "after_sequence": after,
                    "next_after_sequence": self.event_sequence if events else after,
                    "limit": 100,
                    "has_more": False,
                }
            )
        if path == "/api/v1/operations":
            return self.json(
                {
                    "operations": [
                        {
                            "operation_id": "00000000-0000-0000-0000-000000000001",
                            "kind": "control.joint_path",
                            "state": "succeeded",
                            "created_at": "2026-08-26T00:00:00Z",
                            "result": {"status": "complete"},
                        }
                    ]
                }
            )
        if path.startswith("/api/v1/operations/") and request.method == "GET":
            return self.json(
                {
                    "operation_id": path.rsplit("/", 1)[-1],
                    "kind": "control.joint_path",
                    "state": "succeeded",
                    "progress": 1.0,
                }
            )
        if path == "/api/v1/scene/catalog":
            return self.json(
                {
                    "entities": [
                        {"entity_id": "robots.droid", "kind": "articulation", "enabled": True},
                        {"entity_id": "objects.block", "kind": "rigid_body", "enabled": True},
                        {"entity_id": "sensors.front", "kind": "camera", "enabled": True},
                    ],
                    "total": 3,
                }
            )
        if path == "/api/v1/scene/state":
            return self.json(
                {
                    "state": {
                        "generation": 2,
                        "tick": self.tick,
                        "robots.droid.joint_position": [0.1, -0.2],
                        "objects.block.pose": [0.0, 0.0, 0.5],
                    }
                }
            )
        if path == "/api/v1/cameras/sensors.front/rgb":
            return httpx.Response(
                200,
                content=bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]),
                headers={
                    "Content-Type": "application/vnd.fastsim.rgb24",
                    "X-FastSim-Entity-Id": "sensors.front",
                    "X-FastSim-Width": "2",
                    "X-FastSim-Height": "2",
                    "X-FastSim-Generation": "2",
                    "X-FastSim-Tick": str(self.tick),
                    "X-FastSim-Sim-Time-S": "0.3",
                },
            )
        if path == "/api/v1/cameras/sensors.front/jpeg":
            return httpx.Response(
                200,
                content=self.jpeg,
                headers={
                    "Content-Type": "image/jpeg",
                    "X-FastSim-Entity-Id": "sensors.front",
                    "X-FastSim-Width": "2",
                    "X-FastSim-Height": "2",
                    "X-FastSim-Generation": "2",
                    "X-FastSim-Tick": str(self.tick),
                    "X-FastSim-Sim-Time-S": "0.3",
                },
            )
        if request.method == "POST" and path == "/api/v1/run/launch":
            assert UUID(request.headers["Idempotency-Key"].removeprefix("tui-"))
            return self.operation("run.launch")
        if request.method == "POST" and path.startswith("/api/v1/run/"):
            assert request.headers["X-FastSim-Slot-Generation"] == "4"
            action = path.rsplit("/", 1)[-1]
            if action == "pause":
                self.lifecycle = "paused"
            elif action == "resume":
                self.lifecycle = "running"
            return self.operation(f"lifecycle.{action}")
        if request.method == "POST" and path == "/api/v1/control/joint-paths":
            assert UUID(request.headers["Idempotency-Key"].removeprefix("tui-"))
            assert request.headers["X-FastSim-Slot-Generation"] == "4"
            return self.operation("control.joint_path")
        if request.method == "POST" and path == "/api/v1/control/tracks":
            assert UUID(request.headers["Idempotency-Key"].removeprefix("tui-"))
            assert request.headers["X-FastSim-Slot-Generation"] == "4"
            return self.operation("control.tracks")
        if request.method == "DELETE" and path.startswith("/api/v1/operations/"):
            return self.json(
                {
                    "operation_id": path.rsplit("/", 1)[-1],
                    "kind": "control.joint_path",
                    "state": "cancelled",
                }
            )
        return self.json(
            {
                "schema": "fastsim-http-error/1",
                "request_id": "req-test",
                "error": {"code": "not_found", "message": f"unknown endpoint {path}", "retryable": False},
            },
            status=404,
        )

    @staticmethod
    def json(value: dict[str, Any], *, status: int = 200) -> httpx.Response:
        return httpx.Response(status, content=json.dumps(value).encode(), headers={"Content-Type": "application/json"})

    def operation(self, kind: str) -> httpx.Response:
        return self.json(
            {
                "operation_id": "00000000-0000-0000-0000-000000000002",
                "kind": kind,
                "state": "queued",
                "duplicate": False,
            },
            status=202,
        )


@pytest.fixture
def fake_server() -> FakeFastSimServer:
    return FakeFastSimServer()
