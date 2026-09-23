from __future__ import annotations

import asyncio
import hashlib
import io
import json
import re
import struct
import zlib
from pathlib import Path
from types import MappingProxyType, SimpleNamespace
from typing import Any

import httpx
import numpy as np
import pytest
from fastsim.api import (
    KinematicsSolveError,
    KinematicsSolveErrorCode,
    SceneCommandError,
    SceneCommandErrorCode,
    SceneCommandKind,
    SceneCommandResult,
    SceneCommandStatus,
)
from fastsim_kinematics_solver_spi import (
    CollisionMode,
    IKSolution,
    IKSolveResponse,
    JointState,
    JointType,
    KinematicsSolverDescriptor,
    Pose,
    SolveStatus,
)

from fastsim_plugin_server import RgbFrame, ServerSettings, create_http_app
from fastsim_plugin_server.application import ApiError, _json_response
from fastsim_plugin_server.codecs import MAX_PORTABLE_JSON_BYTES, MAX_PORTABLE_STRING_BYTES
from fastsim_plugin_server.contract import (
    DeformableFrame,
    ParticleFluidFrame,
    normalize_browser_origin,
    normalize_trusted_host,
)
from fastsim_plugin_server.gateway import _CORS_EXPOSE_HEADERS, _cors_response_sender
from fastsim_plugin_server.operations import OperationContext, OperationRegistry, request_fingerprint


class FakeOperation:
    def __init__(
        self,
        operation_id: str,
        *,
        held: bool,
        release_started: asyncio.Event | None = None,
        release_hold: asyncio.Event | None = None,
        trace: list[str] | None = None,
    ) -> None:
        self.operation_id = operation_id
        self.cancel_calls = 0
        self.release_calls = 0
        self.done = asyncio.Event()
        self.release_started = release_started
        self.release_hold = release_hold
        self.trace = trace
        if not held:
            self.done.set()

    async def status(self) -> str:
        return "complete" if self.done.is_set() else "running"

    async def result(self, timeout: float | None = None) -> dict[str, str]:
        if timeout is None:
            await self.done.wait()
        else:
            await asyncio.wait_for(self.done.wait(), timeout)
        return {"status": "complete"}

    async def cancel(self, timeout: float | None = None) -> bool:
        del timeout
        self.cancel_calls += 1
        if self.trace is not None:
            self.trace.append("control.cancel")
        self.done.set()
        return True

    async def release(self) -> bool:
        self.release_calls += 1
        if self.trace is not None:
            self.trace.append("control.release.started")
        if self.release_started is not None:
            self.release_started.set()
        if self.release_hold is not None:
            await self.release_hold.wait()
        if self.trace is not None:
            self.trace.append("control.release.finished")
        return True


class FakeControl:
    def __init__(self) -> None:
        self.calls: list[dict[str, Any]] = []
        self.track_calls: list[dict[str, Any]] = []
        self.operations: list[FakeOperation] = []
        self.hold = False
        self.target_value: object | None = None
        self.state_value: object = {"active": None, "queue_depth": 0}
        self.state_timeouts: list[float | None] = []
        self.operation_factory: Any | None = None

    async def targets(self) -> list[dict[str, object]]:
        if self.target_value is not None:
            return self.target_value  # type: ignore[return-value]
        return [
            {
                "actor": "robots.droid",
                "group": "arm",
                "axes": ["joint1", "joint2"],
                "unit": "rad",
            }
        ]

    async def state(self, timeout: float | None = None) -> object:
        self.state_timeouts.append(timeout)
        return self.state_value

    async def submit_joints(self, **kwargs: Any) -> FakeOperation:
        self.calls.append(kwargs)
        operation = (
            self.operation_factory(f"core-{len(self.calls)}", self.hold)
            if self.operation_factory is not None
            else FakeOperation(f"core-{len(self.calls)}", held=self.hold)
        )
        self.operations.append(operation)
        return operation

    async def submit_tracks(self, tracks: object, **kwargs: Any) -> FakeOperation:
        self.track_calls.append({"tracks": tracks, **kwargs})
        operation = (
            self.operation_factory(f"core-track-{len(self.track_calls)}", self.hold)
            if self.operation_factory is not None
            else FakeOperation(f"core-track-{len(self.track_calls)}", held=self.hold)
        )
        self.operations.append(operation)
        return operation


class FakeScene:
    def __init__(self) -> None:
        self.catalog_value: object | None = None
        self.state_value: object | None = None
        self.catalog_queries: list[object | None] = []
        self.state_queries: list[object | None] = []
        self.command_calls: list[tuple[str, tuple[object, ...], dict[str, object]]] = []
        self.command_error: SceneCommandError | None = None
        self.command_status = SceneCommandStatus.APPLIED
        self.command_error_code: str | None = None
        self.command_message: str | None = None

    async def catalog(self, query: object | None = None) -> list[dict[str, str]]:
        self.catalog_queries.append(query)
        if self.catalog_value is not None:
            return self.catalog_value  # type: ignore[return-value]
        return [{"entity_id": "objects.block", "kind": "rigid_body"}]

    async def state(self, query: object | None = None) -> dict[str, object]:
        self.state_queries.append(query)
        if self.state_value is not None:
            return self.state_value  # type: ignore[return-value]
        return {"generation": 2, "tick": 18, "objects.block.pose": [0.0, 0.0, 0.5]}

    async def set_pose(self, entity_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("set_pose", SceneCommandKind.SET_POSE, entity_id, (), kwargs)

    async def attach(self, entity_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("attach", SceneCommandKind.ATTACH, entity_id, (), kwargs)

    async def detach(self, entity_id: str, attachment_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("detach", SceneCommandKind.DETACH, entity_id, (attachment_id,), kwargs)

    async def begin_drag(self, entity_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("begin_drag", SceneCommandKind.DRAG_BEGIN, entity_id, (), kwargs)

    async def update_drag(self, entity_id: str, drag_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("update_drag", SceneCommandKind.DRAG_UPDATE, entity_id, (drag_id,), kwargs)

    async def end_drag(self, entity_id: str, drag_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("end_drag", SceneCommandKind.DRAG_END, entity_id, (drag_id,), kwargs)

    async def cancel_drag(self, entity_id: str, drag_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command("cancel_drag", SceneCommandKind.DRAG_CANCEL, entity_id, (drag_id,), kwargs)

    def _command(
        self,
        name: str,
        kind: SceneCommandKind,
        entity_id: str,
        args: tuple[object, ...],
        kwargs: dict[str, object],
    ) -> SceneCommandResult:
        self.command_calls.append((name, args, dict(kwargs)))
        if self.command_error is not None:
            raise self.command_error
        command_id = kwargs.get("command_id")
        effective_command_id = (
            command_id if isinstance(command_id, str) else f"scene-generated-{len(self.command_calls)}"
        )
        generation = kwargs.get("generation")
        effective_generation = generation if type(generation) is int else 2
        drag_id = kwargs.get("drag_id")
        if kind in {
            SceneCommandKind.DRAG_BEGIN,
            SceneCommandKind.DRAG_UPDATE,
            SceneCommandKind.DRAG_END,
            SceneCommandKind.DRAG_CANCEL,
        } and not isinstance(drag_id, str):
            drag_id = args[0] if args else f"drag-{effective_command_id}"
        attachment_id = kwargs.get("attachment_id")
        if kind is SceneCommandKind.ATTACH and not isinstance(attachment_id, str):
            attachment_id = f"attachment-{effective_command_id}"
        elif kind is SceneCommandKind.DETACH:
            attachment_id = args[0]
        return SceneCommandResult(
            command_id=effective_command_id,
            entity_id=entity_id,
            kind=kind,
            status=self.command_status,
            run_id="demo",
            generation=effective_generation,
            scene_sequence=len(self.command_calls),
            sim_tick=18,
            sim_time_s=0.3,
            drag_id=drag_id if isinstance(drag_id, str) else None,
            attachment_id=attachment_id if isinstance(attachment_id, str) else None,
            error_code=self.command_error_code,
            message=self.command_message,
        )


class FakeFrames:
    def __init__(self) -> None:
        self.catalog_value: object | None = None
        self.transform_value: object | None = None
        self.catalog_queries: list[object | None] = []
        self.transform_calls: list[tuple[str, str, int | None]] = []

    async def catalog(self, query: object | None = None) -> list[str]:
        self.catalog_queries.append(query)
        if self.catalog_value is not None:
            return self.catalog_value  # type: ignore[return-value]
        return ["world", "robots.droid.ee"]

    async def transform(
        self,
        source: str,
        target: str,
        *,
        generation: int | None = None,
    ) -> dict[str, object]:
        self.transform_calls.append((source, target, generation))
        if self.transform_value is not None:
            return self.transform_value  # type: ignore[return-value]
        return {"source": source, "target": target, "xyz": [0.0, 0.0, 1.0]}


class FakeGeometryLease:
    def __init__(self, descriptor: object, payload: bytes) -> None:
        self._descriptor = descriptor
        self._payload = payload
        self.descriptor_calls = 0
        self.read_calls: list[tuple[int, int]] = []
        self.close_calls = 0

    async def descriptor(self) -> object:
        self.descriptor_calls += 1
        return self._descriptor

    async def read(self, offset: int, length: int) -> bytes:
        self.read_calls.append((offset, length))
        return self._payload[offset : offset + length]

    async def close(self) -> bool:
        self.close_calls += 1
        return True


class FakeGeometry:
    def __init__(self) -> None:
        self.capabilities_value: object = {"representations": ["triangle_mesh"]}
        self.catalog_value: object = {"entries": []}
        self.transforms_value: object = {"transforms": []}
        self.catalog_queries: list[object | None] = []
        self.transform_queries: list[object | None] = []
        self.resolve_calls: list[tuple[str, object | None]] = []
        self.leases: list[FakeGeometryLease] = []
        self.descriptor: object | None = None
        self.payload = b""

    async def capabilities(self) -> object:
        return self.capabilities_value

    async def catalog(self, query: object | None = None) -> object:
        self.catalog_queries.append(query)
        return self.catalog_value

    async def transforms(self, query: object | None = None) -> object:
        self.transform_queries.append(query)
        return self.transforms_value

    async def resolve(self, geometry_id: str, representation: object | None = None) -> FakeGeometryLease:
        self.resolve_calls.append((geometry_id, representation))
        assert self.descriptor is not None
        lease = FakeGeometryLease(self.descriptor, self.payload)
        self.leases.append(lease)
        return lease


class FakeKinematics:
    def __init__(self) -> None:
        self.calls: list[dict[str, object]] = []
        self.error: KinematicsSolveError | None = None
        self.descriptor_value = KinematicsSolverDescriptor(
            solver_id="kinematics-solver://fastsim/test",
            solver_version="1.0.0",
            model_formats=("urdf",),
            joint_types=(JointType.REVOLUTE,),
            collision_modes=(CollisionMode.NONE,),
            supports_virtual_joints=False,
            supports_multi_arm_chains=True,
            supports_closed_chains=False,
            supports_multiple_solutions=False,
            supports_warm_start=True,
            supports_fk_diagnostics=False,
            cooperative_cancellation=True,
            algorithms=("test-dls",),
            distribution="fastsim-test-kinematics",
            distribution_version="1.0.0",
            entry_point_name="kinematics-solver://fastsim/test",
            entry_point_value="tests:factory",
        )

    async def descriptor(self) -> KinematicsSolverDescriptor:
        if self.error is not None:
            raise self.error
        return self.descriptor_value

    async def solve(self, robot: str, base_frame: str, tip_frame: str, **kwargs: object) -> IKSolveResponse:
        self.calls.append(
            {"robot": robot, "base_frame": base_frame, "tip_frame": tip_frame, **kwargs}
        )
        if self.error is not None:
            raise self.error
        request_id = kwargs.get("request_id")
        target = Pose(
            reference_frame_id=str(kwargs.get("reference_frame") or base_frame),
            xyz_m=tuple(kwargs["xyz_m"]),  # type: ignore[arg-type]
            quat_xyzw=tuple(kwargs["quat_xyzw"]),  # type: ignore[arg-type]
        )
        solution = IKSolution(
            joints=JointState(("joint1", "joint2"), (0.25, -0.5), ("rad", "rad")),
            achieved_pose=target,
            position_residual_m=1.0e-6,
            orientation_residual_rad=2.0e-6,
        )
        return IKSolveResponse(
            request_id=str(request_id or "generated-ik"),
            run_id="demo",
            generation=2,
            robot_entity_id="robots.droid",
            base_frame_id=base_frame,
            tip_frame_id=tip_frame,
            status=SolveStatus.SUCCESS,
            solver_id=self.descriptor_value.solver_id,
            solver_version=self.descriptor_value.solver_version,
            solver_distribution="fastsim-test-kinematics",
            algorithm="test-dls",
            model_digest="a" * 64,
            solutions=(solution,),
            iterations=4,
            elapsed_s=0.002,
            collision_mode=CollisionMode.NONE,
            collision_check_performed=False,
        )


class FakeApplication:
    def __init__(self, *, optional_reads: bool = True) -> None:
        self.control = FakeControl()
        self.calls: list[str] = []
        self.entered = 0
        self.exited = 0
        self.scene = FakeScene() if optional_reads else None
        self.frames = FakeFrames() if optional_reads else None
        self.geometry = FakeGeometry() if optional_reads else None
        self.kinematics = FakeKinematics() if optional_reads else None
        self._optional_reads = optional_reads
        self.state_value: object | None = None
        self.run_info_value: object | None = None
        self.snapshot_value: object = {"run_id": "demo", "state": "ready"}
        self.snapshot_calls = 0
        self.plugin_status_value: object = {"state": "started", "instances": []}
        self.plugin_events_value: object = ()
        self.scenario: object = {
            "source": {"use": "scenario://demo/remote"},
            "scene": {"objects": {"cube": {"enabled": True}}},
            "behavior": {"steps": [{"id": "inspect"}]},
            "evaluation": {"metrics": ["success"]},
            "digest": "d" * 64,
        }
        self.authority = "exclusive"
        self.state_started: asyncio.Event | None = None
        self.state_hold: asyncio.Event | None = None
        self.state_error: Exception | None = None
        self.camera_timeouts: list[float | None] = []
        self.deformable_timeouts: list[float | None] = []
        self.fluid_timeouts: list[float | None] = []
        self.lifecycle_hold: asyncio.Event | None = None
        self.lifecycle_started: asyncio.Event | None = None
        self.lifecycle_errors: dict[str, list[BaseException]] = {}
        self.trace: list[str] = []
        self.enter_error: Exception | None = None

    async def __aenter__(self) -> FakeApplication:
        self.entered += 1
        if self.enter_error is not None:
            raise self.enter_error
        return self

    async def __aexit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.exited += 1

    async def _lifecycle(self, name: str) -> None:
        self.calls.append(name)
        self.trace.append(f"lifecycle.{name}.started")
        if self.lifecycle_started is not None:
            self.lifecycle_started.set()
        if self.lifecycle_hold is not None:
            await self.lifecycle_hold.wait()
        failures = self.lifecycle_errors.get(name)
        if failures:
            raise failures.pop(0)
        self.trace.append(f"lifecycle.{name}.finished")

    async def prepare(self) -> None:
        await self._lifecycle("prepare")

    async def start(self) -> None:
        await self._lifecycle("start")

    async def pause(self) -> None:
        await self._lifecycle("pause")

    async def resume(self) -> None:
        await self._lifecycle("resume")

    async def single_step(self) -> None:
        await self._lifecycle("single_step")

    async def reset(self) -> None:
        await self._lifecycle("reset")

    async def stop(self) -> None:
        await self._lifecycle("stop")

    async def state(self) -> dict[str, object]:
        if self.state_started is not None:
            self.state_started.set()
        if self.state_hold is not None:
            await self.state_hold.wait()
        if self.state_error is not None:
            raise self.state_error
        if self.state_value is not None:
            return self.state_value  # type: ignore[return-value]
        return {
            "generation": 2,
            "tick": 18,
            "values": {"robots.droid.joint_position": [0.1, -0.2]},
        }

    async def run_info(self) -> dict[str, object]:
        if self.run_info_value is not None:
            return self.run_info_value  # type: ignore[return-value]
        return {"run_id": "demo", "plan_digest": "sha256:abc", "private": "not exposed"}

    async def snapshot(self) -> object:
        self.snapshot_calls += 1
        return self.snapshot_value

    async def plugin_status(self) -> object:
        return self.plugin_status_value

    async def plugin_events(self) -> object:
        return self.plugin_events_value

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> RgbFrame:
        if not self._optional_reads:
            raise AssertionError("should not be called")
        assert entity_id == "sensors.front"
        self.camera_timeouts.append(timeout)
        return RgbFrame(bytes(range(12)), width=2, height=2, generation=2, tick=18)

    async def particle_fluid(
        self,
        entity_id: str,
        timeout: float | None = None,
    ) -> ParticleFluidFrame:
        if not self._optional_reads:
            raise AssertionError("should not be called")
        assert entity_id == "fluids.water"
        self.fluid_timeouts.append(timeout)
        values = (0.0, 0.1, 0.2, 1.0, 1.1, 1.2, 0.3, 0.4, 0.5, 1.3, 1.4, 1.5)
        return ParticleFluidFrame(
            struct.pack("<12d", *values),
            particle_count=2,
            generation=2,
            tick=18,
            sim_time_s=0.3,
        )

    async def deformable(
        self,
        entity_id: str,
        timeout: float | None = None,
    ) -> DeformableFrame:
        if not self._optional_reads:
            raise AssertionError("should not be called")
        assert entity_id == "deformables.cloth"
        self.deformable_timeouts.append(timeout)
        values = (0.0, 0.1, 1.0, 0.2, 0.3, 1.0, 0.0, 0.0, -0.1, 0.0, 0.0, -0.2)
        return DeformableFrame(
            struct.pack("<12d", *values),
            node_count=2,
            generation=2,
            tick=18,
            sim_time_s=0.3,
        )


@pytest.fixture
def fake() -> FakeApplication:
    return FakeApplication()


@pytest.fixture
def api(fake: FakeApplication):
    return create_http_app(fake)


async def _client(
    api: Any,
    *,
    headers: dict[str, str] | None = None,
    base_url: str = "http://127.0.0.1",
):
    return httpx.AsyncClient(
        transport=httpx.ASGITransport(app=api),
        base_url=base_url,
        headers=headers,
    )


async def _poll_terminal(client: httpx.AsyncClient, operation_id: str) -> dict[str, object]:
    deadline = asyncio.get_running_loop().time() + 2.0
    while asyncio.get_running_loop().time() < deadline:
        response = await client.get(f"/api/v1/operations/{operation_id}")
        assert response.status_code == 200
        payload = response.json()
        if payload["state"] in {"succeeded", "failed", "cancelled"}:
            return payload
        await asyncio.sleep(0.005)
    raise AssertionError("operation did not become terminal")


async def _prepare_run(client: httpx.AsyncClient) -> None:
    response = await client.post("/api/v1/run/prepare")
    assert response.status_code == 202
    terminal = await _poll_terminal(client, response.json()["operation_id"])
    assert terminal["state"] == "succeeded"


async def _start_run(client: httpx.AsyncClient) -> None:
    await _prepare_run(client)
    response = await client.post("/api/v1/run/start")
    assert response.status_code == 202
    terminal = await _poll_terminal(client, response.json()["operation_id"])
    assert terminal["state"] == "succeeded"


def _joint_request(*, timeout_s: float = 5.0) -> dict[str, object]:
    return {
        "actor": "robots.droid",
        "group": "arm",
        "path": [[0.0, -0.4], [0.2, -0.2]],
        "dt": 1.0 / 60.0,
        "preempt": False,
        "timeout_s": timeout_s,
    }


@pytest.mark.asyncio
async def test_lifecycle_state_targets_and_run_info(api: Any, fake: FakeApplication) -> None:
    async with api.router.lifespan_context(api), await _client(api) as client:
        assert (await client.get("/health/live")).status_code == 200
        readiness = await client.get("/health/ready")
        assert readiness.status_code == 200
        assert readiness.json() == {
            "status": "ready",
            "application_opened": False,
            "accepting_work": True,
        }
        discovery = (await client.get("/api/v1")).json()
        assert discovery["api_version"] == "fastsim-http/1"
        assert discovery["control_idempotency_key_required"] is True
        assert discovery["lifecycle_idempotency_key_required"] is False
        assert discovery["limits"]["application_open_timeout_seconds"] == 120.0
        assert (await client.get(discovery["openapi"])).status_code == 200
        assert (await client.get(discovery["docs"])).status_code == 200
        assert fake.entered == 0
        run = (await client.get("/api/v1/run")).json()
        assert run == {
            "api_version": "fastsim-http/1",
            "present": True,
            "slot_generation": 1,
            "lifecycle_state": "open",
            "ready": False,
            "application_opened": False,
            "accepting_work": True,
            "allowed_lifecycle_actions": ["prepare", "close"],
        }
        assert "private" not in run
        assert (await client.get("/health/ready")).json() == {
            "status": "ready",
            "application_opened": False,
            "accepting_work": True,
        }

        response = await client.post("/api/v1/run/prepare")
        assert response.status_code == 202
        assert response.headers["location"].startswith("/api/v1/operations/")
        result = await _poll_terminal(client, response.json()["operation_id"])
        assert result["state"] == "succeeded"
        assert fake.calls == ["prepare"]
        run = (await client.get("/api/v1/run")).json()
        assert run["run_id"] == "demo"
        assert run["plan_digest"] == "sha256:abc"

        response = await client.post("/api/v1/run/start")
        await _poll_terminal(client, response.json()["operation_id"])
        response = await client.post("/api/v1/run/pause")
        await _poll_terminal(client, response.json()["operation_id"])
        response = await client.post("/api/v1/run/step", json={"count": 3})
        await _poll_terminal(client, response.json()["operation_id"])
        assert fake.calls.count("single_step") == 3

        targets = (await client.get("/api/v1/control/targets")).json()["targets"]
        assert targets[0]["actor"] == "robots.droid"
        state = (await client.get("/api/v1/state")).json()["state"]
        assert state["tick"] == 18
    assert fake.entered == 1
    assert fake.exited == 1
    assert fake.calls[-1] == "stop"


@pytest.mark.asyncio
async def test_invalid_lifecycle_transitions_fail_fast_with_current_allowed_actions(
    fake: FakeApplication,
) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        started = await client.post("/api/v1/run/start")
        assert (await _poll_terminal(client, started.json()["operation_id"]))["state"] == "succeeded"
        running = (await client.get("/api/v1/run")).json()
        assert running["allowed_lifecycle_actions"] == ["pause", "reset", "stop", "close"]

        before = (await client.get("/api/v1/operations")).json()["total"]
        began = asyncio.get_running_loop().time()
        invalid_step = await client.post("/api/v1/run/step")
        assert asyncio.get_running_loop().time() - began < 0.2
        assert invalid_step.status_code == 409
        assert invalid_step.json()["error"] == {
            "code": "lifecycle_action_invalid",
            "message": "lifecycle action 'step' is not allowed while the Run state is 'running'",
            "retryable": False,
            "choices": ["pause", "reset", "stop", "close"],
            "details": {
                "current_state": "running",
                "allowed_actions": ["pause", "reset", "stop", "close"],
            },
        }
        assert (await client.get("/api/v1/operations")).json()["total"] == before

        paused = await client.post("/api/v1/run/pause")
        assert (await _poll_terminal(client, paused.json()["operation_id"]))["state"] == "succeeded"
        invalid_pause = await client.post("/api/v1/run/pause")
        assert invalid_pause.status_code == 409
        assert invalid_pause.json()["error"]["details"] == {
            "current_state": "paused",
            "allowed_actions": ["resume", "step", "reset", "stop", "close"],
        }


@pytest.mark.asyncio
async def test_liveness_never_opens_the_application_and_failed_open_stays_not_ready(
    fake: FakeApplication,
) -> None:
    fake.enter_error = RuntimeError("private simulator startup failure")
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        for _index in range(3):
            assert (await client.get("/health/live")).json() == {"status": "live"}
        assert fake.entered == 0
        readiness = await client.get("/health/ready")
        assert readiness.status_code == 200
        assert readiness.json() == {
            "status": "ready",
            "application_opened": False,
            "accepting_work": True,
        }
        assert fake.entered == 0

        cold_read = await client.get("/api/v1/state")
        assert cold_read.status_code == 503
        assert cold_read.json()["error"]["code"] == "data_plane_unavailable"
        assert fake.entered == 0

        failed = await client.post("/api/v1/run/prepare")
        assert failed.status_code == 503
        assert failed.json()["error"]["code"] == "application_not_ready"
        assert "private" not in failed.text
        assert fake.entered == 1
        assert (await client.get("/health/ready")).status_code == 503
        assert (await client.get("/health/live")).status_code == 200
    assert fake.exited == 0
    assert fake.calls == []


@pytest.mark.asyncio
async def test_prepare_bounds_lazy_application_startup_with_the_open_deadline() -> None:
    class HangingApplication(FakeApplication):
        def __init__(self) -> None:
            super().__init__()
            self.open_started = asyncio.Event()
            self.open_cancelled = asyncio.Event()

        async def __aenter__(self) -> FakeApplication:
            self.entered += 1
            self.open_started.set()
            try:
                await asyncio.Event().wait()
            finally:
                self.open_cancelled.set()
            raise AssertionError("unreachable")

    fake = HangingApplication()
    api = create_http_app(fake, settings=ServerSettings(application_open_timeout_s=0.1))
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await asyncio.wait_for(client.post("/api/v1/run/prepare"), 0.5)
        assert response.status_code == 504
        assert response.json()["error"]["code"] == "application_open_timeout"
        await asyncio.wait_for(fake.open_started.wait(), 0.1)
        await asyncio.wait_for(fake.open_cancelled.wait(), 0.1)
        assert fake.entered == 1
        assert (await client.get("/health/ready")).status_code == 503


@pytest.mark.asyncio
async def test_never_returning_application_open_has_a_server_deadline_and_clean_shutdown() -> None:
    class NeverOpeningApplication(FakeApplication):
        def __init__(self) -> None:
            super().__init__()
            self.open_started = asyncio.Event()
            self.open_cancelled = asyncio.Event()

        async def __aenter__(self) -> FakeApplication:
            self.entered += 1
            self.open_started.set()
            try:
                await asyncio.Event().wait()
            finally:
                self.open_cancelled.set()
            raise AssertionError("unreachable")

    fake = NeverOpeningApplication()
    api = create_http_app(
        fake,
        settings=ServerSettings(application_open_timeout_s=0.1, shutdown_timeout_s=0.1),
    )

    async def exercise() -> None:
        async with api.router.lifespan_context(api), await _client(api) as client:
            started_at = asyncio.get_running_loop().time()
            response = await client.post("/api/v1/run/prepare")
            elapsed = asyncio.get_running_loop().time() - started_at
            assert response.status_code == 504
            assert response.json()["error"]["code"] == "application_open_timeout"
            assert elapsed < 0.5
            await asyncio.wait_for(fake.open_started.wait(), 0.1)
            await asyncio.wait_for(fake.open_cancelled.wait(), 0.1)

            history = await client.get("/api/v1/operations")
            assert history.status_code == 200
            assert history.json()["total"] == 0
            assert (await client.get("/health/live")).status_code == 200
            readiness = await client.get("/health/ready")
            assert readiness.status_code == 503
            assert readiness.json()["application_opened"] is False

    await asyncio.wait_for(exercise(), 1.0)
    assert fake.calls == []
    assert fake.exited == 0


@pytest.mark.asyncio
async def test_application_open_timeout_can_be_retried_successfully() -> None:
    class OpensOnRetryApplication(FakeApplication):
        async def __aenter__(self) -> FakeApplication:
            self.entered += 1
            if self.entered == 1:
                await asyncio.Event().wait()
            return self

    fake = OpensOnRetryApplication()
    api = create_http_app(fake, settings=ServerSettings(application_open_timeout_s=0.1))
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post("/api/v1/run/prepare")
        assert first.status_code == 504
        assert first.json()["error"]["code"] == "application_open_timeout"

        retry = await client.post("/api/v1/run/prepare")
        assert retry.status_code == 202
        assert (await _poll_terminal(client, retry.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/health/ready")).status_code == 200

    assert fake.entered == 2


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "route",
    (
        "/api/v1/run/snapshot",
        "/api/v1/state",
        "/api/v1/control/targets",
        "/api/v1/control/state",
        "/api/v1/plugins/status",
        "/api/v1/plugins/model/status",
        "/api/v1/plugins/events",
        "/api/v1/cameras/sensors.front/rgb",
        "/api/v1/cameras/sensors.front/png",
        "/api/v1/cameras/sensors.front/jpeg",
        "/api/v1/fluids/fluids.water/particles",
        "/api/v1/deformables/deformables.cloth/nodes",
        "/api/v1/scene/catalog",
        "/api/v1/scene/state",
        "/api/v1/frames/catalog",
        "/api/v1/frames/transform?source=world&target=robots.droid.ee",
        "/api/v1/geometry/capabilities",
        "/api/v1/geometry/catalog",
        "/api/v1/geometry/transforms",
        "/api/v1/geometry/resources/objects/cube/collision",
    ),
)
async def test_data_plane_reads_fail_fast_without_opening_a_cold_run(route: str) -> None:
    fake = FakeApplication()
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await asyncio.wait_for(client.get(route), 0.2)

        assert response.status_code == 503
        assert response.json()["error"] == {
            "code": "data_plane_unavailable",
            "message": "data-plane reads require a stable prepared, running, or paused Run",
            "retryable": True,
        }
        assert fake.entered == 0
        assert fake.calls == []
        assert fake.control.state_timeouts == []
        assert fake.camera_timeouts == []
        assert fake.fluid_timeouts == []
        assert fake.scene is not None
        assert fake.scene.catalog_queries == []
        assert fake.scene.state_queries == []
        assert fake.frames is not None
        assert fake.frames.catalog_queries == []
        assert fake.frames.transform_calls == []
        assert fake.geometry is not None
        assert fake.geometry.resolve_calls == []


@pytest.mark.asyncio
async def test_control_plane_metadata_is_readable_without_opening_a_cold_run() -> None:
    fake = FakeApplication()

    async def forbidden_run_info() -> object:
        raise AssertionError("cold metadata must not enter the Run provider")

    fake.run_info = forbidden_run_info  # type: ignore[method-assign]
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        for route in (
            "/health/live",
            "/health/ready",
            "/api/v1",
            "/api/v1/capabilities",
            "/api/v1/run",
            "/api/v1/scenario",
            "/api/v1/scenario/source",
            "/api/v1/scenario/scene",
            "/api/v1/scenario/behavior",
            "/api/v1/scenario/evaluation",
            "/api/v1/operations",
        ):
            response = await asyncio.wait_for(client.get(route), 0.2)
            assert response.status_code == 200, route

        run = (await client.get("/api/v1/run")).json()
        assert run == {
            "api_version": "fastsim-http/1",
            "present": True,
            "slot_generation": 1,
            "lifecycle_state": "open",
            "ready": False,
            "application_opened": False,
            "accepting_work": True,
            "allowed_lifecycle_actions": ["prepare", "close"],
        }
        assert fake.entered == 0
        assert fake.calls == []


@pytest.mark.asyncio
async def test_data_plane_fails_fast_while_prepare_is_opening_the_application() -> None:
    class OpeningApplication(FakeApplication):
        def __init__(self) -> None:
            super().__init__()
            self.open_started = asyncio.Event()
            self.open_release = asyncio.Event()

        async def __aenter__(self) -> FakeApplication:
            self.entered += 1
            self.open_started.set()
            await self.open_release.wait()
            return self

    fake = OpeningApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        prepare_task = asyncio.create_task(client.post("/api/v1/run/prepare"))
        await asyncio.wait_for(fake.open_started.wait(), 0.2)
        try:
            unavailable = await asyncio.wait_for(client.get("/api/v1/state"), 0.2)
            assert unavailable.status_code == 503
            assert unavailable.json()["error"]["code"] == "data_plane_unavailable"
            assert (await asyncio.wait_for(client.get("/api/v1/run"), 0.2)).status_code == 200
            assert (await asyncio.wait_for(client.get("/api/v1/scenario"), 0.2)).status_code == 200
            assert fake.entered == 1
        finally:
            fake.open_release.set()
        submitted = await asyncio.wait_for(prepare_task, 0.5)
        assert submitted.status_code == 202
        assert (await _poll_terminal(client, submitted.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_data_plane_is_compatible_with_all_stable_states_and_closed_during_transition() -> None:
    fake = FakeApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        assert (await client.get("/api/v1/state")).status_code == 200

        start = await client.post("/api/v1/run/start")
        assert (await _poll_terminal(client, start.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/api/v1/state")).status_code == 200

        fake.lifecycle_started = asyncio.Event()
        fake.lifecycle_hold = asyncio.Event()
        pause = await client.post("/api/v1/run/pause")
        await asyncio.wait_for(fake.lifecycle_started.wait(), 0.2)
        try:
            unavailable = await asyncio.wait_for(client.get("/api/v1/state"), 0.2)
            assert unavailable.status_code == 503
            assert unavailable.json()["error"]["code"] == "data_plane_unavailable"
            run = await asyncio.wait_for(client.get("/api/v1/run"), 0.2)
            assert run.status_code == 200
            assert run.json()["lifecycle_transition"] == "pause"
            assert (await asyncio.wait_for(client.get("/api/v1/capabilities"), 0.2)).status_code == 200
            assert (await asyncio.wait_for(client.get("/api/v1/scenario"), 0.2)).status_code == 200
            assert (await asyncio.wait_for(client.get("/api/v1/operations"), 0.2)).status_code == 200
        finally:
            fake.lifecycle_hold.set()
        assert (await _poll_terminal(client, pause.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/api/v1/state")).status_code == 200

        stop = await client.post("/api/v1/run/stop")
        assert (await _poll_terminal(client, stop.json()["operation_id"]))["state"] == "succeeded"
        terminal = await client.get("/api/v1/state")
        assert terminal.status_code == 503
        assert terminal.json()["error"]["code"] == "data_plane_unavailable"


@pytest.mark.asyncio
async def test_failed_run_rejects_data_plane_without_calling_the_provider() -> None:
    fake = FakeApplication()
    fake.lifecycle_errors["start"] = [RuntimeError("private backend failure")]
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        failed = await client.post("/api/v1/run/start")
        terminal = await _poll_terminal(client, failed.json()["operation_id"])
        assert terminal["state"] == "failed"

        fake.state_error = AssertionError("failed Run provider must not be called")
        unavailable = await asyncio.wait_for(client.get("/api/v1/state"), 0.2)
        assert unavailable.status_code == 503
        assert unavailable.json()["error"]["code"] == "data_plane_unavailable"
        run = await client.get("/api/v1/run")
        assert run.status_code == 200
        assert run.json()["lifecycle_state"] == "failed"


@pytest.mark.asyncio
async def test_run_query_reconciles_async_application_failure_once_without_background_polling() -> None:
    from fastsim.api import ApplicationFailureRecord, ApplicationSnapshot, ApplicationState
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    fake = FakeApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        assert fake.snapshot_calls == 0

        fake.snapshot_value = ApplicationSnapshot(
            run_id="demo",
            plan_digest="a" * 64,
            state=ApplicationState.FAILED,
            runtime=RuntimeSnapshot(
                run_id="demo",
                state=RuntimeState.CLOSED,
                tick=19,
                sim_time_seconds=0.31,
                wall_time_seconds=1.0,
                generation=1,
            ),
            plugins=None,
            failures=(
                ApplicationFailureRecord(
                    operation="runtime.step",
                    error_type="BackendStepError",
                    message="secret at /srv/private/scene.usd?token=do-not-log",
                    fatal=True,
                ),
            ),
            application_thread_id=123,
        )

        run = (await client.get("/api/v1/run")).json()
        assert run["lifecycle_state"] == "failed"
        assert run["ready"] is False
        assert run["accepting_work"] is False
        assert run["allowed_lifecycle_actions"] == ["close"]
        assert fake.snapshot_calls == 1

        repeated = (await client.get("/api/v1/run")).json()
        assert repeated["lifecycle_state"] == "failed"
        assert fake.snapshot_calls == 1

        entries = (await client.get("/api/v1/logs", params={"limit": 500})).json()["entries"]
        failures = [entry for entry in entries if entry["event"] == "runtime.failed"]
        assert len(failures) == 1
        assert failures[0]["source"] == "fastsim.runtime"
        assert failures[0]["message"] == "FastSim application failed during 'runtime.step' (BackendStepError)."
        assert "/srv/private" not in repr(failures)
        assert "do-not-log" not in repr(failures)

        close = await client.post("/api/v1/run/close")
        assert close.status_code == 202
        assert (await _poll_terminal(client, close.json()["operation_id"]))["state"] == "succeeded"
        closed = (await client.get("/api/v1/run")).json()
        assert closed["lifecycle_state"] == "closed"
        assert closed["allowed_lifecycle_actions"] == []


@pytest.mark.asyncio
async def test_snapshot_query_reconciles_the_same_async_failure_for_followup_run_reads() -> None:
    from fastsim.api import ApplicationSnapshot, ApplicationState
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    fake = FakeApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        capabilities = (await client.get("/api/v1/capabilities")).json()
        assert capabilities["reads"]["application_snapshot"] is True
        assert fake.snapshot_calls == 0
        fake.snapshot_value = ApplicationSnapshot(
            run_id="demo",
            plan_digest="a" * 64,
            state=ApplicationState.FAILED,
            runtime=RuntimeSnapshot(
                run_id="demo",
                state=RuntimeState.CLOSED,
                tick=20,
                sim_time_seconds=0.32,
                wall_time_seconds=1.1,
                generation=1,
            ),
            plugins=None,
            failures=(),
            application_thread_id=123,
        )

        snapshot = await client.get("/api/v1/run/snapshot")
        assert snapshot.status_code == 200
        assert snapshot.json()["snapshot"]["state"] == "failed"
        run = (await client.get("/api/v1/run")).json()
        assert run["lifecycle_state"] == "failed"
        assert run["allowed_lifecycle_actions"] == ["close"]
        assert fake.snapshot_calls == 1

        # Terminal queries must not reopen or refresh the unavailable provider.
        fake.snapshot_value = {"unexpected": "provider was read after failure"}
        for _ in range(2):
            repeated = await client.get("/api/v1/run/snapshot")
            assert repeated.status_code == 200
            assert repeated.json() == snapshot.json()
        assert fake.snapshot_calls == 1
        assert (await client.get("/api/v1/state")).status_code == 503

        controller = api.state.fastsim_controller
        await controller.begin_read_barrier()
        try:
            blocked = await client.get("/api/v1/run/snapshot")
            assert blocked.status_code == 503
        finally:
            await controller.end_read_barrier()

        # Neither a replacement application nor a new generation owns this cache.
        original = controller._application
        controller._application = FakeApplication()
        try:
            assert (await client.get("/api/v1/run/snapshot")).status_code == 503
        finally:
            controller._application = original
        controller._slot_generation += 1
        try:
            assert (await client.get("/api/v1/run/snapshot")).status_code == 503
        finally:
            controller._slot_generation -= 1
        assert fake.snapshot_calls == 1

        close = await client.post("/api/v1/run/close")
        assert close.status_code == 202
        assert (await _poll_terminal(client, close.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/api/v1/run/snapshot")).status_code == 503
        assert fake.snapshot_calls == 1


@pytest.mark.asyncio
async def test_property_snapshot_contract_also_reconciles_async_failure() -> None:
    from fastsim.api import ApplicationSnapshot, ApplicationState
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    class PropertySnapshotApplication(FakeApplication):
        @property
        def snapshot(self) -> object:  # type: ignore[override]
            self.snapshot_calls += 1
            return self.snapshot_value

    fake = PropertySnapshotApplication()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        capabilities = (await client.get("/api/v1/capabilities")).json()
        assert capabilities["reads"]["application_snapshot"] is True
        assert fake.snapshot_calls == 0
        fake.snapshot_value = ApplicationSnapshot(
            run_id="demo",
            plan_digest="a" * 64,
            state=ApplicationState.FAILED,
            runtime=RuntimeSnapshot(
                run_id="demo",
                state=RuntimeState.CLOSED,
                tick=22,
                sim_time_seconds=0.34,
                wall_time_seconds=1.3,
                generation=1,
            ),
            plugins=None,
            failures=(),
            application_thread_id=123,
        )

        run = (await client.get("/api/v1/run")).json()
        assert run["lifecycle_state"] == "failed"
        assert run["allowed_lifecycle_actions"] == ["close"]
        assert fake.snapshot_calls == 1


@pytest.mark.asyncio
async def test_externally_managed_stable_open_run_can_read_the_data_plane() -> None:
    fake = FakeApplication()
    api = create_http_app(fake, settings=ServerSettings(manage_application=False))
    async with api.router.lifespan_context(api), await _client(api) as client:
        run = (await client.get("/api/v1/run")).json()
        assert run["lifecycle_state"] == "open"
        assert run["ready"] is True
        assert run["application_opened"] is True
        assert run["run_id"] == "demo"

        state = await client.get("/api/v1/state")
        assert state.status_code == 200
        assert state.json()["state"]["tick"] == 18
        assert fake.entered == 0
        assert fake.calls == []


@pytest.mark.asyncio
async def test_externally_managed_open_run_rejects_reads_during_a_transition() -> None:
    fake = FakeApplication()
    fake.lifecycle_started = asyncio.Event()
    fake.lifecycle_hold = asyncio.Event()
    api = create_http_app(fake, settings=ServerSettings(manage_application=False))
    async with api.router.lifespan_context(api), await _client(api) as client:
        prepare = await client.post("/api/v1/run/prepare")
        assert prepare.status_code == 202
        await asyncio.wait_for(fake.lifecycle_started.wait(), 0.2)
        try:
            unavailable = await asyncio.wait_for(client.get("/api/v1/state"), 0.2)
            assert unavailable.status_code == 503
            assert unavailable.json()["error"]["code"] == "data_plane_unavailable"
            run = await asyncio.wait_for(client.get("/api/v1/run"), 0.2)
            assert run.status_code == 200
            assert run.json()["lifecycle_state"] == "open"
            assert run.json()["lifecycle_transition"] == "prepare"
        finally:
            fake.lifecycle_hold.set()
        assert (await _poll_terminal(client, prepare.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/api/v1/state")).status_code == 200
        assert fake.entered == 0


@pytest.mark.asyncio
async def test_managed_open_run_still_rejects_cold_data_plane_reads() -> None:
    fake = FakeApplication()
    api = create_http_app(fake, settings=ServerSettings(manage_application=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        unavailable = await client.get("/api/v1/state")
        assert unavailable.status_code == 503
        assert unavailable.json()["error"]["code"] == "data_plane_unavailable"
        assert fake.entered == 0
        assert fake.calls == []


@pytest.mark.parametrize("value", (0.09, 3600.1))
def test_application_open_timeout_has_a_hard_configuration_bound(value: float) -> None:
    with pytest.raises(ValueError, match="application_open_timeout_s"):
        ServerSettings(application_open_timeout_s=value)


@pytest.mark.asyncio
async def test_joint_path_submission_is_async_and_idempotent(api: Any, fake: FakeApplication) -> None:
    payload = {
        "actor": "robots.droid",
        "group": "arm",
        "path": [[0.0, -0.4], [0.2, -0.2]],
        "dt": 1.0 / 60.0,
        "preempt": True,
        "timeout_s": 5.0,
    }
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/control/joint-paths",
            json=payload,
            headers={"Idempotency-Key": "model-chunk-42"},
        )
        second = await client.post(
            "/api/v1/control/joint-paths",
            json=payload,
            headers={"Idempotency-Key": "model-chunk-42"},
        )
        assert first.status_code == second.status_code == 202
        assert first.json()["operation_id"] == second.json()["operation_id"]
        assert first.json()["duplicate"] is False
        assert second.json()["duplicate"] is True
        result = await _poll_terminal(client, first.json()["operation_id"])
        assert result["state"] == "succeeded"
        assert result["result"] == {"application_operation_id": "core-1"}
        assert fake.control.operations[0].release_calls == 1
        assert len(fake.control.calls) == 1
        assert fake.control.calls[0] == {
            "actor": "robots.droid",
            "group": "arm",
            "path": [[0.0, -0.4], [0.2, -0.2]],
            "dt": pytest.approx(1.0 / 60.0),
            "preempt": True,
            "timeout": 5.0,
        }

        changed = {**payload, "dt": 0.1}
        conflict = await client.post(
            "/api/v1/control/joint-paths",
            json=changed,
            headers={"Idempotency-Key": "model-chunk-42"},
        )
        assert conflict.status_code == 409
        assert conflict.json()["error"]["code"] == "idempotency_conflict"


@pytest.mark.asyncio
async def test_generic_physical_tracks_use_the_same_async_operation_contract(
    api: Any,
    fake: FakeApplication,
) -> None:
    payload = {
        "tracks": [
            {
                "entity_id": "robots/droid",
                "resource_group": "left_arm",
                "controller": "joint.passthrough@1",
                "command_space": "joint.position@1",
                "interpolation": "linear",
                "frames": [
                    {
                        "time_from_start_s": 0.0,
                        "axes": ["joint1", "joint2"],
                        "values": [0.0, -0.1],
                        "units": ["rad", "rad"],
                    },
                    {
                        "time_from_start_s": 0.1,
                        "axes": ["joint1", "joint2"],
                        "values": [0.2, -0.3],
                        "units": ["rad", "rad"],
                    },
                ],
                "semantics": {"producer": "custom-application"},
            }
        ],
        "preempt": True,
        "timeout_s": 2.0,
    }
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/control/tracks",
            json=payload,
            headers={"Idempotency-Key": "physical-tracks-1"},
        )
        assert response.status_code == 202
        terminal = await _poll_terminal(client, response.json()["operation_id"])
        assert terminal["state"] == "succeeded"
        assert terminal["result"] == {"application_operation_id": "core-track-1"}
        call = fake.control.track_calls[0]
        assert call["preempt"] is True
        assert call["timeout"] == 2.0
        tracks = call["tracks"]
        assert len(tracks) == 1
        assert tracks[0].resource.entity_id.value == "robots/droid"
        assert tracks[0].frames[-1].values == (0.2, -0.3)
        assert fake.control.operations[0].release_calls == 1

        invalid = await client.post(
            "/api/v1/control/tracks",
            json={**payload, "chunk_id": "caller-must-not-own-this"},
            headers={"Idempotency-Key": "physical-tracks-invalid"},
        )
        assert invalid.status_code == 422


@pytest.mark.asyncio
async def test_idempotency_fingerprint_recursively_canonicalizes_nested_json(
    fake: FakeApplication,
) -> None:
    left = {"z": [{"beta": 2, "alpha": 1}], "a": {"二": True, "一": None}}
    right = {"a": {"一": None, "二": True}, "z": [{"alpha": 1, "beta": 2}]}
    assert request_fingerprint("control.tracks", left) == request_fingerprint("control.tracks", right)

    base_track = {
        "entity_id": "robots/droid",
        "resource_group": "left_arm",
        "controller": "joint.passthrough@1",
        "command_space": "joint.position@1",
        "frames": [
            {
                "time_from_start_s": 0.0,
                "axes": ["joint1"],
                "values": [0.0],
                "units": ["rad"],
            }
        ],
    }
    first_payload = {"tracks": [{**base_track, "semantics": left}]}
    second_payload = {"tracks": [{**base_track, "semantics": right}]}
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/control/tracks",
            json=first_payload,
            headers={"Idempotency-Key": "canonical-nested-json"},
        )
        second = await client.post(
            "/api/v1/control/tracks",
            json=second_payload,
            headers={"Idempotency-Key": "canonical-nested-json"},
        )
        assert first.status_code == second.status_code == 202
        assert first.json()["operation_id"] == second.json()["operation_id"]
        assert second.json()["duplicate"] is True
        await _poll_terminal(client, first.json()["operation_id"])
        assert len(fake.control.track_calls) == 1


@pytest.mark.asyncio
async def test_control_timeout_cancels_drains_and_releases_the_public_operation(
    fake: FakeApplication,
) -> None:
    fake.control.hold = True
    api = create_http_app(fake, settings=ServerSettings(control_timeout_s=0.1, shutdown_timeout_s=0.1))
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0, 0.0]],
                "dt": 0.01,
            },
            headers={"Idempotency-Key": "timeout-control"},
        )
        terminal = await _poll_terminal(client, response.json()["operation_id"])
        assert terminal["state"] == "failed"
        assert terminal["error_code"] == "operation_timeout"
        operation = fake.control.operations[0]
        assert operation.cancel_calls == 1
        assert operation.release_calls == 1


@pytest.mark.asyncio
async def test_lifecycle_operations_are_not_delete_cancellable(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        fake.lifecycle_hold = asyncio.Event()
        response = await client.post("/api/v1/run/start")
        operation_id = response.json()["operation_id"]
        await asyncio.sleep(0)
        try:
            cancelled = await asyncio.wait_for(
                client.delete(f"/api/v1/operations/{operation_id}"),
                0.5,
            )
        finally:
            fake.lifecycle_hold.set()
        assert cancelled.status_code == 409
        assert cancelled.json()["error"]["code"] == "operation_not_cancellable"
        assert (await _poll_terminal(client, operation_id))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_stop_idempotency_replays_after_the_server_enters_draining(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        fake.lifecycle_hold = asyncio.Event()
        first = await client.post("/api/v1/run/stop", headers={"Idempotency-Key": "stop-once"})
        try:
            second = await asyncio.wait_for(
                client.post("/api/v1/run/stop", headers={"Idempotency-Key": "stop-once"}),
                0.5,
            )
        finally:
            fake.lifecycle_hold.set()
        assert first.status_code == second.status_code == 202
        assert first.json()["operation_id"] == second.json()["operation_id"]
        assert first.json()["duplicate"] is False
        assert second.json()["duplicate"] is True
        assert (await _poll_terminal(client, first.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_stop_cancels_active_control_before_stopping_the_public_application(
    fake: FakeApplication,
) -> None:
    fake.control.hold = True
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _start_run(client)
        control = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0, 0.0]],
                "dt": 0.01,
            },
            headers={"Idempotency-Key": "control-before-stop"},
        )
        await asyncio.sleep(0)
        stop = await client.post("/api/v1/run/stop")
        assert stop.status_code == 202
        control_terminal = await _poll_terminal(client, control.json()["operation_id"])
        stop_terminal = await _poll_terminal(client, stop.json()["operation_id"])
        assert control_terminal["state"] == "cancelled"
        assert stop_terminal["state"] == "succeeded"
        assert fake.control.operations[0].cancel_calls == 1
        assert fake.calls[-1] == "stop"


@pytest.mark.asyncio
async def test_disconnect_does_not_cancel_but_delete_does(api: Any, fake: FakeApplication) -> None:
    fake.control.hold = True
    payload = {
        "actor": "robots.droid",
        "group": "arm",
        "path": [[0.0, 0.0]],
        "dt": 0.01,
    }
    async with api.router.lifespan_context(api):
        client = await _client(api)
        response = await client.post(
            "/api/v1/control/joint-paths",
            json=payload,
            headers={"Idempotency-Key": "disconnect-control"},
        )
        operation_id = response.json()["operation_id"]
        await asyncio.sleep(0)
        await client.aclose()
        assert len(fake.control.operations) == 1
        assert fake.control.operations[0].cancel_calls == 0

        async with await _client(api) as second_client:
            active = await second_client.get(f"/api/v1/operations/{operation_id}")
            assert active.json()["application_status"] == {"value": "running"}
            cancelled = await second_client.delete(f"/api/v1/operations/{operation_id}")
            assert cancelled.status_code == 200
            assert cancelled.json()["cancel_requested"] is True
            result = await _poll_terminal(second_client, operation_id)
            assert result["state"] == "cancelled"
            assert fake.control.operations[0].cancel_calls == 1


@pytest.mark.asyncio
async def test_operation_status_callback_is_followed_by_a_fresh_outer_snapshot() -> None:
    registry = OperationRegistry(capacity=4, terminal_ttl_s=60.0, cancel_timeout_s=1.0)
    started = asyncio.Event()
    release_runner = asyncio.Event()

    async def runner(context: OperationContext) -> dict[str, object]:
        async def application_status() -> dict[str, object]:
            release_runner.set()
            await asyncio.sleep(0)
            return {"status": "succeeded"}

        context.attach_status(application_status)
        started.set()
        await release_runner.wait()
        return {"finished": True}

    submitted, duplicate = await registry.submit(kind="control.test", runner=runner)
    assert duplicate is False
    await started.wait()
    snapshot = await registry.get(str(submitted["operation_id"]))
    assert snapshot["state"] == "succeeded"
    assert snapshot["result"] == {"finished": True}
    assert snapshot["application_status"] == {"status": "succeeded"}


@pytest.mark.asyncio
async def test_running_application_status_is_not_mixed_with_terminal_outer_operation() -> None:
    registry = OperationRegistry(capacity=4, terminal_ttl_s=60.0, cancel_timeout_s=1.0)
    started = asyncio.Event()
    release_runner = asyncio.Event()

    async def runner(context: OperationContext) -> dict[str, object]:
        async def stale_application_status() -> dict[str, object]:
            release_runner.set()
            await asyncio.sleep(0)
            return {"status": "running", "done": False}

        context.attach_status(stale_application_status)
        started.set()
        await release_runner.wait()
        return {"finished": True}

    submitted, _duplicate = await registry.submit(kind="control.test", runner=runner)
    await started.wait()
    snapshot = await registry.get(str(submitted["operation_id"]))
    assert snapshot["state"] == "succeeded"
    assert snapshot["result"] == {"finished": True}
    assert "application_status" not in snapshot


@pytest.mark.asyncio
async def test_terminal_application_status_is_not_mixed_with_running_outer_operation() -> None:
    registry = OperationRegistry(capacity=4, terminal_ttl_s=60.0, cancel_timeout_s=1.0)
    started = asyncio.Event()
    hold_outer = asyncio.Event()

    async def runner(context: OperationContext) -> dict[str, object]:
        async def application_status() -> dict[str, object]:
            return {"status": "succeeded", "done": True}

        context.attach_status(application_status)
        started.set()
        await hold_outer.wait()
        return {"finished": True}

    submitted, _duplicate = await registry.submit(kind="control.test", runner=runner)
    await started.wait()
    snapshot = await registry.get(str(submitted["operation_id"]))
    assert snapshot["state"] == "running"
    assert "application_status" not in snapshot
    hold_outer.set()
    await asyncio.sleep(0)
    assert (await registry.get(str(submitted["operation_id"])))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_strict_schema_and_stable_error_envelope(api: Any) -> None:
    async with api.router.lifespan_context(api), await _client(api) as client:
        invalid = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0], [0.0, 1.0]],
                "dt": 0.01,
                "unexpected": "rejected",
            },
            headers={"Idempotency-Key": "invalid-schema"},
        )
        assert invalid.status_code == 422
        error = invalid.json()["error"]
        assert error["code"] == "invalid_request"
        assert set(error) == {"code", "message", "retryable"}
        assert invalid.json()["schema"] == "fastsim-http-error/1"
        assert isinstance(invalid.json()["request_id"], str)
        assert error["retryable"] is False
        assert "traceback" not in invalid.text.lower()

        string_number = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0]],
                "dt": "0.01",
            },
            headers={"Idempotency-Key": "string-number"},
        )
        assert string_number.status_code == 422

        bool_as_int = await client.post("/api/v1/run/step", json={"count": True})
        assert bool_as_int.status_code == 422

        non_finite = await client.post(
            "/api/v1/control/joint-paths",
            content=(b'{"actor":"robots.droid","group":"arm","path":[[NaN]],"dt":0.01}'),
            headers={
                "Content-Type": "application/json",
                "Idempotency-Key": "non-finite",
            },
        )
        assert non_finite.status_code == 422

        invalid_key = await client.post(
            "/api/v1/run/start",
            headers={"Idempotency-Key": "contains spaces"},
        )
        assert invalid_key.status_code == 422
        assert invalid_key.json()["error"]["code"] == "invalid_idempotency_key"

        missing = await client.get("/does-not-exist")
        assert missing.status_code == 404
        assert missing.json()["error"]["code"] == "route_not_found"


@pytest.mark.asyncio
async def test_body_limit_is_enforced_before_json_parsing(fake: FakeApplication) -> None:
    api = create_http_app(fake, settings=ServerSettings(max_body_bytes=64))
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/control/joint-paths",
            content=b"{" + b"x" * 100 + b"}",
            headers={"Content-Type": "application/json"},
        )
        assert response.status_code == 413
        assert response.json()["schema"] == "fastsim-http-error/1"
        assert response.json()["error"]["code"] == "request_body_too_large"


@pytest.mark.asyncio
async def test_portable_json_rejects_one_oversized_utf8_string_with_stable_error(
    fake: FakeApplication,
) -> None:
    fake.state_value = {"value": "界" * (MAX_PORTABLE_STRING_BYTES // 3 + 1)}
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get("/api/v1/state")
        assert response.status_code == 413
        assert response.json()["error"]["code"] == "payload_too_large"
        assert len(response.content) < 1024


@pytest.mark.asyncio
async def test_portable_json_rejects_cumulative_utf8_bytes_before_serialization(
    fake: FakeApplication,
) -> None:
    chunk = "x" * (MAX_PORTABLE_STRING_BYTES - 1024)
    fake.state_value = {"chunks": [chunk] * (MAX_PORTABLE_JSON_BYTES // len(chunk) + 2)}
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get("/api/v1/state")
        assert response.status_code == 413
        assert response.json()["error"]["code"] == "payload_too_large"
        assert len(response.content) < 1024


def test_final_json_response_has_an_exact_encoded_byte_gate() -> None:
    escaped = "\x00" * (MAX_PORTABLE_JSON_BYTES // 6 + 1)
    with pytest.raises(ApiError) as captured:
        _json_response({"value": escaped})
    assert captured.value.status_code == 413
    assert captured.value.code == "payload_too_large"


@pytest.mark.asyncio
async def test_control_requires_idempotency_key(api: Any) -> None:
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0, 0.0]],
                "dt": 0.01,
            },
        )
        assert response.status_code == 422
        assert response.json()["error"]["code"] == "invalid_request"


@pytest.mark.asyncio
async def test_non_loopback_requires_and_enforces_bearer_token(fake: FakeApplication) -> None:
    with pytest.raises(ValueError, match="requires a bearer token"):
        ServerSettings(host="0.0.0.0")

    token = "a-secure-test-token-with-32-characters"
    api = create_http_app(
        fake,
        settings=ServerSettings(host="0.0.0.0", bearer_token=token),
    )
    async with api.router.lifespan_context(api):
        async with await _client(api, base_url="https://0.0.0.0") as client:
            unauthorized = await client.get("/health/live")
            assert unauthorized.status_code == 401
            assert unauthorized.json()["error"]["code"] == "unauthorized"
            assert unauthorized.headers["www-authenticate"] == "Bearer"
            assert (await client.get("/api/v1/openapi.json")).status_code == 401
        async with await _client(
            api,
            headers={"Authorization": f"Bearer {token}"},
            base_url="https://0.0.0.0",
        ) as client:
            assert (await client.get("/health/live")).status_code == 200
            assert (await client.get("/api/v1/run")).status_code == 200


@pytest.mark.parametrize(
    "token",
    (
        "A" * 32,
        "A" * 4096,
        "A" * 31 + "=",
        "abcDEF012-._~+/" * 2 + "Aa",
    ),
)
def test_bearer_token_accepts_rfc6750_b64token_boundaries(token: str) -> None:
    assert ServerSettings(bearer_token=token).bearer_token == token


@pytest.mark.parametrize(
    "token",
    (
        "令" * 32,
        "A" * 31 + "\x00",
        "A" * 31 + "\x1f",
        "A" * 31 + "$",
        "A" * 30 + "=A",
        "=" * 32,
    ),
)
def test_bearer_token_rejects_non_http_or_misplaced_padding_characters(token: str) -> None:
    with pytest.raises(ValueError, match="RFC 6750"):
        ServerSettings(bearer_token=token)


@pytest.mark.parametrize("token", ("A" * 31, "A" * 4097))
def test_bearer_token_rejects_values_outside_length_bounds(token: str) -> None:
    with pytest.raises(ValueError, match="32 to 4096"):
        ServerSettings(bearer_token=token)


@pytest.mark.asyncio
async def test_gateway_fails_closed_when_embedded_on_an_unconfigured_public_listener(
    fake: FakeApplication,
) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api):
        async with await _client(api, base_url="http://0.0.0.0") as client:
            response = await client.get("/health/live")
            assert response.status_code == 426
            assert response.json()["error"]["code"] == "tls_required"
        async with await _client(api, base_url="https://0.0.0.0") as client:
            response = await client.get("/health/live")
            assert response.status_code == 403
            assert response.json()["error"]["code"] == "unsafe_listener"


@pytest.mark.asyncio
async def test_rgb_is_packed_binary_with_explicit_metadata(api: Any) -> None:
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get("/api/v1/cameras/sensors.front/rgb")
        assert response.status_code == 200
        assert response.headers["content-type"] == "application/vnd.fastsim.rgb24"
        assert response.headers["x-fastsim-width"] == "2"
        assert response.headers["x-fastsim-height"] == "2"
        assert response.headers["x-fastsim-generation"] == "2"
        assert response.headers["x-fastsim-tick"] == "18"
        assert response.content == bytes(range(12))


@pytest.mark.asyncio
async def test_optional_scene_and_frame_reads_and_typed_501(fake: FakeApplication) -> None:
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        assert (await client.get("/api/v1/scene/catalog")).json()["entities"][0]["entity_id"] == "objects.block"
        assert (await client.get("/api/v1/scene/state")).json()["state"]["tick"] == 18
        assert (await client.get("/api/v1/frames/catalog")).json()["frames"] == ["world", "robots.droid.ee"]
        transform = await client.get(
            "/api/v1/frames/transform",
            params={"source": "world", "target": "robots.droid.ee", "generation": 7},
        )
        assert transform.json()["transform"]["target"] == "robots.droid.ee"
        assert fake.frames is not None
        assert fake.frames.transform_calls == [("world", "robots.droid.ee", 7)]

    unavailable = FakeApplication(optional_reads=False)
    api = create_http_app(unavailable, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get("/api/v1/scene/catalog")
        assert response.status_code == 501
        assert response.json()["error"]["code"] == "capability_unavailable"


@pytest.mark.asyncio
async def test_scene_commands_call_only_public_scene_facade_and_preserve_results(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        pose = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            headers={"Idempotency-Key": "pose-1"},
            json={
                "xyz_m": [0.2, -0.1, 0.6],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                "generation": 2,
                "command_id": "pose-1",
                "deadline_s": 3.0,
            },
        )
        assert pose.status_code == 200
        assert pose.json() == {
            "schema": "fastsim-scene-command-result/1",
            "command_id": "pose-1",
            "entity_id": "objects.block",
            "kind": "set_pose",
            "status": "applied",
            "run_id": "demo",
            "generation": 2,
            "scene_sequence": 1,
            "sim_tick": 18,
            "sim_time_s": 0.3,
            "drag_id": None,
            "attachment_id": None,
            "error_code": None,
            "message": None,
        }
        assert pose.headers["x-fastsim-command-id"] == "pose-1"
        assert pose.headers["x-fastsim-scene-sequence"] == "1"

        begun = await client.post(
            "/api/v1/scene/entities/objects.block/drags",
            json={"grab_point_world_m": [0.2, -0.1, 0.6]},
        )
        assert begun.status_code == 200
        drag_id = begun.json()["drag_id"]
        assert drag_id == "drag-scene-generated-2"

        updated = await client.post(
            f"/api/v1/scene/entities/objects.block/drags/{drag_id}/updates",
            json={"xyz_m": [0.4, 0.0, 0.7], "command_id": "drag-update-1"},
        )
        ended = await client.post(
            f"/api/v1/scene/entities/objects.block/drags/{drag_id}/end",
            json={"command_id": "drag-end-1"},
        )
        cancelled = await client.post(
            f"/api/v1/scene/entities/objects.block/drags/{drag_id}/cancel",
            json={"command_id": "drag-cancel-1"},
        )
        assert [updated.json()["kind"], ended.json()["kind"], cancelled.json()["kind"]] == [
            "drag_update",
            "drag_end",
            "drag_cancel",
        ]

    assert [call[0] for call in fake.scene.command_calls] == [
        "set_pose",
        "begin_drag",
        "update_drag",
        "end_drag",
        "cancel_drag",
    ]
    assert fake.scene.command_calls[0][2] == {
        "xyz_m": [0.2, -0.1, 0.6],
        "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
        "generation": 2,
        "command_id": "pose-1",
        "deadline_s": 3.0,
    }
    assert fake.scene.command_calls[1][2]["command_id"] is None
    assert fake.scene.command_calls[2][1] == (drag_id,)


@pytest.mark.asyncio
async def test_scene_attachment_routes_preserve_frames_identity_and_settlement(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        attached = await client.post(
            "/api/v1/scene/entities/objects.block/attachments",
            json={
                "parent_entity_id": "robots.droid",
                "parent_link_name": "gripper_center",
                "attachment_id": "held-block",
                "command_id": "attach-block",
            },
        )
        detached = await client.post(
            "/api/v1/scene/entities/objects.block/attachments/held-block/detach",
            json={"command_id": "detach-block"},
        )

    assert attached.status_code == 200
    assert attached.json()["kind"] == "attach"
    assert attached.json()["attachment_id"] == "held-block"
    assert attached.headers["x-fastsim-attachment-id"] == "held-block"
    assert detached.status_code == 200
    assert detached.json()["kind"] == "detach"
    assert detached.json()["attachment_id"] == "held-block"
    assert [call[0] for call in fake.scene.command_calls] == ["attach", "detach"]
    assert fake.scene.command_calls[0][2] == {
        "parent_entity_id": "robots.droid",
        "parent_link_name": "gripper_center",
        "child_link_name": None,
        "parent_T_child_xyz_m": None,
        "parent_T_child_quat_xyzw": [0.0, 0.0, 0.0, 1.0],
        "generation": None,
        "command_id": "attach-block",
        "attachment_id": "held-block",
        "deadline_s": None,
    }
    assert fake.scene.command_calls[1][1] == ("held-block",)


@pytest.mark.asyncio
async def test_scene_command_rejected_settlement_remains_http_200(fake: FakeApplication) -> None:
    assert fake.scene is not None
    fake.scene.command_status = SceneCommandStatus.REJECTED
    fake.scene.command_error_code = "command_id_conflict"
    fake.scene.command_message = "command_id is already bound to another command"
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            json={"xyz_m": [0.0, 0.0, 0.5], "command_id": "same-command"},
        )
    assert response.status_code == 200
    assert response.json()["status"] == "rejected"
    assert response.json()["error_code"] == "command_id_conflict"
    assert response.json()["message"] == "command_id is already bound to another command"


@pytest.mark.asyncio
async def test_scene_command_duplicate_settlement_and_identity_pass_through(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake)
    body = {"xyz_m": [0.0, 0.0, 0.5], "command_id": "pose-retry-1", "generation": 2}
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        first = await client.post("/api/v1/scene/entities/objects.block/pose", json=body)
        fake.scene.command_status = SceneCommandStatus.DUPLICATE
        duplicate = await client.post("/api/v1/scene/entities/objects.block/pose", json=body)
    assert first.json()["status"] == "applied"
    assert duplicate.status_code == 200
    assert duplicate.json()["status"] == "duplicate"
    assert duplicate.json()["command_id"] == "pose-retry-1"
    assert [call[2]["command_id"] for call in fake.scene.command_calls] == ["pose-retry-1", "pose-retry-1"]


@pytest.mark.asyncio
async def test_scene_command_header_accepts_the_complete_core_command_id_syntax(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            headers={"Idempotency-Key": "scene/retry:1"},
            json={"xyz_m": [0.0, 0.0, 0.5]},
        )
    assert response.status_code == 200
    assert response.json()["command_id"] == "scene/retry:1"
    assert fake.scene.command_calls == [
        (
            "set_pose",
            (),
            {
                "xyz_m": [0.0, 0.0, 0.5],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                "generation": None,
                "command_id": "scene/retry:1",
                "deadline_s": None,
            },
        )
    ]


@pytest.mark.asyncio
async def test_scene_command_transport_rejects_ambiguous_identity_and_invalid_pose(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        conflict = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            headers={"Idempotency-Key": "header-command"},
            json={"xyz_m": [0.0, 0.0, 0.5], "command_id": "body-command"},
        )
        invalid = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            json={"xyz_m": [0.0, 0.0, 0.5], "quat_xyzw": [0.0, 0.0, 0.0, 2.0]},
        )
    assert conflict.status_code == 422
    assert conflict.json()["error"]["code"] == "command_id_conflict"
    assert invalid.status_code == 422
    assert invalid.json()["error"]["code"] == "invalid_request"
    assert fake.scene.command_calls == []


@pytest.mark.asyncio
async def test_scene_drag_path_preserves_a_core_drag_id_containing_slash(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        begun = await client.post(
            "/api/v1/scene/entities/objects.block/drags",
            json={"grab_point_world_m": [0.0, 0.0, 0.5], "drag_id": "drag/session-1"},
        )
        assert begun.status_code == 200
        updated = await client.post(
            "/api/v1/scene/entities/objects.block/drags/drag%2Fsession-1/updates",
            json={"xyz_m": [0.1, 0.0, 0.5]},
        )
    assert updated.status_code == 200
    assert updated.json()["drag_id"] == "drag/session-1"
    assert fake.scene.command_calls[-1][1] == ("drag/session-1",)


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("code", "expected_status"),
    [
        (SceneCommandErrorCode.BACKEND_ERROR, 500),
        (SceneCommandErrorCode.CLOSED, 503),
        (SceneCommandErrorCode.INTEGRITY, 500),
        (SceneCommandErrorCode.INVALID_REQUEST, 422),
        (SceneCommandErrorCode.STALE_GENERATION, 409),
        (SceneCommandErrorCode.TIMEOUT, 504),
        (SceneCommandErrorCode.UNAVAILABLE, 503),
    ],
)
async def test_scene_command_boundary_error_semantics_are_preserved(
    fake: FakeApplication,
    code: SceneCommandErrorCode,
    expected_status: int,
) -> None:
    assert fake.scene is not None
    fake.scene.command_error = SceneCommandError(
        code,
        "public scene command failure",
        command_id="pose-error-1",
        entity_id="objects.block",
        generation=2,
    )
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            json={"xyz_m": [0.0, 0.0, 0.5], "command_id": "pose-error-1", "generation": 2},
        )
    assert response.status_code == expected_status
    error = response.json()["error"]
    assert error["code"] == code.value
    assert error["message"] == "public scene command failure"
    assert error["details"] == {
        "service_id": "fastsim.scene.command@1",
        "command_id": "pose-error-1",
        "entity_id": "objects.block",
        "generation": 2,
    }


@pytest.mark.asyncio
async def test_scene_command_uses_server_slot_generation_fence(fake: FakeApplication) -> None:
    assert fake.scene is not None
    api = create_http_app(fake, application_factory=lambda _: FakeApplication())
    async with api.router.lifespan_context(api), await _client(api) as client:
        prepare = await client.post(
            "/api/v1/run/prepare",
            headers={"X-FastSim-Slot-Generation": "1"},
        )
        assert prepare.status_code == 202
        assert (await _poll_terminal(client, prepare.json()["operation_id"]))["state"] == "succeeded"
        missing = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            json={"xyz_m": [0.0, 0.0, 0.5]},
        )
        accepted = await client.post(
            "/api/v1/scene/entities/objects.block/pose",
            headers={"X-FastSim-Slot-Generation": "1"},
            json={"xyz_m": [0.0, 0.0, 0.5]},
        )
    assert missing.status_code == 409
    assert missing.json()["error"]["code"] == "slot_generation_required"
    assert accepted.status_code == 200
    assert len(fake.scene.command_calls) == 1


@pytest.mark.asyncio
async def test_real_public_fastsim_state_and_target_dtos_have_explicit_codecs(fake: FakeApplication) -> None:
    try:
        from fastsim.api import (
            ApplicationStateSnapshot,
            ControlAxisDescriptor,
            ControlCommandSpaceDescriptor,
            ControlControllerExecutionDescriptor,
            ControlTargetDescriptor,
        )
        from fastsim.runtime import ObservationSnapshot, WorldStateSnapshot
    except ImportError:
        pytest.skip("installed FastSim does not yet expose FastSimApplication DTOs")
    world = WorldStateSnapshot(
        run_id="run-public-codec",
        generation=1,
        sim_tick=7,
        sim_time_s=0.35,
        sequence=2,
        captured_monotonic_ns=1,
        schema_version="fastsim.world-state/1",
        values={},
    )
    observation = ObservationSnapshot(
        run_id="run-public-codec",
        generation=1,
        sim_tick=7,
        sim_time_s=0.35,
        sequence=2,
        captured_monotonic_ns=1,
        schema_version="fastsim.observation/1",
        values={},
    )
    fake.state_value = ApplicationStateSnapshot(world, observation)
    command_space = ControlCommandSpaceDescriptor(
        command_space_id="joint.position@1",
        controller_ids=("joint.passthrough@1",),
        axes=(ControlAxisDescriptor("joint1", ("rad",)),),
        frame_requirement="forbidden",
        allowed_frames=(),
        default_frame=None,
        required_semantics={},
    )
    fake.control.target_value = (
        ControlTargetDescriptor(
            binding_role="robot",
            entity_id="robots.droid",
            resource_group="arm",
            controller_ids=("joint.passthrough@1",),
            controller_executions=(
                ControlControllerExecutionDescriptor(
                    controller_id="joint.passthrough@1",
                    terminal_policies=("controller_default", "hold", "zero"),
                    supports_convergence=False,
                ),
            ),
            command_space_ids=("joint.position@1",),
            command_spaces=(command_space,),
            max_command_rate_hz=60.0,
        ),
    )

    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        state = (await client.get("/api/v1/state")).json()["state"]
        assert state["run_id"] == "run-public-codec"
        assert state["world"]["values"] == {}
        target = (await client.get("/api/v1/control/targets")).json()["targets"][0]
        assert target["entity_id"] == "robots.droid"
        assert target["command_spaces"][0]["axes"] == [{"name": "joint1", "units": ["rad"]}]


@pytest.mark.asyncio
async def test_real_run_scene_frame_and_transform_dtos_have_stable_shapes(fake: FakeApplication) -> None:
    from fastsim.api import (
        FrameCatalogSnapshot,
        FrameDescriptor,
        FrameKind,
        Pose,
        RunInfoSnapshot,
        SceneCatalogSnapshot,
        SceneStateSnapshot,
        TransformStamped,
    )

    fake.run_info_value = RunInfoSnapshot(
        run_id="run-public-catalog",
        plan_digest="a" * 64,
        name="public-catalog",
        backend="oracle",
    )
    assert fake.scene is not None
    fake.scene.catalog_value = SceneCatalogSnapshot(
        run_id="run-public-catalog",
        plan_digest="a" * 64,
        generation=1,
        catalog_revision=1,
        content_sha256="b" * 64,
        entities=(),
        links=(),
        articulations=(),
    )
    fake.scene.state_value = SceneStateSnapshot(
        run_id="run-public-catalog",
        generation=1,
        sim_tick=0,
        sim_time_s=0.0,
        sequence=1,
        captured_monotonic_ns=1,
        world_revision=1,
        catalog_revision=1,
        catalog_content_sha256="b" * 64,
        attachment_revision=1,
        entity_states=(),
        link_states=(),
        articulation_states=(),
        attachments=(),
    )
    assert fake.frames is not None
    fake.frames.catalog_value = FrameCatalogSnapshot(
        run_id="run-public-catalog",
        plan_digest="a" * 64,
        generation=1,
        catalog_revision=1,
        content_sha256="c" * 64,
        frames=(FrameDescriptor("world", FrameKind.WORLD, None),),
    )
    fake.frames.transform_value = TransformStamped(
        run_id="run-public-catalog",
        generation=1,
        sim_tick=0,
        sim_time_s=0.0,
        sequence=1,
        captured_monotonic_ns=1,
        world_revision=1,
        catalog_revision=1,
        catalog_content_sha256="c" * 64,
        transform_revision=1,
        target_frame="world",
        source_frame="tool",
        target_T_source=Pose("world", (0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0)),
    )

    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        run = (await client.get("/api/v1/run")).json()
        assert run["run_id"] == "run-public-catalog"
        assert run["backend"] == "oracle"
        catalog = (await client.get("/api/v1/scene/catalog")).json()
        assert catalog["run_id"] == "run-public-catalog"
        assert catalog["entities"] == []
        state = (await client.get("/api/v1/scene/state")).json()["state"]
        assert state["world_revision"] == 1
        frames = (await client.get("/api/v1/frames/catalog")).json()
        assert frames["content_sha256"] == "c" * 64
        assert frames["frames"] == [
            {
                "frame_id": "world",
                "kind": "world",
                "parent_frame_id": None,
                "owner_entity_id": None,
                "owner_link_id": None,
                "name": None,
            }
        ]
        transform = (
            await client.get(
                "/api/v1/frames/transform",
                params={"source": "tool", "target": "world"},
            )
        ).json()["transform"]
        assert transform["target_T_source"]["xyz_m"] == [0.0, 0.0, 1.0]


@pytest.mark.asyncio
async def test_public_query_errors_map_to_stable_http_status_without_provider_messages(
    fake: FakeApplication,
) -> None:
    from fastsim.api import SceneQueryError, SimulationQueryError, SimulationQueryErrorCode

    class FailingScene:
        async def catalog(self) -> object:
            raise SceneQueryError(
                "ENTITY_NOT_FOUND",
                "private provider path /secret/native.usd must not leak",
                run_id="run-query",
                generation=1,
            )

        async def state(self) -> object:
            raise AssertionError("not used")

    async def failed_camera(entity_id: str) -> object:
        raise SimulationQueryError(
            SimulationQueryErrorCode.TIMEOUT,
            "private backend traceback must not leak",
            entity_id=entity_id,
        )

    fake.scene = FailingScene()
    fake.camera_rgb = failed_camera  # type: ignore[method-assign]
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        scene = await client.get("/api/v1/scene/catalog")
        assert scene.status_code == 404
        assert scene.json()["error"]["code"] == "scene_entity_not_found"
        assert "secret" not in scene.text
        camera = await client.get("/api/v1/cameras/sensors.front/rgb")
        assert camera.status_code == 504
        assert camera.json()["error"]["code"] == "simulation_timeout"
        assert "traceback" not in camera.text


@pytest.mark.asyncio
async def test_shutdown_cancels_owned_control_and_closes_application(fake: FakeApplication) -> None:
    fake.control.hold = True
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=0.2))
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0, 0.0]],
                "dt": 0.01,
            },
            headers={"Idempotency-Key": "shutdown-control"},
        )
        assert response.status_code == 202
        await asyncio.sleep(0)
    assert fake.control.operations[0].cancel_calls == 1
    assert fake.exited == 1


@pytest.mark.asyncio
async def test_bounded_operation_registry_rejects_excess_active_work(fake: FakeApplication) -> None:
    fake.control.hold = True
    api = create_http_app(fake, settings=ServerSettings(max_operations=1))
    payload = {
        "actor": "robots.droid",
        "group": "arm",
        "path": [[0.0, 0.0]],
        "dt": 0.01,
    }
    async with api.router.lifespan_context(api), await _client(api) as client:
        assert (
            await client.post(
                "/api/v1/control/joint-paths",
                json=payload,
                headers={"Idempotency-Key": "capacity-first"},
            )
        ).status_code == 202
        rejected = await client.post(
            "/api/v1/control/joint-paths",
            json=payload,
            headers={"Idempotency-Key": "capacity-second"},
        )
        assert rejected.status_code == 503
        assert rejected.json()["error"]["code"] == "operation_capacity_exhausted"


@pytest.mark.asyncio
async def test_terminal_history_is_evicted_before_rejecting_new_work(fake: FakeApplication) -> None:
    api = create_http_app(fake, settings=ServerSettings(max_operations=1))
    payload = {
        "actor": "robots.droid",
        "group": "arm",
        "path": [[0.0, 0.0]],
        "dt": 0.01,
    }
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/control/joint-paths",
            json=payload,
            headers={"Idempotency-Key": "eviction-first"},
        )
        first_id = first.json()["operation_id"]
        await _poll_terminal(client, first_id)
        second = await client.post(
            "/api/v1/control/joint-paths",
            json=payload,
            headers={"Idempotency-Key": "eviction-second"},
        )
        assert second.status_code == 202
        assert second.json()["operation_id"] != first_id
        expired = await client.get(f"/api/v1/operations/{first_id}")
        assert expired.status_code == 404


def _decode_rgb_png(payload: bytes) -> tuple[int, int, bytes]:
    """Decode the deliberately small non-interlaced RGB PNG used by the transport."""

    assert payload.startswith(b"\x89PNG\r\n\x1a\n")
    offset = 8
    width = height = 0
    compressed = bytearray()
    while offset < len(payload):
        length = struct.unpack(">I", payload[offset : offset + 4])[0]
        kind = payload[offset + 4 : offset + 8]
        data = payload[offset + 8 : offset + 8 + length]
        crc = struct.unpack(">I", payload[offset + 8 + length : offset + 12 + length])[0]
        assert crc == zlib.crc32(kind + data) & 0xFFFFFFFF
        offset += 12 + length
        if kind == b"IHDR":
            width, height, depth, color, compression, filtering, interlace = struct.unpack(">IIBBBBB", data)
            assert (depth, color, compression, filtering, interlace) == (8, 2, 0, 0, 0)
        elif kind == b"IDAT":
            compressed.extend(data)
        elif kind == b"IEND":
            break
    rows = zlib.decompress(bytes(compressed))
    row_bytes = width * 3
    pixels = bytearray()
    for row in range(height):
        start = row * (row_bytes + 1)
        assert rows[start] == 0
        pixels.extend(rows[start + 1 : start + 1 + row_bytes])
    return width, height, bytes(pixels)


def _install_geometry_values(fake: FakeApplication) -> tuple[str, bytes]:
    from fastsim.api import (
        CollisionFilterMetadata,
        GeometryAxisConvention,
        GeometryCapabilities,
        GeometryCatalogEntry,
        GeometryCatalogSnapshot,
        GeometryContentProfile,
        GeometryDType,
        GeometryLocatorScheme,
        GeometryMotionClass,
        GeometryPurpose,
        GeometryRepresentation,
        GeometryResourceLeaseDescriptor,
        GeometryStorageKind,
        GeometryTransform,
        GeometryTransformSnapshot,
        MeshResourceSchema,
        Pose,
        ScopedResourceLocator,
        SignedGeometryAxis,
    )

    assert fake.geometry is not None
    geometry_id = "robots/droid/arm/collision"
    payload = bytes(range(48))
    digest = hashlib.sha256(payload).hexdigest()
    catalog_digest = "c" * 64
    fake.geometry.capabilities_value = GeometryCapabilities(
        representations=(GeometryRepresentation.TRIANGLE_MESH,),
        storage_kinds=(GeometryStorageKind.PROVIDER_STREAM,),
        content_profiles=(GeometryContentProfile.MESH_RAW_LE_V1,),
        max_catalog_entries=1024,
        max_subscription_capacity=16,
        max_resource_bytes=1024 * 1024,
        max_decoded_resource_bytes=1024 * 1024,
        supports_structural_deltas=True,
        supports_transform_deltas=True,
    )
    entry = GeometryCatalogEntry(
        geometry_id=geometry_id,
        entity_id="robots.droid",
        link_id=None,
        purpose=GeometryPurpose.COLLISION,
        representation=GeometryRepresentation.TRIANGLE_MESH,
        local_pose=Pose("robots.droid", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        scale_xyz=(1.0, 1.0, 1.0),
        motion_class=GeometryMotionClass.DYNAMIC,
        collision_filter=CollisionFilterMetadata("robot", ("world",)),
        provenance_sha256="a" * 64,
        resource_id="droid-arm-mesh",
        sha256=digest,
        content_profile=GeometryContentProfile.MESH_RAW_LE_V1,
    )
    fake.geometry.catalog_value = GeometryCatalogSnapshot(
        run_id="geometry-run",
        plan_digest="b" * 64,
        generation=2,
        world_revision=3,
        catalog_revision=4,
        geometry_revision=5,
        content_sha256=catalog_digest,
        entries=(entry,),
    )
    fake.geometry.transforms_value = GeometryTransformSnapshot(
        run_id="geometry-run",
        generation=2,
        sim_tick=18,
        sim_time_s=0.3,
        sequence=6,
        captured_monotonic_ns=7,
        world_revision=3,
        catalog_revision=4,
        geometry_revision=5,
        catalog_content_sha256=catalog_digest,
        transform_revision=8,
        attachment_revision=9,
        world_frame_id="world",
        transforms=(
            GeometryTransform(
                geometry_id,
                Pose("world", (0.1, 0.2, 0.3), (0.0, 0.0, 0.0, 1.0)),
            ),
        ),
        attachments=(),
    )
    fake.geometry.payload = payload
    fake.geometry.descriptor = GeometryResourceLeaseDescriptor(
        run_id="geometry-run",
        plan_digest="b" * 64,
        generation=2,
        catalog_revision=4,
        geometry_revision=5,
        catalog_content_sha256=catalog_digest,
        lease_token="private-lease-token",
        resource_id="droid-arm-mesh",
        geometry_id=geometry_id,
        representation=GeometryRepresentation.TRIANGLE_MESH,
        storage_kind=GeometryStorageKind.PROVIDER_STREAM,
        locator=ScopedResourceLocator(
            GeometryLocatorScheme.PROVIDER_STREAM,
            "private-provider-locator",
        ),
        format=GeometryContentProfile.MESH_RAW_LE_V1,
        units="m",
        axis_convention=GeometryAxisConvention(
            SignedGeometryAxis.POSITIVE_Z,
            SignedGeometryAxis.POSITIVE_X,
        ),
        schema=MeshResourceSchema(
            GeometryDType.FLOAT32,
            (3, 3),
            GeometryDType.UINT32,
            (1, 3),
        ),
        byte_size=len(payload),
        sha256=digest,
    )
    return geometry_id, payload


@pytest.mark.asyncio
async def test_capabilities_are_side_effect_free_truthful_and_planning_aware(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.get("/api/v1/capabilities")
        assert response.status_code == 200
        capabilities = response.json()
        assert fake.entered == 0
        assert capabilities["api_version"] == "fastsim-http/1"
        assert capabilities["authority"] == "exclusive"
        assert capabilities["lifecycle"]["close"] is False
        assert capabilities["reads"]["application_snapshot"] is True
        assert capabilities["reads"]["scenario"] is True
        assert capabilities["reads"]["logs"] is True
        assert capabilities["reads"]["camera_rgb24"] is True
        assert capabilities["reads"]["camera_jpeg"] is True
        assert capabilities["reads"]["particle_fluid"] is True
        assert capabilities["reads"]["deformable"] is True
        assert capabilities["reads"]["control_applied"] is False
        assert capabilities["reads"]["scene"] is True
        assert capabilities["reads"]["frames"] is True
        assert capabilities["reads"]["geometry"] is True
        assert capabilities["computes"] == {
            "kinematics_descriptor": True,
            "kinematics_ik": True,
        }
        assert capabilities["writes"] == {
            "control": True,
            "configuration": False,
            "entity_mutation": True,
                "entity_pose": True,
                "entity_drag": True,
                "entity_attachment": True,
                "visualization": False,
            }
        assert capabilities["features"] | {
            "continuous_subscriptions": False,
        } == {
            "performance_metrics": True,
            "planning_reads_enabled": None,
            "application_open_timeout_s": 120.0,
            "camera_depth": False,
            "camera_normals": False,
            "camera_segmentation": False,
            "contacts": False,
            "deformable_state": True,
            "entity_mutation": True,
            "continuous_subscriptions": False,
            "logs": True,
            "log_capacity": 2048,
            "metrics": capabilities["features"]["metrics"],
            "control_applied": capabilities["features"]["control_applied"],
            "realtime": capabilities["features"]["realtime"],
            "media": capabilities["features"]["media"],
        }
        assert capabilities["features"]["realtime"] == {
            "enabled": True,
            "protocol": "fastsim-realtime/1",
            "ticket_endpoint": "/api/v1/realtime/tickets",
            "websocket_endpoint": "/api/v1/realtime",
            "channels": [
                "run",
                "state",
                "scene",
                "control_state",
                "control_applied",
                "plugin",
                "operation",
                "log",
                "metrics",
            ],
            "heartbeat_interval_s": 15.0,
        }
        assert capabilities["features"]["media"]["requested_mode"] == "auto"
        assert capabilities["features"]["media"]["acceleration"] in {"software", "none"}
        assert capabilities["features"]["media"]["fallback_reason"] is None or isinstance(
            capabilities["features"]["media"]["fallback_reason"], dict
        )
        assert capabilities["features"]["metrics"] == {
            "enabled": True,
            "schema": "fastsim-process-metrics/1",
            "scope": "server_process",
            "endpoint": "/api/v1/metrics/process",
            "realtime_channel": "metrics",
            "default_hz": 1.0,
            "max_hz": 5.0,
            "demand_driven": True,
            "gpu_memory_provider": "optional_nvml",
        }
        assert capabilities["features"]["control_applied"] == {
            "enabled": False,
            "schema": "fastsim-control-applied-batch/1",
            "realtime_channel": "control_applied",
            "default_hz": 30.0,
            "max_hz": 30.0,
            "demand_driven": True,
            "subscription_capacity": 64,
            "max_item_bytes": 1_048_576,
            "overload": "drop_oldest",
            "gap_preserving": True,
        }

    planning_api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with planning_api.router.lifespan_context(planning_api), await _client(planning_api) as client:
        reads = (await client.get("/api/v1/capabilities")).json()["reads"]
        assert reads["scene"] is True
        assert reads["frames"] is True
        assert reads["geometry"] is True
        assert reads["geometry_resource_bytes"] is True


@pytest.mark.asyncio
async def test_scene_write_capabilities_respect_read_only_authority(fake: FakeApplication) -> None:
    fake.authority = "read_only"
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.get("/api/v1/capabilities")
    assert response.status_code == 200
    writes = response.json()["writes"]
    assert writes["control"] is False
    assert writes["entity_mutation"] is False
    assert writes["entity_pose"] is False
    assert writes["entity_drag"] is False
    assert writes["entity_attachment"] is False


@pytest.mark.asyncio
async def test_kinematics_descriptor_and_ik_use_only_the_public_application_facade(
    fake: FakeApplication,
) -> None:
    assert isinstance(fake.kinematics, FakeKinematics)
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        descriptor = await client.get("/api/v1/kinematics/descriptor")
        assert descriptor.status_code == 200
        assert descriptor.json()["descriptor"] | {"config_schema": {}} == {
            "api_version": "fastsim-kinematics-solver/1",
            "solver_id": "kinematics-solver://fastsim/test",
            "solver_version": "1.0.0",
            "model_formats": ["urdf"],
            "joint_types": ["revolute"],
            "collision_modes": ["none"],
            "supports_virtual_joints": False,
            "supports_multi_arm_chains": True,
            "supports_closed_chains": False,
            "supports_multiple_solutions": False,
            "supports_warm_start": True,
            "supports_fk_diagnostics": False,
            "cooperative_cancellation": True,
            "algorithms": ["test-dls"],
            "config_schema": {},
            "distribution": "fastsim-test-kinematics",
            "distribution_version": "1.0.0",
            "entry_point_name": "kinematics-solver://fastsim/test",
            "entry_point_value": "tests:factory",
        }
        solved = await client.post(
            "/api/v1/kinematics/ik",
            json={
                "robot": "droid",
                "base_frame": "base_link",
                "tip_frame": "gripper_center",
                "xyz_m": [0.4, 0.1, 0.8],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                "request_id": "agent-layout-1",
                "timeout_s": 0.5,
                "seed": 7,
            },
        )
    assert solved.status_code == 200
    payload = solved.json()
    assert payload["schema"] == "fastsim-ik-solve-result/1"
    assert payload["status"] == "success"
    assert payload["request_id"] == "agent-layout-1"
    assert payload["generation"] == 2
    assert payload["solutions"][0]["joints"] == {
        "joint_ids": ["joint1", "joint2"],
        "positions": [0.25, -0.5],
        "units": ["rad", "rad"],
    }
    assert fake.kinematics.calls[0]["robot"] == "droid"
    assert fake.kinematics.calls[0]["seed"] == 7


@pytest.mark.asyncio
async def test_kinematics_unavailable_validation_and_public_error_mapping() -> None:
    unavailable = FakeApplication(optional_reads=False)
    api = create_http_app(unavailable)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        capabilities = (await client.get("/api/v1/capabilities")).json()
        assert capabilities["computes"]["kinematics_ik"] is False
        missing = await client.post(
            "/api/v1/kinematics/ik",
            json={
                "robot": "droid",
                "base_frame": "base_link",
                "tip_frame": "tool",
                "xyz_m": [0.0, 0.0, 0.0],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
            },
        )
        assert missing.status_code == 501
        invalid = await client.post(
            "/api/v1/kinematics/ik",
            json={
                "robot": "droid",
                "base_frame": "base_link",
                "tip_frame": "tool",
                "xyz_m": [0.0, 0.0, 0.0],
                "quat_xyzw": [0.0, 0.0, 0.0, 0.0],
            },
        )
        assert invalid.status_code == 422

    failing = FakeApplication()
    assert isinstance(failing.kinematics, FakeKinematics)
    failing.kinematics.error = KinematicsSolveError(
        KinematicsSolveErrorCode.ENTITY_NOT_FOUND,
        "robot entity is absent",
        request_id="missing-robot",
        run_id="demo",
        generation=2,
        entity_id="robots.missing",
    )
    error_api = create_http_app(failing)
    async with error_api.router.lifespan_context(error_api), await _client(error_api) as client:
        await _prepare_run(client)
        response = await client.post(
            "/api/v1/kinematics/ik",
            json={
                "robot": "robots.missing",
                "base_frame": "base_link",
                "tip_frame": "tool",
                "xyz_m": [0.0, 0.0, 0.0],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
            },
        )
    assert response.status_code == 404
    assert response.json()["error"] == {
        "code": "kinematics_entity_not_found",
        "message": "robot entity is absent",
        "retryable": False,
        "details": {
            "request_id": "missing-robot",
            "run_id": "demo",
            "generation": 2,
            "entity_id": "robots.missing",
        },
    }


@pytest.mark.asyncio
async def test_application_snapshot_scenario_sections_and_absent_optionals(fake: FakeApplication) -> None:
    from fastsim.api import ApplicationSnapshot, ApplicationState
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    fake.snapshot_value = ApplicationSnapshot(
        run_id="snapshot-run",
        plan_digest="a" * 64,
        state=ApplicationState.READY,
        runtime=RuntimeSnapshot(
            run_id="snapshot-run",
            state=RuntimeState.READY,
            tick=18,
            sim_time_seconds=0.3,
            wall_time_seconds=1.5,
            generation=2,
        ),
        plugins=None,
        failures=(),
        application_thread_id=123,
    )
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        snapshot = (await client.get("/api/v1/run/snapshot")).json()["snapshot"]
        assert snapshot["run_id"] == "snapshot-run"
        assert snapshot["runtime"]["tick"] == 18
        summary = (await client.get("/api/v1/scenario")).json()
        assert summary == {
            "digest": "d" * 64,
            "sections": {"source": True, "scene": True, "behavior": True, "evaluation": True},
        }
        for section in ("source", "scene", "behavior", "evaluation"):
            response = await client.get(f"/api/v1/scenario/{section}")
            assert response.status_code == 200
            assert response.json()["digest"] == "d" * 64
            assert section in response.json()

    fake.scenario = SimpleNamespace(
        source={"use": "scenario://demo/minimal"},
        scene={"objects": {}},
        behavior=None,
        evaluation=None,
        digest="e" * 64,
    )
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        assert (await client.get("/api/v1/scenario")).json()["sections"] == {
            "source": True,
            "scene": True,
            "behavior": False,
            "evaluation": False,
        }
        for section in ("behavior", "evaluation"):
            response = await client.get(f"/api/v1/scenario/{section}")
            assert response.status_code == 404
            assert response.json()["error"]["code"] == "scenario_section_absent"


@pytest.mark.asyncio
async def test_plugin_status_and_event_cursor_filtering(fake: FakeApplication) -> None:
    from fastsim.api import PublishedPluginEvent
    from fastsim.plugins import PluginHostSnapshot, PluginHostState

    fake.plugin_status_value = PluginHostSnapshot(
        run_id="plugin-run",
        plan_digest="a" * 64,
        state=PluginHostState.STARTED,
        event_sequence=5,
        instances=(),
        failures=(),
        active_task_count=0,
    )
    fake.plugin_events_value = tuple(
        PublishedPluginEvent(
            run_id="plugin-run",
            plan_digest="a" * 64,
            instance="model" if sequence % 2 else "record",
            topic="progress" if sequence < 5 else "finished",
            sequence=sequence,
            published_monotonic_ns=100 + sequence,
            payload=MappingProxyType({"sequence": sequence}),
        )
        for sequence in range(1, 6)
    )
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        status = (await client.get("/api/v1/plugins/status")).json()["status"]
        assert status["run_id"] == "plugin-run"
        assert status["event_sequence"] == 5

        first = (await client.get("/api/v1/plugins/events", params={"limit": 2})).json()
        assert [event["sequence"] for event in first["events"]] == [1, 2]
        assert first["next_after_sequence"] == 2
        assert first["has_more"] is True
        second = (
            await client.get(
                "/api/v1/plugins/events",
                params={"after_sequence": first["next_after_sequence"], "limit": 2},
            )
        ).json()
        assert [event["sequence"] for event in second["events"]] == [3, 4]

        filtered = (
            await client.get(
                "/api/v1/plugins/events",
                params={"instance": "model", "topic": "progress", "limit": 10},
            )
        ).json()
        assert [event["sequence"] for event in filtered["events"]] == [1, 3]
        assert all(event["qualified_topic"] == "plugin/model/progress" for event in filtered["events"])

        assert (await client.get("/api/v1/plugins/events", params={"limit": 0})).status_code == 422


@pytest.mark.asyncio
async def test_plugin_instance_status_is_public_bounded_and_has_stable_errors(
    fake: FakeApplication,
) -> None:
    from fastsim.plugins import (
        PluginFactoryProvenance,
        PluginFailureRecord,
        PluginHostSnapshot,
        PluginHostState,
        PluginInstanceSnapshot,
        PluginInstanceState,
        PluginLifecyclePhase,
    )

    provenance = PluginFactoryProvenance(
        distribution="fastsim-plugin-model",
        distribution_version="1.2.3",
        entry_point="model",
        entry_point_value="fastsim_plugin_model.plugin:create_factory",
    )

    def host(*, failure: PluginFailureRecord | None = None) -> PluginHostSnapshot:
        return PluginHostSnapshot(
            run_id="plugin-run",
            plan_digest="a" * 64,
            state=PluginHostState.FAILED if failure is not None else PluginHostState.STARTED,
            event_sequence=7,
            instances=(
                PluginInstanceSnapshot(
                    instance="model",
                    role="control_producer",
                    plugin_id="plugin://demo/model",
                    plugin_version="1.2.3",
                    manifest_sha256="b" * 64,
                    variant="default",
                    provenance=provenance,
                    state=PluginInstanceState.FAILED if failure is not None else PluginInstanceState.STARTED,
                    active_task_count=0,
                    failure=failure,
                ),
            ),
            failures=() if failure is None else (failure,),
            active_task_count=0,
        )

    fake.plugin_status_value = host()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get("/api/v1/plugins/model/status")
        assert response.status_code == 200
        payload = response.json()
        assert payload == {
            "status": {
                "instance": "model",
                "role": "control_producer",
                "plugin_id": "plugin://demo/model",
                "plugin_version": "1.2.3",
                "manifest_sha256": "b" * 64,
                "variant": "default",
                "provenance": {
                    "distribution": "fastsim-plugin-model",
                    "distribution_version": "1.2.3",
                    "entry_point": "model",
                    "entry_point_value": "fastsim_plugin_model.plugin:create_factory",
                    "api_version": "fastsim-plugin-runtime/1",
                },
                "state": "started",
                "active_task_count": 0,
                "failure": None,
            },
            "host": {
                "run_id": "plugin-run",
                "plan_digest": "a" * 64,
                "state": "started",
                "event_sequence": 7,
            },
        }
        assert not {"access", "bindings", "config"}.intersection(payload["status"])

        missing = await client.get("/api/v1/plugins/missing/status")
        assert missing.status_code == 404
        assert missing.json()["error"]["code"] == "plugin_not_found"

        invalid = await client.get("/api/v1/plugins/%20/status")
        assert invalid.status_code == 422

        fake.plugin_status_value = None
        unavailable = await client.get("/api/v1/plugins/model/status")
        assert unavailable.status_code == 404
        assert unavailable.json()["error"]["code"] == "plugin_host_unavailable"

        secret = "private token at /opt/fastsim/internal/config.yaml"
        failure = PluginFailureRecord(
            instance="model",
            plugin_id="plugin://demo/model",
            phase=PluginLifecyclePhase.TASK,
            error_type="RuntimeError",
            message=secret,
            fatal=False,
        )
        fake.plugin_status_value = host(failure=failure)
        failed = await client.get("/api/v1/plugins/model/status")
        assert failed.status_code == 200
        failed_payload = failed.json()
        assert failed_payload["status"]["failure"]["message"] == "private token at <server-path>"
        assert secret not in repr(failed_payload)


@pytest.mark.asyncio
async def test_plugin_event_history_is_bounded_and_strictly_ordered(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    fake.plugin_events_value = (
        {"sequence": 2, "instance": "model", "topic": "progress"},
        {"sequence": 1, "instance": "model", "topic": "progress"},
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        unordered = await client.get("/api/v1/plugins/events")
        assert unordered.status_code == 500
        assert unordered.json()["error"]["code"] == "plugin_event_integrity"

    fake.plugin_events_value = tuple({} for _index in range(10_001))
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        oversized = await client.get("/api/v1/plugins/events")
        assert oversized.status_code == 413
        assert oversized.json()["error"]["code"] == "payload_too_large"


@pytest.mark.asyncio
async def test_control_state_forwards_the_public_deadline(fake: FakeApplication) -> None:
    fake.control.state_value = {"active": {"chunk_id": "chunk-1"}, "queue_depth": 2}
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get("/api/v1/control/state", params={"timeout_s": 1.25})
        assert response.status_code == 200
        assert response.json()["state"]["active"]["chunk_id"] == "chunk-1"
        assert fake.control.state_timeouts == [1.25]
        assert (await client.get("/api/v1/control/state", params={"timeout_s": 0})).status_code == 422


@pytest.mark.asyncio
async def test_operation_collection_is_bounded_pageable_and_filterable(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        for index in range(3):
            response = await client.post(
                "/api/v1/run/start",
                headers={"Idempotency-Key": f"start-page-{index}"},
            )
            assert (await _poll_terminal(client, response.json()["operation_id"]))["state"] == "succeeded"
            reset = await client.post("/api/v1/run/reset")
            await _poll_terminal(client, reset.json()["operation_id"])

        first = (
            await client.get(
                "/api/v1/operations",
                params={"kind": "lifecycle.start", "state": "succeeded", "limit": 2},
            )
        ).json()
        assert first["total"] == 3
        assert len(first["operations"]) == 2
        assert first["next_offset"] == 2
        assert all(item["kind"] == "lifecycle.start" for item in first["operations"])
        second = (
            await client.get(
                "/api/v1/operations",
                params={
                    "kind": "lifecycle.start",
                    "state": "succeeded",
                    "offset": first["next_offset"],
                    "limit": 2,
                },
            )
        ).json()
        assert len(second["operations"]) == 1
        assert second["next_offset"] is None
        assert (await client.get("/api/v1/operations", params={"limit": 0})).status_code == 422
        assert (await client.get("/api/v1/operations", params={"state": "unknown"})).status_code == 422


@pytest.mark.asyncio
async def test_planning_filters_are_canonical_bounded_and_call_each_facade_once(
    fake: FakeApplication,
) -> None:
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        scene = await client.get(
            "/api/v1/scene/catalog",
            params=[
                ("entity_id", "objects.z"),
                ("entity_id", "objects.a"),
                ("entity_id", "objects.z"),
                ("link_id", "links.tool"),
                ("kind", "rigid_body"),
                ("enabled", "true"),
            ],
        )
        assert scene.status_code == 200
        assert fake.scene is not None
        scene_query = fake.scene.catalog_queries[-1]
        assert scene_query.entity_ids == ("objects.a", "objects.z")
        assert scene_query.link_ids == ("links.tool",)
        assert scene_query.kinds == ("rigid_body",)
        assert scene_query.enabled is True

        entity_ids = [f"objects.item-{index:03d}" for index in range(32)]
        state = await client.get(
            "/api/v1/scene/state",
            params=[("entity_id", entity_id) for entity_id in reversed(entity_ids)],
        )
        assert state.status_code == 200
        assert len(fake.scene.state_queries) == 1
        assert fake.scene.state_queries[0].entity_ids == tuple(entity_ids)

        frames = await client.get(
            "/api/v1/frames/catalog",
            params=[("frame_id", "world"), ("entity_id", "robots.droid"), ("kind", "ee")],
        )
        assert frames.status_code == 200
        assert fake.frames is not None
        frame_query = fake.frames.catalog_queries[-1]
        assert frame_query.frame_ids == ("world",)
        assert frame_query.entity_ids == ("robots.droid",)
        assert tuple(kind.value for kind in frame_query.kinds) == ("ee",)

        for endpoint in ("catalog", "transforms"):
            response = await client.get(
                f"/api/v1/geometry/{endpoint}",
                params=[
                    ("entity_id", "robots.droid"),
                    ("motion_class", "dynamic"),
                    ("collision_layer", "robot"),
                    ("purpose", "collision"),
                    ("representation", "triangle_mesh"),
                ],
            )
            assert response.status_code == 200
        assert fake.geometry is not None
        geometry_query = fake.geometry.catalog_queries[-1]
        assert geometry_query.entity_ids == ("robots.droid",)
        assert tuple(value.value for value in geometry_query.motion_classes) == ("dynamic",)
        assert tuple(value.value for value in geometry_query.purposes) == ("collision",)
        assert tuple(value.value for value in geometry_query.representations) == ("triangle_mesh",)
        assert len(fake.geometry.catalog_queries) == 1
        assert len(fake.geometry.transform_queries) == 1

        invalid_enum = await client.get(
            "/api/v1/geometry/catalog",
            params={"representation": "backend-native-secret"},
        )
        assert invalid_enum.status_code == 422
        assert invalid_enum.json()["error"]["code"] == "invalid_request"
        assert "triangle_mesh" in invalid_enum.json()["error"]["choices"]
        too_many = await client.get(
            "/api/v1/scene/catalog",
            params=[("entity_id", f"objects.{index}") for index in range(257)],
        )
        assert too_many.status_code == 422
        assert too_many.json()["error"]["code"] == "invalid_request"


@pytest.mark.asyncio
async def test_transport_planning_gate_denies_before_calling_a_permissive_facade(fake: FakeApplication) -> None:
    class PermissiveScene:
        def __init__(self) -> None:
            self.calls = 0

        async def catalog(self, query: object | None = None) -> object:
            del query
            self.calls += 1
            return {"entities": [{"entity_id": "private.entity"}]}

    scene = PermissiveScene()
    fake.scene = scene
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=False))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        assert (await client.get("/api/v1/capabilities")).json()["reads"]["scene"] is False
        for route in (
            "/api/v1/scene/catalog",
            "/api/v1/scene/state",
            "/api/v1/frames/catalog",
            "/api/v1/frames/transform?source=world&target=robots.droid.ee",
            "/api/v1/geometry/capabilities",
            "/api/v1/geometry/catalog",
            "/api/v1/geometry/transforms",
            "/api/v1/geometry/resources/objects/cube/collision",
        ):
            response = await client.get(route)
            assert response.status_code == 501, route
            assert response.json()["error"]["code"] == "planning_reads_disabled", route

    assert scene.calls == 0
    assert fake.frames is not None
    assert fake.frames.catalog_queries == []
    assert fake.frames.transform_calls == []
    assert fake.geometry is not None
    assert fake.geometry.catalog_queries == []
    assert fake.geometry.transform_queries == []
    assert fake.geometry.resolve_calls == []


@pytest.mark.asyncio
async def test_geometry_catalog_transforms_resource_ranges_and_lease_cleanup(fake: FakeApplication) -> None:
    from fastsim.api import GeometryRepresentation

    geometry_id, payload = _install_geometry_values(fake)
    assert fake.geometry is not None
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        capabilities = (await client.get("/api/v1/geometry/capabilities")).json()["capabilities"]
        assert capabilities["representations"] == ["triangle_mesh"]
        catalog = (await client.get("/api/v1/geometry/catalog")).json()
        assert catalog["entries"][0]["geometry_id"] == geometry_id
        transforms = (await client.get("/api/v1/geometry/transforms")).json()["transforms"]
        assert transforms["transforms"][0]["world_pose"]["xyz_m"] == [0.1, 0.2, 0.3]

        full = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            params={"representation": "triangle_mesh"},
        )
        assert full.status_code == 200
        assert full.content == payload
        assert full.headers["content-type"] == "application/octet-stream"
        assert full.headers["x-fastsim-geometry-id"] == geometry_id
        assert full.headers["x-fastsim-total-bytes"] == str(len(payload))
        assert "content-range" not in full.headers
        assert fake.geometry.resolve_calls[-1] == (geometry_id, GeometryRepresentation.TRIANGLE_MESH)
        assert fake.geometry.leases[-1].read_calls == [(0, len(payload))]
        assert fake.geometry.leases[-1].close_calls == 1
        exposed = repr(dict(full.headers)).lower() + repr(full.content).lower()
        assert "private-lease-token" not in exposed
        assert "private-provider-locator" not in exposed

        partial = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            params={"offset": 7, "length": 11},
        )
        assert partial.status_code == 206
        assert partial.content == payload[7:18]
        assert partial.headers["content-range"] == f"bytes 7-17/{len(payload)}"
        assert fake.geometry.leases[-1].read_calls == [(7, 11)]
        assert fake.geometry.leases[-1].close_calls == 1

        standard_range = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            headers={"Range": "bytes=9-19"},
        )
        assert standard_range.status_code == 206
        assert standard_range.content == payload[9:20]
        assert standard_range.headers["accept-ranges"] == "bytes"
        assert standard_range.headers["content-range"] == f"bytes 9-19/{len(payload)}"
        assert fake.geometry.leases[-1].read_calls == [(9, 11)]
        assert fake.geometry.leases[-1].close_calls == 1

        suffix_range = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            headers={"Range": "bytes=-8"},
        )
        assert suffix_range.status_code == 206
        assert suffix_range.content == payload[-8:]
        assert suffix_range.headers["content-range"] == f"bytes 40-47/{len(payload)}"

        lease_count = len(fake.geometry.leases)
        conflict = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            params={"offset": 1, "length": 2},
            headers={"Range": "bytes=9-19"},
        )
        assert conflict.status_code == 422
        assert conflict.json()["error"]["code"] == "conflicting_resource_range"
        assert len(fake.geometry.leases) == lease_count

        outside = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            headers={"Range": f"bytes={len(payload)}-{len(payload) + 10}"},
        )
        assert outside.status_code == 416
        assert outside.json()["error"]["code"] == "invalid_resource_range"
        assert outside.headers["content-range"] == f"bytes */{len(payload)}"
        assert fake.geometry.leases[-1].read_calls == []
        assert fake.geometry.leases[-1].close_calls == 1

        multiple = await client.get(
            f"/api/v1/geometry/resources/{geometry_id}",
            headers={"Range": "bytes=0-1,4-5"},
        )
        assert multiple.status_code == 416
        assert multiple.json()["error"]["code"] == "invalid_resource_range"
        assert multiple.headers["content-range"] == f"bytes */{len(payload)}"
        assert fake.geometry.leases[-1].read_calls == []
        assert fake.geometry.leases[-1].close_calls == 1


@pytest.mark.asyncio
async def test_raw_rgb_png_exact_pixels_metadata_timeouts_and_openapi(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        raw = await client.get(
            "/api/v1/cameras/sensors.front/rgb",
            params={"timeout_s": 1.25},
        )
        assert raw.status_code == 200
        assert raw.content == bytes(range(12))
        assert raw.headers["content-type"] == "application/vnd.fastsim.rgb24"
        assert raw.headers["x-fastsim-width"] == "2"
        assert raw.headers["x-fastsim-height"] == "2"
        assert raw.headers["x-fastsim-generation"] == "2"
        assert raw.headers["x-fastsim-tick"] == "18"
        assert raw.headers["x-fastsim-dtype"] == "uint8"
        assert raw.headers["x-fastsim-shape"] == "2,2,3"

        png = await client.get(
            "/api/v1/cameras/sensors.front/png",
            params={"timeout_s": 2.5},
        )
        assert png.status_code == 200
        assert png.headers["content-type"] == "image/png"
        assert png.headers["x-fastsim-generation"] == raw.headers["x-fastsim-generation"]
        assert _decode_rgb_png(png.content) == (2, 2, bytes(range(12)))

        jpeg = await client.get(
            "/api/v1/cameras/sensors.front/jpeg",
            params={"quality": 85, "timeout_s": 0.75},
        )
        assert jpeg.status_code == 200
        assert jpeg.headers["content-type"] == "image/jpeg"
        assert jpeg.headers["x-fastsim-encoding"] == "jpeg"
        assert jpeg.headers["x-fastsim-jpeg-quality"] == "85"
        assert jpeg.headers["x-fastsim-generation"] == raw.headers["x-fastsim-generation"]
        assert jpeg.content.startswith(b"\xff\xd8") and jpeg.content.endswith(b"\xff\xd9")
        from PIL import Image

        with Image.open(io.BytesIO(jpeg.content)) as decoded:
            assert decoded.mode == "RGB"
            assert decoded.size == (2, 2)
        assert fake.camera_timeouts == [1.25, 2.5, 0.75]
        assert (await client.get("/api/v1/cameras/sensors.front/jpeg", params={"quality": 39})).status_code == 422
        assert (await client.get("/api/v1/cameras/sensors.front/jpeg", params={"quality": 96})).status_code == 422

        openapi = (await client.get("/api/v1/openapi.json")).json()
        paths = openapi["paths"]
        assert (
            "application/vnd.fastsim.rgb24"
            in paths["/api/v1/cameras/{entity_id}/rgb"]["get"]["responses"]["200"]["content"]
        )
        assert "image/png" in paths["/api/v1/cameras/{entity_id}/png"]["get"]["responses"]["200"]["content"]
        assert "image/jpeg" in paths["/api/v1/cameras/{entity_id}/jpeg"]["get"]["responses"]["200"]["content"]
        assert (
            "application/vnd.fastsim.particle-fluid-f64"
            in paths["/api/v1/fluids/{entity_id}/particles"]["get"]["responses"]["200"]["content"]
        )
        assert (
            "application/vnd.fastsim.deformable-f64"
            in paths["/api/v1/deformables/{entity_id}/nodes"]["get"]["responses"]["200"]["content"]
        )
        assert (
            "application/octet-stream"
            in paths["/api/v1/geometry/resources/{geometry_id}"]["get"]["responses"]["206"]["content"]
        )
        assert "429" in paths["/api/v1/state"]["get"]["responses"]


@pytest.mark.asyncio
async def test_camera_public_timeout_is_mapped_and_private_message_is_hidden(fake: FakeApplication) -> None:
    from fastsim.api import SimulationQueryError, SimulationQueryErrorCode

    observed: list[tuple[str, float | None]] = []

    async def timeout_camera(entity_id: str, timeout: float | None = None) -> object:
        observed.append((entity_id, timeout))
        raise SimulationQueryError(
            SimulationQueryErrorCode.TIMEOUT,
            "private renderer deadline trace",
            entity_id=entity_id,
        )

    fake.camera_rgb = timeout_camera  # type: ignore[method-assign]
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get(
            "/api/v1/cameras/sensors.front/png",
            params={"timeout_s": 0.25},
        )
        assert response.status_code == 504
        assert response.json()["error"]["code"] == "simulation_timeout"
        assert "private renderer" not in response.text
        assert observed == [("sensors.front", 0.25)]


@pytest.mark.asyncio
async def test_particle_fluid_binary_layout_and_metadata(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get(
            "/api/v1/fluids/fluids.water/particles",
            params={"timeout_s": 0.75},
        )
        assert response.status_code == 200
        assert response.headers["content-type"] == "application/vnd.fastsim.particle-fluid-f64"
        assert response.headers["x-fastsim-particle-count"] == "2"
        assert response.headers["x-fastsim-shape"] == "2,3"
        assert response.headers["x-fastsim-layout"] == "positions_xyz_then_velocities_xyz"
        assert response.headers["x-fastsim-dtype"] == "float64"
        assert response.headers["x-fastsim-byte-order"] == "little"
        assert struct.unpack("<12d", response.content) == pytest.approx(
            (0.0, 0.1, 0.2, 1.0, 1.1, 1.2, 0.3, 0.4, 0.5, 1.3, 1.4, 1.5)
        )
        assert fake.fluid_timeouts == [0.75]


@pytest.mark.asyncio
async def test_deformable_binary_layout_and_metadata(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get(
            "/api/v1/deformables/deformables.cloth/nodes",
            params={"timeout_s": 0.75},
        )
        assert response.status_code == 200
        assert response.headers["content-type"] == "application/vnd.fastsim.deformable-f64"
        assert response.headers["x-fastsim-node-count"] == "2"
        assert response.headers["x-fastsim-shape"] == "2,3"
        assert response.headers["x-fastsim-layout"] == "positions_xyz_then_velocities_xyz"
        assert response.headers["x-fastsim-dtype"] == "float64"
        assert response.headers["x-fastsim-byte-order"] == "little"
        assert struct.unpack("<12d", response.content) == pytest.approx(
            (0.0, 0.1, 1.0, 0.2, 0.3, 1.0, 0.0, 0.0, -0.1, 0.0, 0.0, -0.2)
        )
        assert fake.deformable_timeouts == [0.75]


@pytest.mark.asyncio
async def test_request_concurrency_returns_429_and_releases_permits(fake: FakeApplication) -> None:
    fake.state_started = asyncio.Event()
    fake.state_hold = asyncio.Event()
    api = create_http_app(fake, settings=ServerSettings(max_in_flight_requests=1))
    async with (
        api.router.lifespan_context(api),
        await _client(api) as first_client,
        await _client(api) as second_client,
    ):
        await _prepare_run(first_client)
        held_request = asyncio.create_task(first_client.get("/api/v1/state"))
        await asyncio.wait_for(fake.state_started.wait(), 1.0)
        rejected = await second_client.get("/health/live")
        assert rejected.status_code == 429
        assert rejected.json()["error"]["code"] == "request_capacity_exhausted"
        assert rejected.json()["error"]["retryable"] is True
        fake.state_hold.set()
        assert (await held_request).status_code == 200
        assert (await second_client.get("/health/live")).status_code == 200

        fake.state_error = ApiError(503, "test_failure", "bounded public failure")
        failed = await second_client.get("/api/v1/state")
        assert failed.status_code == 503
        fake.state_error = None
        assert (await second_client.get("/api/v1/state")).status_code == 200


@pytest.mark.asyncio
async def test_terminal_run_close_keeps_http_history_and_closes_application_once() -> None:
    class CloseAwareApplication(FakeApplication):
        def __init__(self) -> None:
            super().__init__()
            self.close_timeouts: list[float | None] = []

        async def close(self, timeout: float | None = None) -> None:
            self.close_timeouts.append(timeout)

    fake = CloseAwareApplication()
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=0.5))
    operation_id = ""
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/close",
            headers={"Idempotency-Key": "close-one-run"},
        )
        assert response.status_code == 202
        operation_id = response.json()["operation_id"]
        terminal = await _poll_terminal(client, operation_id)
        assert terminal["state"] == "succeeded"
        assert terminal["result"] == {"action": "close", "count": 1}
        assert fake.calls == ["stop"]
        assert fake.close_timeouts == [0.5]
        assert (await client.get("/health/live")).status_code == 200
        assert (await client.get("/health/ready")).status_code == 503
        assert (await client.get(f"/api/v1/operations/{operation_id}")).status_code == 200
        unavailable = await client.get("/api/v1/state")
        assert unavailable.status_code == 503
        assert unavailable.json()["error"]["code"] == "data_plane_unavailable"
    assert fake.close_timeouts == [0.5]
    assert fake.exited == 0


@pytest.mark.asyncio
async def test_shutdown_waits_for_control_release_before_closing_the_application(fake: FakeApplication) -> None:
    release_started = asyncio.Event()
    release_hold = asyncio.Event()
    fake.control.hold = True
    fake.control.operation_factory = lambda operation_id, held: FakeOperation(
        operation_id,
        held=held,
        release_started=release_started,
        release_hold=release_hold,
        trace=fake.trace,
    )
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=1.0))

    async with api.router.lifespan_context(api), await _client(api) as client:
        submitted = await client.post(
            "/api/v1/control/joint-paths",
            json=_joint_request(),
            headers={"Idempotency-Key": "shutdown-release-drain"},
        )
        assert submitted.status_code == 202
        deadline = asyncio.get_running_loop().time() + 1.0
        while not fake.control.operations and asyncio.get_running_loop().time() < deadline:
            await asyncio.sleep(0)
        assert len(fake.control.operations) == 1

        close_task = asyncio.create_task(api.state.fastsim_controller.close())
        try:
            await asyncio.wait_for(release_started.wait(), 1.0)
            await asyncio.sleep(0)
            assert "lifecycle.stop.started" not in fake.trace
        finally:
            release_hold.set()
        await asyncio.wait_for(close_task, 1.0)

    assert fake.trace.index("control.release.finished") < fake.trace.index("lifecycle.stop.started")
    assert fake.control.operations[0].release_calls == 1


@pytest.mark.asyncio
@pytest.mark.parametrize("action", ("stop", "close"))
async def test_terminal_lifecycle_drains_control_through_release_before_stopping(
    fake: FakeApplication,
    action: str,
) -> None:
    fake.control.hold = True
    fake.control.operation_factory = lambda operation_id, held: FakeOperation(
        operation_id,
        held=held,
        trace=fake.trace,
    )
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=1.0))

    async with api.router.lifespan_context(api), await _client(api) as client:
        if action == "stop":
            await _start_run(client)
        submitted = await client.post(
            "/api/v1/control/joint-paths",
            json=_joint_request(),
            headers={"Idempotency-Key": f"{action}-drain-control"},
        )
        assert submitted.status_code == 202
        deadline = asyncio.get_running_loop().time() + 1.0
        while not fake.control.operations and asyncio.get_running_loop().time() < deadline:
            await asyncio.sleep(0)
        assert len(fake.control.operations) == 1

        terminal_request = await client.post(
            f"/api/v1/run/{action}",
            headers={"Idempotency-Key": f"terminal-{action}-drain"},
        )
        assert terminal_request.status_code == 202
        terminal = await _poll_terminal(client, terminal_request.json()["operation_id"])
        assert terminal["state"] == "succeeded"

    assert fake.control.operations[0].cancel_calls == 1
    assert fake.control.operations[0].release_calls == 1
    assert fake.trace.index("control.release.finished") < fake.trace.index("lifecycle.stop.started")


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("action", "held_endpoint"),
    (
        ("reset", "/api/v1/cameras/sensors.front/rgb"),
        ("stop", "/api/v1/scene/state"),
        ("close", "/api/v1/cameras/sensors.front/rgb"),
    ),
)
async def test_terminal_lifecycle_waits_for_admitted_application_reads(
    fake: FakeApplication,
    action: str,
    held_endpoint: str,
) -> None:
    read_started = asyncio.Event()
    release_read = asyncio.Event()
    fake.lifecycle_started = asyncio.Event()

    if held_endpoint.startswith("/api/v1/cameras"):

        async def held_camera(entity_id: str, timeout: float | None = None) -> RgbFrame:
            del timeout
            assert entity_id == "sensors.front"
            read_started.set()
            await release_read.wait()
            return RgbFrame(bytes(range(12)), width=2, height=2, generation=2, tick=18)

        fake.camera_rgb = held_camera  # type: ignore[method-assign]
    else:
        assert fake.scene is not None

        async def held_scene_state(query: object | None = None) -> dict[str, object]:
            del query
            read_started.set()
            await release_read.wait()
            return {"generation": 2, "tick": 18, "objects.block.pose": [0.0, 0.0, 0.5]}

        fake.scene.state = held_scene_state  # type: ignore[method-assign]

    api = create_http_app(
        fake,
        settings=ServerSettings(query_timeout_s=2.0, shutdown_timeout_s=1.0, planning_reads_enabled=True),
    )
    async with (
        api.router.lifespan_context(api),
        await _client(api) as read_client,
        await _client(api) as control_client,
    ):
        await _prepare_run(control_client)
        if action == "stop":
            started = await control_client.post("/api/v1/run/start")
            assert started.status_code == 202
            assert (await _poll_terminal(control_client, started.json()["operation_id"]))[
                "state"
            ] == "succeeded"
        fake.lifecycle_started.clear()
        held_read = asyncio.create_task(read_client.get(held_endpoint))
        await asyncio.wait_for(read_started.wait(), 0.5)

        terminal_request = await control_client.post(
            f"/api/v1/run/{action}",
            headers={"Idempotency-Key": f"read-drain-{action}"},
        )
        assert terminal_request.status_code == 202
        operation_id = terminal_request.json()["operation_id"]
        await asyncio.sleep(0)
        assert fake.lifecycle_started is not None
        assert not fake.lifecycle_started.is_set()

        rejected = await control_client.get("/api/v1/state")
        assert rejected.status_code == 503
        assert rejected.json()["error"]["code"] == "data_plane_unavailable"
        assert (await control_client.get("/health/live")).status_code == 200
        operation = await control_client.get(f"/api/v1/operations/{operation_id}")
        assert operation.status_code == 200
        assert operation.json()["state"] in {"queued", "running"}

        release_read.set()
        assert (await asyncio.wait_for(held_read, 0.5)).status_code == 200
        terminal = await _poll_terminal(control_client, operation_id)
        assert terminal["state"] == "succeeded"
        assert fake.lifecycle_started.is_set()

        if action == "reset":
            assert (await control_client.get("/api/v1/state")).status_code == 200


@pytest.mark.asyncio
@pytest.mark.parametrize("action", ("reset", "stop", "close"))
async def test_terminal_read_drain_timeout_fails_without_touching_the_application_and_is_retryable(
    fake: FakeApplication,
    action: str,
) -> None:
    fake.state_started = asyncio.Event()
    fake.state_hold = asyncio.Event()
    fake.lifecycle_started = asyncio.Event()
    api = create_http_app(
        fake,
        settings=ServerSettings(query_timeout_s=1.0, shutdown_timeout_s=0.1),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        if action == "stop":
            started = await client.post("/api/v1/run/start")
            assert started.status_code == 202
            assert (await _poll_terminal(client, started.json()["operation_id"]))[
                "state"
            ] == "succeeded"
        fake.lifecycle_started.clear()
        held_read = asyncio.create_task(client.get("/api/v1/state"))
        await asyncio.wait_for(fake.state_started.wait(), 0.5)
        request = await client.post(
            f"/api/v1/run/{action}",
            headers={"Idempotency-Key": f"read-drain-timeout-{action}"},
        )
        terminal = await _poll_terminal(client, request.json()["operation_id"])
        assert terminal["state"] == "failed"
        assert terminal["error_code"] == "operation_timeout"
        assert fake.lifecycle_started is not None
        assert not fake.lifecycle_started.is_set()
        assert (await client.get("/health/ready")).status_code == 200

        fake.state_hold.set()
        assert (await asyncio.wait_for(held_read, 0.5)).status_code == 200
        assert (await client.get("/api/v1/state")).status_code == 200

        retry = await client.post(
            f"/api/v1/run/{action}",
            headers={"Idempotency-Key": f"read-drain-retry-{action}"},
        )
        assert retry.status_code == 202
        assert (await _poll_terminal(client, retry.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_reset_drains_active_control_before_resetting_the_simulator(fake: FakeApplication) -> None:
    fake.control.hold = True
    fake.control.operation_factory = lambda operation_id, held: FakeOperation(
        operation_id,
        held=held,
        trace=fake.trace,
    )
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=1.0))

    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        submitted = await client.post(
            "/api/v1/control/joint-paths",
            json=_joint_request(),
            headers={"Idempotency-Key": "reset-drain-control"},
        )
        assert submitted.status_code == 202
        deadline = asyncio.get_running_loop().time() + 1.0
        while not fake.control.operations and asyncio.get_running_loop().time() < deadline:
            await asyncio.sleep(0)
        assert len(fake.control.operations) == 1

        reset = await client.post(
            "/api/v1/run/reset",
            headers={"Idempotency-Key": "reset-after-control"},
        )
        assert reset.status_code == 202
        reset_terminal = await _poll_terminal(client, reset.json()["operation_id"])
        assert reset_terminal["state"] == "succeeded"

    assert fake.control.operations[0].cancel_calls == 1
    assert fake.control.operations[0].release_calls == 1
    assert fake.trace.index("control.release.finished") < fake.trace.index("lifecycle.reset.started")


@pytest.mark.asyncio
async def test_failed_stop_restores_admission_and_still_allows_terminal_close(fake: FakeApplication) -> None:
    fake.lifecycle_errors["stop"] = [RuntimeError("private /srv/assets/failed.usd")]
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=0.5))

    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        started = await client.post("/api/v1/run/start")
        assert started.status_code == 202
        assert (await _poll_terminal(client, started.json()["operation_id"]))["state"] == "succeeded"
        failed_stop = await client.post(
            "/api/v1/run/stop",
            headers={"Idempotency-Key": "recoverable-stop-failure"},
        )
        assert failed_stop.status_code == 202
        failed_terminal = await _poll_terminal(client, failed_stop.json()["operation_id"])
        assert failed_terminal["state"] == "failed"
        assert "/srv/assets" not in repr(failed_terminal)

        readiness = await client.get("/health/ready")
        assert readiness.status_code == 200
        assert (await client.get("/api/v1/state")).status_code == 200

        close = await client.post(
            "/api/v1/run/close",
            headers={"Idempotency-Key": "close-after-stop-failure"},
        )
        assert close.status_code == 202
        close_terminal = await _poll_terminal(client, close.json()["operation_id"])
        assert close_terminal["state"] == "succeeded"


@pytest.mark.asyncio
async def test_lifecycle_transition_replays_exact_request_and_rejects_new_mutations(fake: FakeApplication) -> None:
    fake.lifecycle_started = asyncio.Event()
    api = create_http_app(fake)

    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        fake.lifecycle_started.clear()
        fake.lifecycle_hold = asyncio.Event()
        reset = await client.post(
            "/api/v1/run/reset",
            headers={"Idempotency-Key": "held-reset"},
        )
        assert reset.status_code == 202
        await asyncio.wait_for(fake.lifecycle_started.wait(), 0.5)

        try:
            replay = await asyncio.wait_for(
                client.post(
                    "/api/v1/run/reset",
                    headers={"Idempotency-Key": "held-reset"},
                ),
                0.5,
            )
            assert replay.status_code == 202
            assert replay.json()["operation_id"] == reset.json()["operation_id"]
            assert replay.json()["duplicate"] is True

            lifecycle_conflict = await asyncio.wait_for(
                client.post(
                    "/api/v1/run/pause",
                    headers={"Idempotency-Key": "pause-during-reset"},
                ),
                0.5,
            )
            assert lifecycle_conflict.status_code == 409
            assert lifecycle_conflict.json()["error"]["code"] == "lifecycle_transition_in_progress"

            control_conflict = await asyncio.wait_for(
                client.post(
                    "/api/v1/control/joint-paths",
                    json=_joint_request(),
                    headers={"Idempotency-Key": "control-during-reset"},
                ),
                0.5,
            )
            assert control_conflict.status_code == 409
            assert control_conflict.json()["error"]["code"] == "lifecycle_transition_in_progress"
            readiness = await client.get("/health/ready")
            assert readiness.status_code == 503
            assert readiness.json() == {
                "status": "not_ready",
                "application_opened": True,
                "accepting_work": False,
            }
        finally:
            fake.lifecycle_hold.set()
        terminal = await _poll_terminal(client, reset.json()["operation_id"])
        assert terminal["state"] == "succeeded"
        accepted_after_reset = await client.post(
            "/api/v1/control/joint-paths",
            json=_joint_request(),
            headers={"Idempotency-Key": "control-after-reset"},
        )
        assert accepted_after_reset.status_code == 202
        assert (await _poll_terminal(client, accepted_after_reset.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_concurrent_cancel_requests_share_one_domain_cancel_callback(fake: FakeApplication) -> None:
    cancel_started = asyncio.Event()
    cancel_hold = asyncio.Event()

    class BlockingCancelOperation(FakeOperation):
        async def cancel(self, timeout: float | None = None) -> bool:
            del timeout
            self.cancel_calls += 1
            cancel_started.set()
            await cancel_hold.wait()
            self.done.set()
            return True

    fake.control.hold = True
    fake.control.operation_factory = lambda operation_id, held: BlockingCancelOperation(operation_id, held=held)
    api = create_http_app(fake, settings=ServerSettings(shutdown_timeout_s=1.0))
    async with api.router.lifespan_context(api), await _client(api) as first, await _client(api) as second:
        submitted = await first.post(
            "/api/v1/control/joint-paths",
            json=_joint_request(),
            headers={"Idempotency-Key": "one-domain-cancel"},
        )
        assert submitted.status_code == 202
        operation_id = submitted.json()["operation_id"]
        deadline = asyncio.get_running_loop().time() + 1.0
        while not fake.control.operations and asyncio.get_running_loop().time() < deadline:
            await asyncio.sleep(0)
        assert len(fake.control.operations) == 1

        first_cancel = asyncio.create_task(first.delete(f"/api/v1/operations/{operation_id}"))
        await asyncio.wait_for(cancel_started.wait(), 0.5)
        second_cancel = asyncio.create_task(second.delete(f"/api/v1/operations/{operation_id}"))
        try:
            await asyncio.sleep(0)
            assert fake.control.operations[0].cancel_calls == 1
        finally:
            cancel_hold.set()
        first_response, second_response = await asyncio.wait_for(
            asyncio.gather(first_cancel, second_cancel),
            0.5,
        )
        assert first_response.status_code == 200
        assert second_response.status_code == 200
        assert (await _poll_terminal(first, operation_id))["state"] == "cancelled"

    assert fake.control.operations[0].cancel_calls == 1
    assert fake.control.operations[0].release_calls == 1


@pytest.mark.asyncio
async def test_openapi_declares_bearer_security_and_binary_metadata_headers(fake: FakeApplication) -> None:
    token = "openapi-test-token-with-at-least-32-chars"
    api = create_http_app(fake, settings=ServerSettings(bearer_token=token, planning_reads_enabled=True))
    async with (
        api.router.lifespan_context(api),
        await _client(
            api,
            headers={"Authorization": f"Bearer {token}"},
        ) as client,
    ):
        document = (await client.get("/api/v1/openapi.json")).json()

    bearer = document["components"]["securitySchemes"]["BearerAuth"]
    assert bearer["type"] == "http"
    assert bearer["scheme"] == "bearer"
    assert document["security"] == [{"BearerAuth": []}]
    assert document["x-fastsim-application-open-timeout-seconds"] == 120.0
    assert document["x-fastsim-browser-access"] == {
        "crossOriginEnabled": False,
        "allowedOriginCount": 0,
        "credentials": False,
        "authenticationHeader": "Authorization",
    }
    for path in (
        "/api/v1/cameras/{entity_id}/rgb",
        "/api/v1/cameras/{entity_id}/png",
        "/api/v1/cameras/{entity_id}/jpeg",
        "/api/v1/fluids/{entity_id}/particles",
    ):
        headers = document["paths"][path]["get"]["responses"]["200"]["headers"]
        assert "X-FastSim-Run-Id" in headers
        assert "X-FastSim-Entity-Id" in headers
        assert "X-FastSim-Sim-Time-S" in headers
        assert "X-FastSim-Generation" in headers
        assert "X-FastSim-Tick" in headers
    geometry_responses = document["paths"]["/api/v1/geometry/resources/{geometry_id}"]["get"]["responses"]
    assert "Accept-Ranges" in geometry_responses["200"]["headers"]
    assert "Content-Range" in geometry_responses["206"]["headers"]
    assert "Content-Range" in geometry_responses["416"]["headers"]


@pytest.mark.asyncio
async def test_binary_frames_preserve_run_entity_and_simulation_time(fake: FakeApplication) -> None:
    from fastsim.runtime import CameraRgbFrame, ParticleFluidSnapshot

    async def camera(entity_id: str, timeout: float | None = None) -> CameraRgbFrame:
        del timeout
        return CameraRgbFrame(
            run_id="remote-run-7",
            generation=3,
            sim_tick=9,
            sim_time_s=0.15,
            entity_id=entity_id,
            width_px=2,
            height_px=2,
            data=bytes(range(12)),
        )

    async def fluid(entity_id: str, timeout: float | None = None) -> ParticleFluidSnapshot:
        del timeout
        return ParticleFluidSnapshot(
            run_id="remote-run-7",
            generation=3,
            sim_tick=9,
            sim_time_s=0.15,
            entity_id=entity_id,
            particle_count=2,
            positions_m=np.asarray(((0.0, 0.1, 0.2), (1.0, 1.1, 1.2)), dtype=np.float64),
            velocities_m_s=np.asarray(((0.3, 0.4, 0.5), (1.3, 1.4, 1.5)), dtype=np.float64),
        )

    fake.camera_rgb = camera  # type: ignore[method-assign]
    fake.particle_fluid = fluid  # type: ignore[method-assign]
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        responses = (
            await client.get("/api/v1/cameras/sensors.front/rgb"),
            await client.get("/api/v1/cameras/sensors.front/png"),
            await client.get("/api/v1/cameras/sensors.front/jpeg"),
            await client.get("/api/v1/fluids/fluids.water/particles"),
        )

    for response, entity_id in zip(
        responses,
        ("sensors.front", "sensors.front", "sensors.front", "fluids.water"),
        strict=True,
    ):
        assert response.status_code == 200
        assert response.headers["x-fastsim-run-id"] == "remote-run-7"
        assert response.headers["x-fastsim-entity-id"] == entity_id
        assert response.headers["x-fastsim-sim-time-s"] == "0.15"
        assert response.headers["x-fastsim-generation"] == "3"
        assert response.headers["x-fastsim-tick"] == "9"


@pytest.mark.asyncio
async def test_snapshot_and_plugin_failure_diagnostics_are_redacted(fake: FakeApplication) -> None:
    from fastsim.api import ApplicationFailureRecord, ApplicationSnapshot, ApplicationState
    from fastsim.plugins import PluginFailureRecord, PluginHostSnapshot, PluginHostState, PluginLifecyclePhase
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    secret = "failed to load /srv/private/assets/robot.usd?token=top-secret"
    plugin_failure = PluginFailureRecord(
        instance="model",
        plugin_id="plugin://demo/model",
        phase=PluginLifecyclePhase.START,
        error_type="RuntimeError",
        message=secret,
        fatal=True,
    )
    plugin_snapshot = PluginHostSnapshot(
        run_id="failure-run",
        plan_digest="a" * 64,
        state=PluginHostState.FAILED,
        event_sequence=1,
        instances=(),
        failures=(plugin_failure,),
        active_task_count=0,
    )
    fake.plugin_status_value = plugin_snapshot
    fake.snapshot_value = ApplicationSnapshot(
        run_id="failure-run",
        plan_digest="a" * 64,
        state=ApplicationState.FAILED,
        runtime=RuntimeSnapshot(
            run_id="failure-run",
            state=RuntimeState.FAILED,
            tick=0,
            sim_time_seconds=0.0,
            wall_time_seconds=0.1,
            generation=1,
        ),
        plugins=plugin_snapshot,
        failures=(
            ApplicationFailureRecord(
                operation="prepare",
                error_type="RuntimeError",
                message=secret,
                fatal=True,
            ),
        ),
        application_thread_id=123,
    )
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        plugin_status = (await client.get("/api/v1/plugins/status")).json()["status"]
        snapshot = (await client.get("/api/v1/run/snapshot")).json()["snapshot"]

    assert snapshot["failures"][0] == {
        "operation": "prepare",
        "error_type": "RuntimeError",
        "message": "failed to load <server-path>",
        "fatal": True,
    }
    assert snapshot["plugins"]["failures"][0]["message"] == "failed to load <server-path>"
    assert plugin_status["failures"][0]["message"] == "failed to load <server-path>"
    combined = repr((snapshot, plugin_status))
    assert "/srv/private" not in combined
    assert "top-secret" not in combined


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("route", "provider_path"),
    (
        ("/api/v1/run", "run_info"),
        ("/api/v1/run/snapshot", "snapshot"),
        ("/api/v1/state", "state"),
        ("/api/v1/control/targets", "control.targets"),
        ("/api/v1/control/state", "control.state"),
        ("/api/v1/plugins/status", "plugin_status"),
        ("/api/v1/plugins/events", "plugin_events"),
        ("/api/v1/scene/catalog", "scene.catalog"),
        ("/api/v1/scene/state", "scene.state"),
        ("/api/v1/frames/catalog", "frames.catalog"),
        ("/api/v1/frames/transform?source=world&target=robots.droid.ee", "frames.transform"),
        ("/api/v1/geometry/capabilities", "geometry.capabilities"),
        ("/api/v1/geometry/catalog", "geometry.catalog"),
        ("/api/v1/geometry/transforms", "geometry.transforms"),
        ("/api/v1/geometry/resources/objects/cube/collision", "geometry.resolve"),
        ("/api/v1/cameras/sensors.front/rgb", "camera_rgb"),
        ("/api/v1/fluids/fluids.water/particles", "particle_fluid"),
    ),
)
async def test_all_remote_reads_share_the_bounded_query_deadline(
    route: str,
    provider_path: str,
) -> None:
    fake = FakeApplication()
    cancelled = asyncio.Event()

    async def blocked(*args: object, **kwargs: object) -> object:
        del args, kwargs
        try:
            await asyncio.Event().wait()
        finally:
            cancelled.set()

    owner: object = fake
    parts = provider_path.split(".")
    for part in parts[:-1]:
        owner = getattr(owner, part)
    setattr(owner, parts[-1], blocked)
    api = create_http_app(
        fake,
        settings=ServerSettings(
            planning_reads_enabled=True,
            query_timeout_s=0.1,
        ),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get(route)

    assert response.status_code == 504
    assert response.json()["error"]["code"] == "query_timeout"
    await asyncio.wait_for(cancelled.wait(), 0.5)


@pytest.mark.asyncio
@pytest.mark.parametrize("blocked_phase", ("descriptor", "read", "close"))
async def test_every_geometry_lease_phase_obeys_the_query_deadline(blocked_phase: str) -> None:
    fake = FakeApplication()
    geometry_id, payload = _install_geometry_values(fake)
    assert fake.geometry is not None
    assert fake.geometry.descriptor is not None
    cancelled = asyncio.Event()

    class PhaseLease(FakeGeometryLease):
        async def _block(self) -> None:
            try:
                await asyncio.Event().wait()
            finally:
                cancelled.set()

        async def descriptor(self) -> object:
            if blocked_phase == "descriptor":
                await self._block()
            return await super().descriptor()

        async def read(self, offset: int, length: int) -> bytes:
            if blocked_phase == "read":
                await self._block()
            return await super().read(offset, length)

        async def close(self) -> bool:
            if blocked_phase == "close":
                await self._block()
            return await super().close()

    lease = PhaseLease(fake.geometry.descriptor, payload)

    async def resolve(geometry_id_value: str, representation: object | None = None) -> PhaseLease:
        del representation
        assert geometry_id_value == geometry_id
        return lease

    fake.geometry.resolve = resolve  # type: ignore[method-assign]
    api = create_http_app(
        fake,
        settings=ServerSettings(planning_reads_enabled=True, query_timeout_s=0.1),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.get(f"/api/v1/geometry/resources/{geometry_id}")

    assert response.status_code == 504
    assert response.json()["error"]["code"] == "query_timeout"
    await asyncio.wait_for(cancelled.wait(), 0.5)


@pytest.mark.asyncio
async def test_planning_catalogs_have_deterministic_bounded_pagination(fake: FakeApplication) -> None:
    assert fake.scene is not None
    assert fake.frames is not None
    assert fake.geometry is not None
    fake.scene.catalog_value = {
        "run_id": "page-run",
        "entities": [{"entity_id": f"objects.{index}"} for index in range(5)],
        "links": [{"link_id": f"links.{index}"} for index in range(4)],
        "articulations": [{"entity_id": f"articulations.{index}"} for index in range(3)],
    }
    fake.frames.catalog_value = {
        "run_id": "page-run",
        "frames": [{"frame_id": f"frame.{index}"} for index in range(5)],
    }
    fake.geometry.catalog_value = {
        "run_id": "page-run",
        "entries": [{"geometry_id": f"geometry.{index}"} for index in range(5)],
    }
    api = create_http_app(fake, settings=ServerSettings(planning_reads_enabled=True))
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        scene = (await client.get("/api/v1/scene/catalog", params={"offset": 1, "limit": 2})).json()
        frames = (await client.get("/api/v1/frames/catalog", params={"offset": 1, "limit": 2})).json()
        geometry = (await client.get("/api/v1/geometry/catalog", params={"offset": 1, "limit": 2})).json()

    assert [item["entity_id"] for item in scene["entities"]] == ["objects.1", "objects.2"]
    assert [item["link_id"] for item in scene["links"]] == ["links.1", "links.2"]
    assert [item["entity_id"] for item in scene["articulations"]] == [
        "articulations.1",
        "articulations.2",
    ]
    assert scene["pagination"] == {
        "offset": 1,
        "limit": 2,
        "total": {"entities": 5, "links": 4, "articulations": 3},
        "next_offset": {"entities": 3, "links": 3, "articulations": None},
    }
    assert [item["frame_id"] for item in frames["frames"]] == ["frame.1", "frame.2"]
    assert {key: frames[key] for key in ("offset", "limit", "total", "next_offset")} == {
        "offset": 1,
        "limit": 2,
        "total": 5,
        "next_offset": 3,
    }
    assert [item["geometry_id"] for item in geometry["entries"]] == ["geometry.1", "geometry.2"]
    assert {key: geometry[key] for key in ("offset", "limit", "total", "next_offset")} == {
        "offset": 1,
        "limit": 2,
        "total": 5,
        "next_offset": 3,
    }


@pytest.mark.asyncio
async def test_get_and_delete_requests_reject_nonempty_bodies_before_routing(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        get_response = await client.request("GET", "/api/v1/state", content=b"unexpected")
        delete_response = await client.request(
            "DELETE",
            "/api/v1/operations/00000000-0000-0000-0000-000000000000",
            content=b"unexpected",
        )

    for response in (get_response, delete_response):
        assert response.status_code == 400
        assert response.json()["error"]["code"] == "request_body_not_allowed"
    assert fake.entered == 0


@pytest.mark.asyncio
async def test_cross_origin_browser_mutations_are_rejected_before_body_or_application(
    fake: FakeApplication,
) -> None:
    api = create_http_app(fake, settings=ServerSettings(host="127.0.0.1", port=8000))
    hostile_headers = (
        {"Origin": "https://attacker.example", "Sec-Fetch-Site": "cross-site"},
        {"Origin": "http://127.0.0.1:8000", "Sec-Fetch-Site": "cross-site"},
        {"Origin": "http://localhost:8000", "Sec-Fetch-Site": "same-origin"},
        {"Sec-Fetch-Site": "same-origin"},
    )
    async with api.router.lifespan_context(api), await _client(api, base_url="http://127.0.0.1:8000") as client:
        for headers in hostile_headers:
            response = await client.post("/api/v1/run/close", headers=headers)
            assert response.status_code == 403
            assert response.json()["error"]["code"] == "browser_origin_forbidden"

    assert fake.entered == 0
    assert fake.calls == []


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("host", "base_url", "origin", "fetch_site"),
    (
        ("127.0.0.1", "http://127.0.0.1:8000", "http://127.0.0.1:8000", "same-origin"),
        ("::1", "http://[::1]:8000", "http://[0:0:0:0:0:0:0:1]:8000", "none"),
    ),
)
async def test_same_origin_browser_mutation_accepts_canonical_loopback_origins(
    host: str,
    base_url: str,
    origin: str,
    fetch_site: str,
) -> None:
    fake = FakeApplication()
    api = create_http_app(fake, settings=ServerSettings(host=host, port=8000))
    async with api.router.lifespan_context(api), await _client(api, base_url=base_url) as client:
        response = await client.post(
            "/api/v1/run/prepare",
            headers={
                "Origin": origin,
                "Sec-Fetch-Site": fetch_site,
                "Sec-Fetch-Mode": "cors",
            },
        )
        assert response.status_code == 202
        assert (await _poll_terminal(client, response.json()["operation_id"]))["state"] == "succeeded"


def test_browser_origin_settings_are_bounded_canonical_and_deduplicated() -> None:
    settings = ServerSettings(
        browser_origins=(
            "https://UI.EXAMPLE:443",
            "https://ui.example",
            "http://127.0.0.1:4173",
            "http://[0:0:0:0:0:0:0:1]:80",
        )
    )
    assert settings.browser_origins == (
        "https://ui.example",
        "http://127.0.0.1:4173",
        "http://[::1]",
    )
    assert normalize_browser_origin("https://ui.example:443") == "https://ui.example"

    with pytest.raises(ValueError, match="at most 64"):
        ServerSettings(browser_origins=tuple(f"https://ui{index}.example" for index in range(65)))
    with pytest.raises(ValueError, match="at most 2048"):
        ServerSettings(browser_origins=("https://" + "a" * 2049,))


def test_trusted_host_settings_are_exact_canonical_bounded_and_deduplicated() -> None:
    settings = ServerSettings(
        trusted_hosts=(
            "API.EXAMPLE",
            "api.example",
            "127.0.0.1",
            "[0:0:0:0:0:0:0:1]",
        )
    )
    assert settings.trusted_hosts == ("api.example", "127.0.0.1", "::1")
    assert normalize_trusted_host("[::1]") == "::1"

    with pytest.raises(ValueError, match="at most 64"):
        ServerSettings(trusted_hosts=tuple(f"api{index}.example" for index in range(65)))


@pytest.mark.parametrize(
    "host",
    (
        "",
        " 127.0.0.1",
        "0.0.0.0",
        "::",
        "https://api.example",
        "api.example:8443",
        "api.example/path",
        "[::1]:8443",
        "fe80::1%eth0",
        "api_例子.example",
    ),
)
def test_trusted_host_settings_reject_wildcard_or_non_host_values(host: str) -> None:
    with pytest.raises((TypeError, ValueError)):
        ServerSettings(trusted_hosts=(host,))


@pytest.mark.parametrize(
    "origin",
    (
        "*",
        "null",
        "ftp://ui.example",
        "http://ui.example",
        "https://user@ui.example",
        "https://ui.example/",
        "https://ui.example/path",
        "https://ui.example?query=1",
        "https://ui.example#fragment",
        "https://ui.example:0",
    ),
)
def test_browser_origin_settings_reject_ambiguous_or_insecure_values(origin: str) -> None:
    with pytest.raises((TypeError, ValueError)):
        ServerSettings(browser_origins=(origin,))


def _browser_headers(origin: str, *, site: str = "cross-site", mode: str = "cors") -> dict[str, str]:
    return {
        "Origin": origin,
        "Sec-Fetch-Site": site,
        "Sec-Fetch-Mode": mode,
    }


@pytest.mark.asyncio
async def test_cross_origin_preflight_is_exact_and_runs_before_auth_body_or_application(
    fake: FakeApplication,
) -> None:
    origin = "http://127.0.0.1:4173"
    token = "browser-preflight-token-at-least-32-characters"
    api = create_http_app(
        fake,
        settings=ServerSettings(bearer_token=token, browser_origins=(origin,)),
    )
    headers = {
        **_browser_headers(origin),
        "Access-Control-Request-Method": "POST",
        "Access-Control-Request-Headers": ("Authorization, Content-Type, Idempotency-Key, X-FastSim-Slot-Generation"),
    }
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.options("/api/v1/control/tracks", headers=headers)

    assert response.status_code == 204
    assert response.headers["access-control-allow-origin"] == origin
    assert response.headers["access-control-allow-methods"] == "POST"
    assert response.headers["access-control-allow-headers"] == (
        "authorization, content-type, idempotency-key, x-fastsim-slot-generation"
    )
    assert response.headers["access-control-max-age"] == "600"
    assert "Origin" in response.headers["vary"]
    assert "Access-Control-Request-Method" in response.headers["vary"]
    assert "Access-Control-Request-Headers" in response.headers["vary"]
    assert "access-control-allow-credentials" not in response.headers
    assert fake.entered == 0
    assert fake.calls == []


@pytest.mark.asyncio
async def test_preflight_never_calls_receive_or_bearer_authentication(fake: FakeApplication) -> None:
    origin = "http://127.0.0.1:4173"
    api = create_http_app(
        fake,
        settings=ServerSettings(
            bearer_token="preflight-does-not-read-the-bearer-token",
            browser_origins=(origin,),
        ),
    )
    received = 0
    sent: list[dict[str, object]] = []

    async def receive() -> dict[str, object]:
        nonlocal received
        received += 1
        raise AssertionError("preflight must not read a request body")

    async def send(message: dict[str, object]) -> None:
        sent.append(message)

    scope: dict[str, object] = {
        "type": "http",
        "asgi": {"version": "3.0"},
        "http_version": "1.1",
        "method": "OPTIONS",
        "scheme": "http",
        "path": "/api/v1/control/tracks",
        "raw_path": b"/api/v1/control/tracks",
        "query_string": b"",
        "headers": [
            (b"host", b"127.0.0.1:8000"),
            (b"origin", origin.encode("ascii")),
            (b"sec-fetch-site", b"cross-site"),
            (b"sec-fetch-mode", b"cors"),
            (b"access-control-request-method", b"POST"),
            (b"access-control-request-headers", b"authorization,content-type"),
        ],
        "client": ("127.0.0.1", 12345),
        "server": ("127.0.0.1", 8000),
        "root_path": "",
        "app": api,
    }
    await api(scope, receive, send)

    start = next(message for message in sent if message.get("type") == "http.response.start")
    assert start["status"] == 204
    assert received == 0
    assert fake.entered == 0


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("method", "path", "requested_headers"),
    (
        ("GET", "/api/v1", "Authorization"),
        ("DELETE", "/api/v1/operations/00000000-0000-0000-0000-000000000000", "Authorization"),
    ),
)
async def test_preflight_accepts_frontend_read_and_cancel_routes(
    fake: FakeApplication,
    method: str,
    path: str,
    requested_headers: str,
) -> None:
    origin = "http://127.0.0.1:4173"
    api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    headers = {
        **_browser_headers(origin),
        "Access-Control-Request-Method": method,
        "Access-Control-Request-Headers": requested_headers,
    }
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.options(path, headers=headers)
    assert response.status_code == 204
    assert response.headers["access-control-allow-methods"] == method
    assert fake.entered == 0


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "duplicate_header",
    ("origin", "access-control-request-method", "access-control-request-headers"),
)
async def test_preflight_rejects_duplicate_security_headers(
    fake: FakeApplication,
    duplicate_header: str,
) -> None:
    origin = "http://127.0.0.1:4173"
    api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    headers: list[tuple[str, str]] = [
        ("Origin", origin),
        ("Sec-Fetch-Site", "cross-site"),
        ("Sec-Fetch-Mode", "cors"),
        ("Access-Control-Request-Method", "POST"),
        ("Access-Control-Request-Headers", "Content-Type"),
    ]
    duplicate_values = {
        "origin": ("Origin", origin),
        "access-control-request-method": ("Access-Control-Request-Method", "POST"),
        "access-control-request-headers": ("Access-Control-Request-Headers", "Authorization"),
    }
    headers.append(duplicate_values[duplicate_header])
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.options("/api/v1/control/tracks", headers=headers)

    assert response.status_code == 403
    assert fake.entered == 0


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("path", "overrides"),
    (
        ("/api/v1/run/start", {"Origin": "https://attacker.example"}),
        ("/api/v1/run/start", {"Access-Control-Request-Method": "PUT"}),
        ("/api/v1/run/start", {"Access-Control-Request-Headers": "Cookie"}),
        ("/api/v1/not-a-route", {}),
    ),
)
async def test_cross_origin_preflight_rejects_origin_method_headers_and_unknown_routes(
    fake: FakeApplication,
    path: str,
    overrides: dict[str, str],
) -> None:
    origin = "http://127.0.0.1:4173"
    api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    headers = {
        **_browser_headers(origin),
        "Access-Control-Request-Method": "POST",
        "Access-Control-Request-Headers": "Content-Type",
        **overrides,
    }
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.options(path, headers=headers)

    assert response.status_code == 403
    assert response.json()["error"]["code"] in {"browser_origin_forbidden", "cors_preflight_forbidden"}
    assert fake.entered == 0
    assert fake.calls == []


@pytest.mark.asyncio
async def test_allowlisted_cross_origin_get_and_post_receive_readable_cors_responses(
    fake: FakeApplication,
) -> None:
    origin = "http://127.0.0.1:4173"
    api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    async with api.router.lifespan_context(api), await _client(api, base_url="http://127.0.0.1:8000") as client:
        discovery = await client.get("/api/v1", headers=_browser_headers(origin, site="same-site"))
        submitted = await client.post("/api/v1/run/prepare", headers=_browser_headers(origin))
        terminal = await _poll_terminal(client, submitted.json()["operation_id"])

    assert discovery.status_code == 200
    assert discovery.json()["browser_access"] == {
        "cross_origin_enabled": True,
        "allowed_origin_count": 1,
        "credentials": False,
        "authentication_header": "Authorization",
    }
    for response in (discovery, submitted):
        assert response.headers["access-control-allow-origin"] == origin
        assert "X-FastSim-Run-Id" in response.headers["access-control-expose-headers"]
        assert "WWW-Authenticate" in response.headers["access-control-expose-headers"]
        assert "Origin" in response.headers["vary"]
        assert "access-control-allow-credentials" not in response.headers
    assert terminal["state"] == "succeeded"


@pytest.mark.asyncio
async def test_wildcard_listener_requires_an_exact_trusted_host_for_browser_cors(
    fake: FakeApplication,
) -> None:
    origin = "http://127.0.0.1:8090"
    token = "wildcard-listener-browser-token-at-least-32-characters"
    common = {
        "host": "0.0.0.0",
        "port": 8443,
        "bearer_token": token,
        "browser_origins": (origin,),
    }
    headers = {
        **_browser_headers(origin),
        "Authorization": f"Bearer {token}",
    }

    closed_api = create_http_app(fake, settings=ServerSettings(**common))
    async with await _client(closed_api, base_url="https://127.0.0.1:8443") as client:
        rejected = await client.get("/api/v1", headers=headers)

    open_api = create_http_app(
        fake,
        settings=ServerSettings(**common, trusted_hosts=("127.0.0.1",)),
    )
    async with await _client(open_api, base_url="https://127.0.0.1:8443") as client:
        accepted = await client.get("/api/v1", headers=headers)
        wrong_host = await client.get(
            "/api/v1",
            headers={**headers, "Host": "attacker.invalid:8443"},
        )

    assert rejected.status_code == 403
    assert rejected.json()["error"]["code"] == "browser_origin_forbidden"
    assert accepted.status_code == 200
    assert accepted.headers["access-control-allow-origin"] == origin
    assert wrong_host.status_code == 403
    assert wrong_host.json()["error"]["code"] == "browser_origin_forbidden"


@pytest.mark.asyncio
async def test_allowlisted_origin_can_read_typed_bearer_error_without_cookie_credentials(
    fake: FakeApplication,
) -> None:
    origin = "http://127.0.0.1:4173"
    token = "browser-auth-token-with-at-least-32-characters"
    api = create_http_app(
        fake,
        settings=ServerSettings(bearer_token=token, browser_origins=(origin,)),
    )
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.get("/api/v1", headers=_browser_headers(origin))
        cookie = await client.get(
            "/api/v1",
            headers={**_browser_headers(origin), "Cookie": "session=not-supported"},
        )

    assert response.status_code == 401
    assert response.json()["error"]["code"] == "unauthorized"
    assert response.headers["access-control-allow-origin"] == origin
    assert response.headers["www-authenticate"] == "Bearer"
    assert cookie.status_code == 403
    assert cookie.headers["access-control-allow-origin"] == origin
    assert "access-control-allow-credentials" not in cookie.headers
    assert fake.entered == 0


@pytest.mark.asyncio
async def test_default_disables_cross_origin_and_wrong_host_or_null_origin_never_dispatch(
    fake: FakeApplication,
) -> None:
    origin = "http://127.0.0.1:4173"
    default_api = create_http_app(fake)
    async with await _client(default_api, base_url="http://127.0.0.1:8000") as client:
        disabled = await client.get("/api/v1", headers=_browser_headers(origin))
    assert disabled.status_code == 403

    configured_api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    async with await _client(configured_api, base_url="http://127.0.0.1:8000") as client:
        wrong_host = await client.get(
            "/api/v1",
            headers={**_browser_headers(origin), "Host": "attacker.invalid:8000"},
        )
        null_origin = await client.get(
            "/api/v1",
            headers=_browser_headers("null"),
        )
    assert wrong_host.status_code == 403
    assert wrong_host.headers["access-control-allow-origin"] == origin
    assert null_origin.status_code == 403
    assert fake.entered == 0


@pytest.mark.asyncio
async def test_no_origin_same_origin_browser_get_requires_trusted_fetch_metadata_and_host(
    fake: FakeApplication,
) -> None:
    api = create_http_app(fake)
    headers = {
        "Sec-Fetch-Site": "same-origin",
        "Sec-Fetch-Mode": "cors",
        "Sec-Fetch-Dest": "empty",
    }
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.get("/api/v1", headers=headers)
        navigation = await client.get(
            "/api/v1/docs",
            headers={
                "Sec-Fetch-Site": "none",
                "Sec-Fetch-Mode": "navigate",
                "Sec-Fetch-Dest": "document",
                "Sec-Fetch-User": "?1",
            },
        )

    assert response.status_code == 200
    assert navigation.status_code == 200
    assert response.json()["browser_access"]["cross_origin_enabled"] is False
    assert fake.entered == 0


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "headers",
    (
        {"Sec-Fetch-Site": "same-origin"},
        {"Sec-Fetch-Site": "same-origin", "Sec-Fetch-Mode": "no-cors"},
        {"Sec-Fetch-Site": "same-origin", "Sec-Fetch-Mode": "cors", "Cookie": "session=unsafe"},
        {"Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "cors"},
        {"Sec-Fetch-Site": "same-site", "Sec-Fetch-Mode": "cors"},
        {"Sec-Fetch-Dest": "empty"},
        {
            "Sec-Fetch-Site": "same-origin",
            "Sec-Fetch-Mode": "navigate",
            "Sec-Fetch-Dest": "empty",
        },
    ),
)
async def test_no_origin_browser_get_rejects_missing_invalid_or_inconsistent_metadata_before_open(
    fake: FakeApplication,
    headers: dict[str, str],
) -> None:
    api = create_http_app(fake)
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.get("/api/v1/cameras/sensors.front/png", headers=headers)

    assert response.status_code == 403
    assert response.json()["error"]["code"] == "browser_origin_forbidden"
    assert fake.entered == 0
    assert fake.camera_timeouts == []


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "duplicate_header",
    ("host", "sec-fetch-site", "sec-fetch-mode"),
)
async def test_no_origin_browser_get_rejects_duplicate_host_or_fetch_metadata_before_open(
    fake: FakeApplication,
    duplicate_header: str,
) -> None:
    api = create_http_app(fake)
    headers: list[tuple[str, str]] = [
        ("Host", "127.0.0.1:8000"),
        ("Sec-Fetch-Site", "same-origin"),
        ("Sec-Fetch-Mode", "cors"),
    ]
    duplicates = {
        "host": ("Host", "127.0.0.1:8000"),
        "sec-fetch-site": ("Sec-Fetch-Site", "same-origin"),
        "sec-fetch-mode": ("Sec-Fetch-Mode", "cors"),
    }
    headers.append(duplicates[duplicate_header])
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.get("/api/v1/cameras/sensors.front/png", headers=headers)

    assert response.status_code == 403
    assert fake.entered == 0
    assert fake.camera_timeouts == []


@pytest.mark.asyncio
async def test_no_origin_browser_get_rejects_wrong_host_before_open(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    headers = {
        "Host": "attacker.invalid:8000",
        "Sec-Fetch-Site": "same-origin",
        "Sec-Fetch-Mode": "cors",
    }
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.get("/api/v1/cameras/sensors.front/png", headers=headers)

    assert response.status_code == 403
    assert fake.entered == 0
    assert fake.camera_timeouts == []


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "headers",
    (
        _browser_headers("https://attacker.example"),
        {"Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "no-cors"},
        _browser_headers("http://127.0.0.1:4173", site="same-origin"),
        _browser_headers("http://127.0.0.1:4173", mode="no-cors"),
    ),
)
async def test_invalid_browser_get_is_rejected_before_lazy_open_or_camera_encoding(
    fake: FakeApplication,
    headers: dict[str, str],
) -> None:
    origin = "http://127.0.0.1:4173"
    api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    async with await _client(api, base_url="http://127.0.0.1:8000") as client:
        response = await client.get("/api/v1/cameras/sensors.front/png", headers=headers)

    assert response.status_code == 403
    assert response.json()["error"]["code"] == "browser_origin_forbidden"
    assert fake.entered == 0
    assert fake.camera_timeouts == []


@pytest.mark.asyncio
async def test_cors_expose_header_stays_synchronized_with_portable_binary_headers() -> None:
    source = (Path(__file__).parents[1] / "src/fastsim_plugin_server/application.py").read_text(encoding="utf-8")
    published = set(re.findall(r'"(X-FastSim-[A-Za-z0-9-]+)"', source))
    exposed = {item.strip() for item in _CORS_EXPOSE_HEADERS.split(",")}
    assert published <= exposed
    assert {"Location", "Retry-After", "Content-Range", "Accept-Ranges", "X-Request-Id"} <= exposed

    sent: list[dict[str, object]] = []

    async def send(message: dict[str, object]) -> None:
        sent.append(message)

    wrapped = _cors_response_sender(send, "https://ui.example")
    await wrapped(
        {
            "type": "http.response.start",
            "status": 200,
            "headers": [(b"vary", b"Accept-Encoding, origin"), (b"content-type", b"application/json")],
        }
    )
    start = sent[0]
    vary = dict(start["headers"])[b"vary"].decode("ascii")  # type: ignore[arg-type,index]
    assert vary == "Accept-Encoding, origin"


@pytest.mark.asyncio
async def test_non_browser_client_without_origin_can_send_bodyless_close(fake: FakeApplication) -> None:
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post("/api/v1/run/close")
        assert response.status_code == 202
        assert (await _poll_terminal(client, response.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_request_body_receive_has_a_hard_deadline(fake: FakeApplication) -> None:
    api = create_http_app(fake, settings=ServerSettings(body_read_timeout_s=0.1))
    sent: list[dict[str, object]] = []
    receive_count = 0

    async def receive() -> dict[str, object]:
        nonlocal receive_count
        receive_count += 1
        if receive_count == 1:
            return {"type": "http.request", "body": b"{", "more_body": True}
        await asyncio.Event().wait()
        raise AssertionError("unreachable")

    async def send(message: dict[str, object]) -> None:
        sent.append(message)

    scope: dict[str, object] = {
        "type": "http",
        "asgi": {"version": "3.0"},
        "http_version": "1.1",
        "method": "POST",
        "scheme": "http",
        "path": "/api/v1/run/start",
        "raw_path": b"/api/v1/run/start",
        "query_string": b"",
        "headers": [(b"content-type", b"application/json")],
        "client": ("127.0.0.1", 12345),
        "server": ("127.0.0.1", 8000),
        "root_path": "",
    }
    async with api.router.lifespan_context(api):
        await asyncio.wait_for(api(scope, receive, send), 0.5)

    start = next(message for message in sent if message.get("type") == "http.response.start")
    body = next(message for message in sent if message.get("type") == "http.response.body")
    assert start["status"] == 408
    assert b'"code":"request_body_timeout"' in body["body"]
    assert fake.entered == 0


@pytest.mark.asyncio
async def test_aggregate_buffered_body_budget_rejects_excess_concurrent_requests(fake: FakeApplication) -> None:
    api = create_http_app(
        fake,
        settings=ServerSettings(
            max_body_bytes=64,
            max_buffered_body_bytes=64,
            body_read_timeout_s=1.0,
        ),
    )
    first_waiting = asyncio.Event()
    release_first = asyncio.Event()
    first_receive_count = 0
    first_sent: list[dict[str, object]] = []
    second_sent: list[dict[str, object]] = []

    async def first_receive() -> dict[str, object]:
        nonlocal first_receive_count
        first_receive_count += 1
        if first_receive_count == 1:
            return {"type": "http.request", "body": b"x" * 64, "more_body": True}
        first_waiting.set()
        await release_first.wait()
        return {"type": "http.request", "body": b"", "more_body": False}

    async def second_receive() -> dict[str, object]:
        return {"type": "http.request", "body": b"y" * 64, "more_body": False}

    async def first_send(message: dict[str, object]) -> None:
        first_sent.append(message)

    async def second_send(message: dict[str, object]) -> None:
        second_sent.append(message)

    scope: dict[str, object] = {
        "type": "http",
        "asgi": {"version": "3.0"},
        "http_version": "1.1",
        "method": "POST",
        "scheme": "http",
        "path": "/api/v1/run/start",
        "raw_path": b"/api/v1/run/start",
        "query_string": b"",
        "headers": [(b"content-type", b"application/json")],
        "client": ("127.0.0.1", 12345),
        "server": ("127.0.0.1", 8000),
        "root_path": "",
    }
    async with api.router.lifespan_context(api):
        first_task = asyncio.create_task(api(scope, first_receive, first_send))
        await asyncio.wait_for(first_waiting.wait(), 0.5)
        try:
            await asyncio.wait_for(api(scope, second_receive, second_send), 0.5)
            second_start = next(message for message in second_sent if message.get("type") == "http.response.start")
            second_body = next(message for message in second_sent if message.get("type") == "http.response.body")
            assert second_start["status"] == 429
            assert b'"code":"request_body_capacity_exhausted"' in second_body["body"]
        finally:
            release_first.set()
        await asyncio.wait_for(first_task, 0.5)

    first_start = next(message for message in first_sent if message.get("type") == "http.response.start")
    assert first_start["status"] == 422
    assert fake.entered == 0


@pytest.mark.asyncio
async def test_binary_request_gate_bounds_concurrent_camera_work(fake: FakeApplication) -> None:
    started = asyncio.Event()
    release = asyncio.Event()

    async def blocked_camera(entity_id: str, timeout: float | None = None) -> RgbFrame:
        del timeout
        assert entity_id == "sensors.front"
        started.set()
        await release.wait()
        return RgbFrame(bytes(range(12)), width=2, height=2, generation=2, tick=18)

    fake.camera_rgb = blocked_camera  # type: ignore[method-assign]
    api = create_http_app(
        fake,
        settings=ServerSettings(max_binary_requests=1, query_timeout_s=1.0),
    )
    async with api.router.lifespan_context(api), await _client(api) as first, await _client(api) as second:
        await _prepare_run(first)
        held = asyncio.create_task(first.get("/api/v1/cameras/sensors.front/rgb"))
        await asyncio.wait_for(started.wait(), 0.5)
        try:
            rejected = await asyncio.wait_for(
                second.get("/api/v1/cameras/sensors.front/rgb"),
                0.5,
            )
            assert rejected.status_code == 429
            assert rejected.json()["error"]["code"] == "binary_request_capacity_exhausted"
        finally:
            release.set()
        completed = await asyncio.wait_for(held, 0.5)
        assert completed.status_code == 200

        admitted_again = await second.get("/api/v1/cameras/sensors.front/rgb")
        assert admitted_again.status_code == 200


@pytest.mark.asyncio
async def test_visualization_routes_publish_all_primitive_kinds_and_clear(fake: FakeApplication) -> None:
    from fastsim.api import (
        VisualizationClearResult,
        VisualizationPublishResult,
        VisualizationSnapshot,
    )

    class FakeVisualization:
        def __init__(self) -> None:
            self.primitives: tuple[object, ...] = ()

        async def publish(self, primitives: object, **_: object) -> object:
            self.primitives = tuple(primitives)  # type: ignore[arg-type]
            return VisualizationPublishResult("run-1", 1, 12, 0.2, len(self.primitives), 0, len(self.primitives))

        async def clear(self, **_: object) -> object:
            count = len(self.primitives)
            self.primitives = ()
            return VisualizationClearResult("run-1", 1, 12, 0.2, count)

        async def metric(self, *_: object, **__: object) -> object:
            raise AssertionError("metric is not used by this route test")

        async def event(self, *_: object, **__: object) -> object:
            raise AssertionError("event is not used by this route test")

        async def snapshot(self) -> object:
            return VisualizationSnapshot("run-1", 1, 12, 0.2, 1, self.primitives, (), ())

    visualization = FakeVisualization()
    fake.visualization = visualization  # type: ignore[attr-defined]
    api = create_http_app(fake)
    primitives = [
        {"primitive_id": "points", "kind": "points", "positions_m": [[0.0, 0.0, 0.0]]},
        {"primitive_id": "lines", "kind": "lines", "segments_m": [[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]]},
        {"primitive_id": "poses", "kind": "poses", "pose_values": [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]]},
        {
            "primitive_id": "labels",
            "kind": "labels",
            "positions_m": [[0.0, 0.0, 0.0]],
            "text": ["target"],
        },
        {
            "primitive_id": "boxes",
            "kind": "boxes",
            "box_values": [[0.0, 0.0, 0.0, 0.2, 0.3, 0.4, 0.0, 0.0, 0.0, 1.0]],
        },
        {
            "primitive_id": "trajectory",
            "kind": "trajectory",
            "positions_m": [[0.0, 0.0, 0.0], [0.1, 0.2, 0.3]],
            "sample_times_s": [0.0, 0.1],
        },
    ]
    async with api.router.lifespan_context(api), await _client(api) as client:
        await _prepare_run(client)
        response = await client.post("/api/v1/visualization/primitives", json={"primitives": primitives})
        assert response.status_code == 200, response.text
        assert response.json()["result"]["accepted_count"] == 6
        assert {item.kind.value for item in visualization.primitives} == {
            "bounding_box",
            "coordinate_axes",
            "line_list",
            "point_set",
            "text",
            "trajectory",
        }

        snapshot = await client.get("/api/v1/visualization")
        assert snapshot.status_code == 200
        assert len(snapshot.json()["visualization"]["active_primitives"]) == 6

        cleared = await client.delete("/api/v1/visualization/primitives", params={"layer": "debug"})
        assert cleared.status_code == 200
        assert cleared.json()["result"]["cleared_count"] == 6


@pytest.mark.parametrize("diagnostic", [
    "controller_settle_timeout token=private-value password=private-value Bearer private-value /srv/private/file",
    "controller_settle_timeout https://user:private-value@host/file C:\\private\\file",
    'controller_settle_timeout {"token": "private-value", "authorization": "Bearer private-value"}',
    "controller_settle_timeout {'token': 'private-value', 'password': 'private-value'}",
    "controller_settle_timeout authorization=private-value",
    'controller_settle_timeout ' + json.dumps({"token": 'prefix"private-value'}),
    "controller_settle_timeout {'token': 'prefix\\'private-value'}",
    "controller_settle_timeout\n" + "界" * 1000,
])
def test_failure_message_preserves_reason_with_bounded_secret_redaction(diagnostic: str) -> None:
    from fastsim.api import ApplicationFailureRecord, ApplicationSnapshot, ApplicationState
    from fastsim_plugin_server.codecs import encode_known_public
    from fastsim.runtime import RuntimeSnapshot, RuntimeState

    value = ApplicationSnapshot(
        run_id="demo", plan_digest="a" * 64, state=ApplicationState.FAILED,
        runtime=RuntimeSnapshot(run_id="demo", state=RuntimeState.FAILED, tick=0,
            sim_time_seconds=0.0, wall_time_seconds=0.0, generation=1),
        plugins=None, application_thread_id=123,
        failures=(ApplicationFailureRecord(operation="plugin.task", error_type="RuntimeError",
            message=diagnostic, fatal=True),),
    )
    output = encode_known_public(value)
    message = output["failures"][0]["message"]
    assert message.startswith("controller_settle_timeout")
    assert "private-value" not in message
    assert "/srv/private" not in message
    assert "C:" not in message
    assert "\n" not in message
    assert len(message.encode("utf-8")) <= 1024
