from __future__ import annotations

import asyncio
from typing import Any

import httpx
import pytest

from fastsim_plugin_server import RgbFrame, ServerSettings, create_http_app
from fastsim_plugin_server.application import ApiError, _json_response
from fastsim_plugin_server.codecs import MAX_PORTABLE_JSON_BYTES, MAX_PORTABLE_STRING_BYTES
from fastsim_plugin_server.operations import OperationContext, OperationRegistry, request_fingerprint


class FakeOperation:
    def __init__(self, operation_id: str, *, held: bool) -> None:
        self.operation_id = operation_id
        self.cancel_calls = 0
        self.release_calls = 0
        self.done = asyncio.Event()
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
        self.done.set()
        return True

    async def release(self) -> bool:
        self.release_calls += 1
        return True


class FakeControl:
    def __init__(self) -> None:
        self.calls: list[dict[str, Any]] = []
        self.track_calls: list[dict[str, Any]] = []
        self.operations: list[FakeOperation] = []
        self.hold = False
        self.target_value: object | None = None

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

    async def submit_joints(self, **kwargs: Any) -> FakeOperation:
        self.calls.append(kwargs)
        operation = FakeOperation(f"core-{len(self.calls)}", held=self.hold)
        self.operations.append(operation)
        return operation

    async def submit_tracks(self, tracks: object, **kwargs: Any) -> FakeOperation:
        self.track_calls.append({"tracks": tracks, **kwargs})
        operation = FakeOperation(f"core-track-{len(self.track_calls)}", held=self.hold)
        self.operations.append(operation)
        return operation


class FakeScene:
    def __init__(self) -> None:
        self.catalog_value: object | None = None
        self.state_value: object | None = None

    async def catalog(self) -> list[dict[str, str]]:
        if self.catalog_value is not None:
            return self.catalog_value  # type: ignore[return-value]
        return [{"entity_id": "objects.block", "kind": "rigid_body"}]

    async def state(self) -> dict[str, object]:
        if self.state_value is not None:
            return self.state_value  # type: ignore[return-value]
        return {"generation": 2, "tick": 18, "objects.block.pose": [0.0, 0.0, 0.5]}


class FakeFrames:
    def __init__(self) -> None:
        self.catalog_value: object | None = None
        self.transform_value: object | None = None

    async def catalog(self) -> list[str]:
        if self.catalog_value is not None:
            return self.catalog_value  # type: ignore[return-value]
        return ["world", "robots.droid.ee"]

    async def transform(self, source: str, target: str) -> dict[str, object]:
        if self.transform_value is not None:
            return self.transform_value  # type: ignore[return-value]
        return {"source": source, "target": target, "xyz": [0.0, 0.0, 1.0]}


class FakeApplication:
    def __init__(self, *, optional_reads: bool = True) -> None:
        self.control = FakeControl()
        self.calls: list[str] = []
        self.entered = 0
        self.exited = 0
        self.scene = FakeScene() if optional_reads else None
        self.frames = FakeFrames() if optional_reads else None
        self._optional_reads = optional_reads
        self.state_value: object | None = None
        self.run_info_value: object | None = None
        self.lifecycle_hold: asyncio.Event | None = None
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
        if self.lifecycle_hold is not None:
            await self.lifecycle_hold.wait()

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

    async def camera_rgb(self, entity_id: str) -> RgbFrame:
        if not self._optional_reads:
            raise AssertionError("should not be called")
        assert entity_id == "sensors.front"
        return RgbFrame(bytes(range(12)), width=2, height=2, generation=2, tick=18)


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


@pytest.mark.asyncio
async def test_lifecycle_state_targets_and_run_info(api: Any, fake: FakeApplication) -> None:
    async with api.router.lifespan_context(api), await _client(api) as client:
        assert (await client.get("/health/live")).status_code == 200
        readiness = await client.get("/health/ready")
        assert readiness.status_code == 503
        assert readiness.json() == {"status": "not_ready"}
        discovery = (await client.get("/api/v1")).json()
        assert discovery["api_version"] == "fastsim-http/1"
        assert discovery["control_idempotency_key_required"] is True
        assert discovery["lifecycle_idempotency_key_required"] is False
        assert (await client.get(discovery["openapi"])).status_code == 200
        assert (await client.get(discovery["docs"])).status_code == 200
        assert fake.entered == 0
        run = (await client.get("/api/v1/run")).json()
        assert run == {
            "api_version": "fastsim-http/1",
            "lifecycle_state": "open",
            "ready": True,
            "run_id": "demo",
            "plan_digest": "sha256:abc",
        }
        assert "private" not in run
        assert (await client.get("/health/ready")).json() == {"status": "ready"}

        response = await client.post("/api/v1/run/prepare")
        assert response.status_code == 202
        assert response.headers["location"].startswith("/api/v1/operations/")
        result = await _poll_terminal(client, response.json()["operation_id"])
        assert result["state"] == "succeeded"
        assert fake.calls == ["prepare"]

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
        assert readiness.status_code == 503
        assert fake.entered == 0

        failed = await client.get("/api/v1/state")
        assert failed.status_code == 503
        assert failed.json()["error"]["code"] == "application_not_ready"
        assert "private" not in failed.text
        assert fake.entered == 1
        assert (await client.get("/health/ready")).status_code == 503
        assert (await client.get("/health/live")).status_code == 200
    assert fake.exited == 0
    assert fake.calls == []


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
    fake.lifecycle_hold = asyncio.Event()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post("/api/v1/run/start")
        operation_id = response.json()["operation_id"]
        await asyncio.sleep(0)
        cancelled = await client.delete(f"/api/v1/operations/{operation_id}")
        assert cancelled.status_code == 409
        assert cancelled.json()["error"]["code"] == "operation_not_cancellable"
        fake.lifecycle_hold.set()
        assert (await _poll_terminal(client, operation_id))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_stop_idempotency_replays_after_the_server_enters_draining(fake: FakeApplication) -> None:
    fake.lifecycle_hold = asyncio.Event()
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post("/api/v1/run/stop", headers={"Idempotency-Key": "stop-once"})
        second = await client.post("/api/v1/run/stop", headers={"Idempotency-Key": "stop-once"})
        assert first.status_code == second.status_code == 202
        assert first.json()["operation_id"] == second.json()["operation_id"]
        assert first.json()["duplicate"] is False
        assert second.json()["duplicate"] is True
        fake.lifecycle_hold.set()
        assert (await _poll_terminal(client, first.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_stop_cancels_active_control_before_stopping_the_public_application(
    fake: FakeApplication,
) -> None:
    fake.control.hold = True
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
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
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        assert (await client.get("/api/v1/scene/catalog")).json()["entities"][0]["entity_id"] == "objects.block"
        assert (await client.get("/api/v1/scene/state")).json()["state"]["tick"] == 18
        assert (await client.get("/api/v1/frames/catalog")).json()["frames"] == ["world", "robots.droid.ee"]
        transform = await client.get(
            "/api/v1/frames/transform",
            params={"source": "world", "target": "robots.droid.ee"},
        )
        assert transform.json()["transform"]["target"] == "robots.droid.ee"

    unavailable = FakeApplication(optional_reads=False)
    api = create_http_app(unavailable)
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.get("/api/v1/scene/catalog")
        assert response.status_code == 501
        assert response.json()["error"]["code"] == "capability_unavailable"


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

    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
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

    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
        run = (await client.get("/api/v1/run")).json()
        assert run["run_id"] == "run-public-catalog"
        assert run["backend"] == "oracle"
        catalog = (await client.get("/api/v1/scene/catalog")).json()
        assert catalog["run_id"] == "run-public-catalog"
        assert catalog["entities"] == []
        state = (await client.get("/api/v1/scene/state")).json()["state"]
        assert state["world_revision"] == 1
        frames = (await client.get("/api/v1/frames/catalog")).json()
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
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api) as client:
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
