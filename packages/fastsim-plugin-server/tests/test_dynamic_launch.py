from __future__ import annotations

import asyncio
import json
import os
import threading
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import httpx
import pytest
from fastsim.api import ApplicationFailureRecord
from fastsim.application.ownership import ApplicationLifecycleError

from fastsim_plugin_server import LaunchRoot, ServerSettings, create_http_app
from fastsim_plugin_server import launch as launch_module
from fastsim_plugin_server.contract import LaunchMaterial


class _Control:
    async def targets(self) -> list[object]:
        return []

    async def state(self, timeout: float | None = None) -> dict[str, object]:
        del timeout
        return {"active": None, "queue_depth": 0}


class _Application:
    def __init__(self) -> None:
        self.control = _Control()
        self.authority = "exclusive"
        self.scenario = {"source": {}, "scene": {}}
        self.run_id = "dynamic-run"
        self.enter_count = 0
        self.exit_count = 0
        self.calls: list[str] = []

    async def __aenter__(self) -> _Application:
        self.enter_count += 1
        return self

    async def __aexit__(self, exc_type: object, exc: object, tb: object) -> None:
        del exc_type, exc, tb
        self.exit_count += 1

    async def _record(self, name: str, timeout: float | None = None) -> None:
        del timeout
        self.calls.append(name)

    async def prepare(self, timeout: float | None = None) -> None:
        await self._record("prepare", timeout)

    async def start(self, timeout: float | None = None) -> None:
        await self._record("start", timeout)

    async def pause(self, timeout: float | None = None) -> None:
        await self._record("pause", timeout)

    async def resume(self, timeout: float | None = None) -> None:
        await self._record("resume", timeout)

    async def single_step(self, timeout: float | None = None) -> None:
        await self._record("single_step", timeout)

    async def reset(self, timeout: float | None = None) -> None:
        await self._record("reset", timeout)

    async def stop(self, timeout: float | None = None) -> None:
        await self._record("stop", timeout)

    async def close(self, timeout: float | None = None) -> None:
        await self._record("close", timeout)

    async def state(self) -> dict[str, object]:
        return {"generation": 1, "tick": 0, "values": {}}

    async def snapshot(self) -> dict[str, object]:
        return {"run_id": self.run_id}

    async def plugin_status(self) -> dict[str, object]:
        return {"state": "started", "instances": []}

    async def plugin_events(self) -> tuple[object, ...]:
        return ()

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> object:
        del entity_id, timeout
        raise RuntimeError("unused")

    async def particle_fluid(self, entity_id: str, timeout: float | None = None) -> object:
        del entity_id, timeout
        raise RuntimeError("unused")


async def _client(api: Any) -> httpx.AsyncClient:
    return httpx.AsyncClient(transport=httpx.ASGITransport(app=api), base_url="http://127.0.0.1")


async def _terminal(client: httpx.AsyncClient, operation_id: str) -> dict[str, object]:
    for _index in range(400):
        response = await client.get(f"/api/v1/operations/{operation_id}")
        assert response.status_code == 200
        value = response.json()
        if value["state"] in {"succeeded", "failed", "cancelled"}:
            return value
        await asyncio.sleep(0.005)
    raise AssertionError("operation did not finish")


def _upload_request(
    *,
    target_state: str = "running",
    content: str = "schema: fastsim/2\n",
    planning_reads: bool | None = None,
) -> dict[str, object]:
    request: dict[str, object] = {
        "schema": "fastsim-run-launch/1",
        "source": {"kind": "upload", "filename": "run.yaml", "content": content},
        "target_state": target_state,
    }
    if planning_reads is not None:
        request["planning_reads"] = planning_reads
    return request


def _mutation_headers(key: str, generation: int) -> dict[str, str]:
    return {
        "Idempotency-Key": key,
        "X-FastSim-Slot-Generation": str(generation),
    }


@pytest.mark.asyncio
async def test_idle_server_advertises_launch_and_rejects_run_dependent_calls() -> None:
    api = create_http_app(None, application_factory=lambda material: _Application())
    async with api.router.lifespan_context(api), await _client(api) as client:
        launch = (await client.get("/api/v1/launch")).json()
        assert launch == {
            "schema": "fastsim-launch-status/1",
            "inspection": {"enabled": True},
            "slot_state": "idle",
            "generation": 0,
            "sources": {
                "server_path": {"enabled": False, "roots": []},
                "upload": {
                    "enabled": True,
                    "formats": [".yaml", ".yml", ".json", ".toml"],
                    "max_bytes": launch["sources"]["upload"]["max_bytes"],
                },
            },
        }
        assert 0 < launch["sources"]["upload"]["max_bytes"] < 4 * 1024 * 1024
        assert (await client.get("/api/v1/run")).json() == {
            "api_version": "fastsim-http/1",
            "present": False,
            "slot_generation": 0,
            "lifecycle_state": "idle",
            "ready": False,
            "application_opened": False,
            "accepting_work": True,
            "allowed_lifecycle_actions": [],
        }
        for method, route in (
            ("GET", "/api/v1/state"),
            ("GET", "/api/v1/control/targets"),
            ("POST", "/api/v1/run/prepare"),
        ):
            response = await client.request(method, route)
            assert response.status_code == 409
            assert response.json()["error"]["code"] == "run_not_configured"

        missing_key = await client.post("/api/v1/run/launch", json=_upload_request())
        assert missing_key.status_code == 422


@pytest.mark.asyncio
async def test_nonreplaceable_embedded_run_does_not_advertise_dynamic_launch() -> None:
    api = create_http_app(_Application())
    async with api.router.lifespan_context(api), await _client(api) as client:
        launch = (await client.get("/api/v1/launch")).json()
        assert launch["slot_state"] == "active"
        assert launch["sources"]["server_path"]["enabled"] is False
        assert launch["sources"]["upload"]["enabled"] is False
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "embedded-launch"},
        )
        assert response.status_code == 501
        assert response.json()["error"]["code"] == "dynamic_launch_unavailable"


@pytest.mark.asyncio
async def test_uploaded_open_run_is_lazy_and_close_releases_private_staging() -> None:
    applications: list[_Application] = []
    materials: list[LaunchMaterial] = []

    def factory(material: LaunchMaterial) -> _Application:
        materials.append(material)
        application = _Application()
        applications.append(application)
        return application

    api = create_http_app(None, application_factory=factory)
    launch_operation = ""
    staging: Path | None = None
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(target_state="open"),
            headers={"Idempotency-Key": "open-upload-1"},
        )
        assert response.status_code == 202
        launch_operation = response.json()["operation_id"]
        terminal = await _terminal(client, launch_operation)
        assert terminal["state"] == "succeeded"
        assert terminal["result"] == {
            "generation": 1,
            "source_kind": "upload",
            "target_state": "open",
            "lifecycle_state": "open",
        }
        assert len(materials) == len(applications) == 1
        staging = materials[0].staging_dir
        assert staging is not None and staging.is_dir()
        assert materials[0].config_path.read_text(encoding="utf-8") == "schema: fastsim/2\n"
        assert applications[0].enter_count == 0
        assert applications[0].calls == []

        close_response = await client.post(
            "/api/v1/run/close",
            headers=_mutation_headers("close-upload-1", 1),
        )
        close_terminal = await _terminal(client, close_response.json()["operation_id"])
        assert close_terminal["state"] == "succeeded"
        assert applications[0].enter_count == 0
        assert applications[0].calls == ["close"]
        assert not staging.exists()
        assert (await client.get("/api/v1/run")).json()["present"] is False
        assert (await client.get("/api/v1/launch")).json()["slot_state"] == "idle"
        assert (await client.get(f"/api/v1/operations/{launch_operation}")).status_code == 200


@pytest.mark.asyncio
async def test_running_launch_enters_prepares_starts_then_can_close_and_relaunch() -> None:
    applications: list[_Application] = []

    def factory(material: LaunchMaterial) -> _Application:
        del material
        application = _Application()
        applications.append(application)
        return application

    api = create_http_app(None, application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "running-1"},
        )
        first_terminal = await _terminal(client, first.json()["operation_id"])
        assert first_terminal["state"] == "succeeded"
        assert first_terminal["result"]["generation"] == 1
        assert applications[0].enter_count == 1
        assert applications[0].calls == ["prepare", "start"]
        logs = (await client.get("/api/v1/logs", params={"limit": 100})).json()
        events = [entry["event"] for entry in logs["entries"]]
        launch_boundary = {"server.ready", "launch.source.started", "launch.source.completed"}
        assert [event for event in events if event in launch_boundary][:3] == [
            "server.ready",
            "launch.source.started",
            "launch.source.completed",
        ]
        assert "launch.compile.completed" in events
        assert "launch.open.completed" in events
        assert "launch.prepare.completed" in events
        assert "launch.start.completed" in events
        assert "plugin_host.state" in events

        occupied = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "occupied"},
        )
        assert occupied.status_code == 409
        assert occupied.json()["error"]["code"] == "run_slot_occupied"

        close = await client.post("/api/v1/run/close", headers=_mutation_headers("close-running-1", 1))
        assert (await _terminal(client, close.json()["operation_id"]))["state"] == "succeeded"
        assert applications[0].calls[-2:] == ["stop", "close"]

        second = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(target_state="prepared"),
            headers={"Idempotency-Key": "prepared-2"},
        )
        second_terminal = await _terminal(client, second.json()["operation_id"])
        assert second_terminal["state"] == "succeeded"
        assert second_terminal["result"]["generation"] == 2
        assert applications[1].enter_count == 1
        assert applications[1].calls == ["prepare"]


@pytest.mark.asyncio
async def test_launch_selects_planning_reads_per_run_and_omission_inherits_server_default() -> None:
    materials: list[LaunchMaterial] = []

    def factory(material: LaunchMaterial) -> _Application:
        materials.append(material)
        return _Application()

    settings = ServerSettings(planning_reads_enabled=False)
    api = create_http_app(None, settings=settings, application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(target_state="open", planning_reads=True),
            headers={"Idempotency-Key": "planning-enabled"},
        )
        assert (await _terminal(client, first.json()["operation_id"]))["state"] == "succeeded"
        assert materials[0].planning_reads_enabled is True
        capabilities = (await client.get("/api/v1/capabilities")).json()
        assert capabilities["features"]["planning_reads_enabled"] is True

        close = await client.post("/api/v1/run/close", headers=_mutation_headers("planning-close-1", 1))
        assert (await _terminal(client, close.json()["operation_id"]))["state"] == "succeeded"

        second = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(target_state="open"),
            headers={"Idempotency-Key": "planning-inherited"},
        )
        assert (await _terminal(client, second.json()["operation_id"]))["state"] == "succeeded"
        assert materials[1].planning_reads_enabled is False
        capabilities = (await client.get("/api/v1/capabilities")).json()
        assert capabilities["features"]["planning_reads_enabled"] is False


@pytest.mark.asyncio
async def test_stale_generation_cannot_control_or_close_a_relaunched_run() -> None:
    applications: list[_Application] = []

    def factory(material: LaunchMaterial) -> _Application:
        del material
        application = _Application()
        applications.append(application)
        return application

    api = create_http_app(None, application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "generation-one"},
        )
        assert (await _terminal(client, first.json()["operation_id"]))["state"] == "succeeded"
        close_first = await client.post(
            "/api/v1/run/close",
            headers=_mutation_headers("generation-one-close", 1),
        )
        assert (await _terminal(client, close_first.json()["operation_id"]))["state"] == "succeeded"

        second = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "generation-two"},
        )
        assert (await _terminal(client, second.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/api/v1/launch")).json()["generation"] == 2
        baseline_calls = list(applications[1].calls)

        safe_retry = await client.post(
            "/api/v1/run/close",
            headers=_mutation_headers("generation-one-close", 1),
        )
        assert safe_retry.status_code == 202
        assert safe_retry.json()["duplicate"] is True
        assert safe_retry.json()["operation_id"] == close_first.json()["operation_id"]
        assert applications[1].calls == baseline_calls

        stale_control = await client.post(
            "/api/v1/control/joint-paths",
            json={
                "actor": "robots.demo",
                "group": "arm",
                "path": [[0.0], [0.1]],
                "dt": 0.01,
                "preempt": False,
                "timeout_s": 1.0,
            },
            headers=_mutation_headers("stale-control", 1),
        )
        assert stale_control.status_code == 409
        assert stale_control.json()["error"]["code"] == "stale_slot_generation"

        stale_close = await client.post(
            "/api/v1/run/close",
            headers=_mutation_headers("stale-close", 1),
        )
        assert stale_close.status_code == 409
        assert stale_close.json()["error"]["code"] == "stale_slot_generation"
        missing = await client.post(
            "/api/v1/run/close",
            headers={"Idempotency-Key": "missing-generation"},
        )
        assert missing.status_code == 409
        assert missing.json()["error"]["code"] == "slot_generation_required"
        assert applications[1].calls == baseline_calls

        close_second = await client.post(
            "/api/v1/run/close",
            headers=_mutation_headers("generation-two-close", 2),
        )
        assert (await _terminal(client, close_second.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_launch_idempotency_and_concurrent_slot_exclusion() -> None:
    started = threading.Event()
    release = threading.Event()

    def factory(material: LaunchMaterial) -> _Application:
        del material
        started.set()
        assert release.wait(2.0)
        return _Application()

    api = create_http_app(None, application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        first = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "slow-launch"},
        )
        assert first.status_code == 202
        await asyncio.to_thread(started.wait, 1.0)
        duplicate = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "slow-launch"},
        )
        assert duplicate.status_code == 202
        assert duplicate.json()["duplicate"] is True
        assert duplicate.json()["operation_id"] == first.json()["operation_id"]
        conflict = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(target_state="prepared"),
            headers={"Idempotency-Key": "slow-launch"},
        )
        assert conflict.status_code == 409
        assert conflict.json()["error"]["code"] == "idempotency_conflict"
        occupied = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "different-launch"},
        )
        assert occupied.status_code == 409
        release.set()
        assert (await _terminal(client, first.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_server_path_launch_is_allowlisted_and_rejects_traversal_and_symlinks(tmp_path: Path) -> None:
    root = tmp_path / "runs"
    root.mkdir()
    config = root / "run.yaml"
    config.write_text("schema: fastsim/2\n", encoding="utf-8")
    outside = tmp_path / "outside.yaml"
    outside.write_text("private: do-not-leak\n", encoding="utf-8")
    (root / "link.yaml").symlink_to(outside)
    seen: list[LaunchMaterial] = []

    def factory(material: LaunchMaterial) -> _Application:
        seen.append(material)
        return _Application()

    settings = ServerSettings(launch_roots=(LaunchRoot("examples", root),))
    api = create_http_app(None, settings=settings, application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        status = (await client.get("/api/v1/launch")).json()
        assert status["sources"]["server_path"] == {"enabled": True, "roots": ["examples"]}
        good = await client.post(
            "/api/v1/run/launch",
            json={
                "schema": "fastsim-run-launch/1",
                "source": {"kind": "server_path", "root": "examples", "config": "run.yaml"},
                "target_state": "open",
            },
            headers={"Idempotency-Key": "server-good"},
        )
        assert (await _terminal(client, good.json()["operation_id"]))["state"] == "succeeded"
        assert seen[0].config_path == config.resolve()
        close = await client.post("/api/v1/run/close", headers=_mutation_headers("server-close", 1))
        assert (await _terminal(client, close.json()["operation_id"]))["state"] == "succeeded"

        for key, relative, code in (
            ("traversal", "../outside.yaml", "launch_path_invalid"),
            ("symlink", "link.yaml", "launch_path_forbidden"),
            ("drive", "C:/run.yaml", "launch_path_invalid"),
        ):
            failed = await client.post(
                "/api/v1/run/launch",
                json={
                    "schema": "fastsim-run-launch/1",
                    "source": {"kind": "server_path", "root": "examples", "config": relative},
                    "target_state": "open",
                },
                headers={"Idempotency-Key": key},
            )
            terminal = await _terminal(client, failed.json()["operation_id"])
            assert terminal["state"] == "failed"
            assert terminal["error_code"] == code
            assert str(tmp_path) not in json.dumps(terminal)
            assert (await client.get("/api/v1/launch")).json()["slot_state"] == "idle"


@pytest.mark.asyncio
async def test_failed_compile_returns_sanitized_diagnostics_and_slot_is_retryable(tmp_path: Path) -> None:
    calls = 0

    def factory(material: LaunchMaterial) -> _Application:
        nonlocal calls
        calls += 1
        if calls == 1:
            diagnostic = SimpleNamespace(
                code="UNKNOWN_FIELD",
                message=f"bad field in {material.config_path}",
                path="/etc/private-scenario.yaml",
                location=SimpleNamespace(line=7, column=3, source=str(material.config_path)),
            )
            error = ValueError("private compiler traceback")
            error.diagnostics = (diagnostic,)  # type: ignore[attr-defined]
            raise error
        return _Application()

    api = create_http_app(None, application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        failed = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "bad-config"},
        )
        terminal = await _terminal(client, failed.json()["operation_id"])
        assert terminal["state"] == "failed"
        assert terminal["error_code"] == "launch_configuration_invalid"
        assert terminal["result"] == {
            "message": "bad field in <configuration>",
            "details": {
                "phase": "compile",
                "cause_type": "ValueError",
                "failure_count": 1,
            },
            "diagnostics": [
                {
                    "code": "UNKNOWN_FIELD",
                    "message": "bad field in <configuration>",
                    "path": "<server-path>",
                    "line": 7,
                    "column": 3,
                }
            ]
        }
        assert str(tmp_path) not in json.dumps(terminal)
        assert (await client.get("/api/v1/launch")).json()["slot_state"] == "idle"

        retry = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(target_state="open"),
            headers={"Idempotency-Key": "good-config"},
        )
        retried = await _terminal(client, retry.json()["operation_id"])
        assert retried["state"] == "succeeded"
        assert retried["result"]["generation"] == 2


@pytest.mark.asyncio
async def test_failed_open_returns_primary_lifecycle_failure_without_private_data(tmp_path: Path) -> None:
    private_path = tmp_path / "private" / "scene.usd"

    class OpenFailureApplication(_Application):
        async def __aenter__(self) -> _Application:
            raise ApplicationLifecycleError(
                "open_plan",
                (
                    ApplicationFailureRecord(
                        operation="compose.runtime_bundle",
                        error_type="RuntimeInvariantError",
                        message=(
                            "unirobosim.plan_lowering: entity 'fluids.water' capabilities are not mapped "
                            f"by the procedural projection in {private_path}?token=top-secret"
                        ),
                        fatal=True,
                    ),
                    ApplicationFailureRecord(
                        operation="runtime_bundle.close",
                        error_type="RuntimeError",
                        message="cleanup password=hunter2",
                        fatal=True,
                    ),
                ),
            )

    api = create_http_app(None, application_factory=lambda material: OpenFailureApplication())
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "open-failure-details"},
        )
        terminal = await _terminal(client, response.json()["operation_id"])

        logs = (await client.get("/api/v1/logs", params={"limit": 100})).json()

    assert terminal["state"] == "failed"
    assert terminal["error_code"] == "launch_open_failed"
    assert terminal["result"] == {
        "message": (
            "unirobosim.plan_lowering: entity 'fluids.water' capabilities are not mapped "
            "by the procedural projection in <server-path>"
        ),
        "details": {
            "phase": "open",
            "operation": "compose.runtime_bundle",
            "cause_type": "RuntimeInvariantError",
            "failure_count": 2,
            "cleanup_failure_count": 1,
        },
    }
    serialized = json.dumps(terminal)
    assert str(tmp_path) not in serialized
    assert "top-secret" not in serialized
    assert "hunter2" not in serialized
    assert "traceback" not in serialized.lower()
    failure_logs = [entry for entry in logs["entries"] if entry["event"] == "launch.open.failed"]
    assert len(failure_logs) == 1
    assert failure_logs[0]["message"].startswith("unirobosim.plan_lowering")
    assert str(tmp_path) not in json.dumps(logs)
    assert "top-secret" not in json.dumps(logs)


@pytest.mark.asyncio
async def test_failed_start_returns_sanitized_generic_cause() -> None:
    class StartFailureApplication(_Application):
        async def start(self, timeout: float | None = None) -> None:
            del timeout
            raise RuntimeError("actuator provider rejected group 'arm'; api_key=private-key")

    api = create_http_app(None, application_factory=lambda material: StartFailureApplication())
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "start-failure-details"},
        )
        terminal = await _terminal(client, response.json()["operation_id"])

    assert terminal["state"] == "failed"
    assert terminal["error_code"] == "launch_start_failed"
    assert terminal["result"] == {
        "message": "actuator provider rejected group 'arm'; api_key=<redacted>",
        "details": {
            "phase": "start",
            "cause_type": "RuntimeError",
            "failure_count": 1,
        },
    }


@pytest.mark.asyncio
async def test_upload_validation_and_advertised_byte_limit() -> None:
    api = create_http_app(None, application_factory=lambda material: _Application())
    async with api.router.lifespan_context(api), await _client(api) as client:
        maximum = (await client.get("/api/v1/launch")).json()["sources"]["upload"]["max_bytes"]
        invalid_name = await client.post(
            "/api/v1/run/launch",
            json={
                "schema": "fastsim-run-launch/1",
                "source": {"kind": "upload", "filename": "../run.yaml", "content": "x: 1\n"},
            },
            headers={"Idempotency-Key": "invalid-name"},
        )
        terminal = await _terminal(client, invalid_name.json()["operation_id"])
        assert terminal["error_code"] == "upload_filename_invalid"

        oversized = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(content="x" * (maximum + 1)),
            headers={"Idempotency-Key": "oversized"},
        )
        assert oversized.status_code == 422

        dynamic_lock = await client.post(
            "/api/v1/run/launch",
            json={
                "schema": "fastsim-run-launch/1",
                "source": {
                    "kind": "server_path",
                    "root": "examples",
                    "config": "run.yaml",
                    "lock": "run.lock.yaml",
                },
            },
            headers={"Idempotency-Key": "dynamic-lock"},
        )
        assert dynamic_lock.status_code == 422


@pytest.mark.asyncio
async def test_tiny_body_limit_disables_upload_but_keeps_server_path_discovery(tmp_path: Path) -> None:
    settings = ServerSettings(
        max_body_bytes=4096,
        launch_roots=(LaunchRoot("examples", tmp_path),),
    )
    api = create_http_app(None, settings=settings, application_factory=lambda material: _Application())
    async with api.router.lifespan_context(api), await _client(api) as client:
        launch = (await client.get("/api/v1/launch")).json()
        assert launch["sources"]["upload"] == {
            "enabled": False,
            "formats": [".yaml", ".yml", ".json", ".toml"],
            "max_bytes": 0,
        }
        assert launch["sources"]["server_path"] == {"enabled": True, "roots": ["examples"]}


@pytest.mark.asyncio
async def test_parent_directory_swap_cannot_redirect_admitted_config(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    root = tmp_path / "root"
    source = root / "sub"
    outside = tmp_path / "outside"
    source.mkdir(parents=True)
    outside.mkdir()
    (source / "run.yaml").write_text("safe: true\n", encoding="utf-8")
    (outside / "run.yaml").write_text("secret: escaped\n", encoding="utf-8")
    real_open = launch_module.os.open
    swapped = False

    def racing_open(path: object, flags: int, *args: object, **kwargs: object) -> int:
        nonlocal swapped
        descriptor = real_open(path, flags, *args, **kwargs)
        if path == "sub" and not swapped:
            swapped = True
            source.rename(root / "detached")
            source.symlink_to(outside, target_is_directory=True)
        return descriptor

    monkeypatch.setattr(launch_module.os, "open", racing_open)
    seen: list[LaunchMaterial] = []

    def factory(material: LaunchMaterial) -> _Application:
        seen.append(material)
        return _Application()

    api = create_http_app(
        None,
        settings=ServerSettings(launch_roots=(LaunchRoot("safe", root),)),
        application_factory=factory,
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json={
                "schema": "fastsim-run-launch/1",
                "source": {"kind": "server_path", "root": "safe", "config": "sub/run.yaml"},
                "target_state": "open",
            },
            headers={"Idempotency-Key": "parent-race"},
        )
        terminal = await _terminal(client, response.json()["operation_id"])
        assert terminal["state"] == "succeeded"
        assert seen[0].config_text == "safe: true\n"
        assert seen[0].source_base is not None
        assert seen[0].source_base.resolve(strict=True) == (root / "detached").resolve(strict=True)
        close = await client.post("/api/v1/run/close", headers=_mutation_headers("parent-race-close", 1))
        assert (await _terminal(client, close.json()["operation_id"]))["state"] == "succeeded"


@pytest.mark.asyncio
async def test_server_path_fifo_is_rejected_without_blocking_the_run_slot(tmp_path: Path) -> None:
    fifo = tmp_path / "run.yaml"
    os.mkfifo(fifo)
    api = create_http_app(
        None,
        settings=ServerSettings(launch_roots=(LaunchRoot("safe", tmp_path),)),
        application_factory=lambda material: _Application(),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await asyncio.wait_for(
            client.post(
                "/api/v1/run/launch",
                json={
                    "schema": "fastsim-run-launch/1",
                    "source": {"kind": "server_path", "root": "safe", "config": "run.yaml"},
                },
                headers={"Idempotency-Key": "fifo"},
            ),
            0.5,
        )
        terminal = await asyncio.wait_for(_terminal(client, response.json()["operation_id"]), 0.5)
        assert terminal["state"] == "failed"
        assert terminal["error_code"] == "launch_config_invalid"
        assert (await client.get("/api/v1/launch")).json()["slot_state"] == "idle"


def test_replaceable_run_is_incompatible_with_external_application_ownership() -> None:
    with pytest.raises(ValueError, match="externally managed Server cannot own"):
        create_http_app(
            _Application(),
            settings=ServerSettings(manage_application=False),
            application_factory=lambda material: _Application(),
        )


@pytest.mark.asyncio
async def test_shutdown_during_compile_retains_staging_until_worker_result_is_disposed() -> None:
    started = threading.Event()
    release = threading.Event()
    applications: list[_Application] = []
    staging: list[Path] = []

    def factory(material: LaunchMaterial) -> _Application:
        assert material.staging_dir is not None
        staging.append(material.staging_dir)
        started.set()
        assert release.wait(2.0)
        application = _Application()
        applications.append(application)
        return application

    api = create_http_app(
        None,
        settings=ServerSettings(shutdown_timeout_s=0.1),
        application_factory=factory,
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "shutdown-compile"},
        )
        assert response.status_code == 202
        assert await asyncio.to_thread(started.wait, 1.0)
        assert staging[0].is_dir()

        close_task = asyncio.create_task(api.state.fastsim_controller.close())
        await asyncio.sleep(0.2)
        assert not close_task.done()
        assert staging[0].is_dir()
        assert applications == []

        release.set()
        await asyncio.wait_for(close_task, 1.0)
        for _index in range(400):
            if applications and applications[0].calls == ["close"] and not staging[0].exists():
                break
            await asyncio.sleep(0.005)
        assert len(applications) == 1
        assert applications[0].enter_count == 0
        assert applications[0].calls == ["close"]
        assert not staging[0].exists()


@pytest.mark.asyncio
async def test_event_loop_cancellation_cannot_orphan_an_abandoned_factory_result() -> None:
    started = threading.Event()
    release = threading.Event()
    applications: list[_Application] = []
    staging: list[Path] = []

    def factory(material: LaunchMaterial) -> _Application:
        assert material.staging_dir is not None
        staging.append(material.staging_dir)
        started.set()
        assert release.wait(2.0)
        application = _Application()
        applications.append(application)
        return application

    api = create_http_app(
        None,
        settings=ServerSettings(shutdown_timeout_s=0.1),
        application_factory=factory,
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "cancelled-shutdown-compile"},
        )
        assert response.status_code == 202
        assert await asyncio.to_thread(started.wait, 1.0)
        controller = api.state.fastsim_controller
        close_task = asyncio.create_task(controller.close())
        for _index in range(200):
            if controller._abandoned_cleanup_tasks:
                break
            await asyncio.sleep(0.005)
        assert controller._abandoned_cleanup_tasks
        close_task.cancel()
        for cleanup in tuple(controller._abandoned_cleanup_tasks):
            cleanup.cancel()
        assert staging[0].is_dir()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(close_task, 1.0)
        assert len(applications) == 1
        assert applications[0].enter_count == 0
        assert applications[0].calls == ["close"]
        assert not staging[0].exists()


@pytest.mark.asyncio
async def test_shutdown_during_source_admission_owns_and_releases_late_staging(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    started = threading.Event()
    release = threading.Event()
    staging: list[Path] = []
    real_prepare = launch_module.LaunchSourceStore.prepare

    def slow_prepare(store: launch_module.LaunchSourceStore, source: object) -> object:
        started.set()
        assert release.wait(2.0)
        prepared = real_prepare(store, source)  # type: ignore[arg-type]
        assert prepared.material.staging_dir is not None
        staging.append(prepared.material.staging_dir)
        return prepared

    monkeypatch.setattr(launch_module.LaunchSourceStore, "prepare", slow_prepare)
    api = create_http_app(
        None,
        settings=ServerSettings(shutdown_timeout_s=0.1),
        application_factory=lambda material: _Application(),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch",
            json=_upload_request(),
            headers={"Idempotency-Key": "shutdown-source"},
        )
        assert response.status_code == 202
        assert await asyncio.to_thread(started.wait, 1.0)
        close_task = asyncio.create_task(api.state.fastsim_controller.close())
        await asyncio.sleep(0.2)
        assert not close_task.done()
        release.set()
        await asyncio.wait_for(close_task, 1.0)
        assert len(staging) == 1
        assert not staging[0].exists()


@pytest.mark.asyncio
async def test_model_launch_bindings_defaults_override_and_source_unchanged() -> None:
    materials: list[LaunchMaterial] = []

    def factory(material: LaunchMaterial) -> _Application:
        materials.append(material)
        return _Application()

    api = create_http_app(
        None, application_factory=factory,
        model_service_defaults={"navigation": "nav.local:9000", "grasp": "old.local:9001"},
    )
    request = _upload_request(target_state="open")
    request["model_services"] = {"grasp": {"endpoint": "new.local:9010", "token_env": "GRASP_TOKEN"}}
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch", json=request, headers={"Idempotency-Key": "model-binding-launch"},
        )
        assert response.status_code == 202
        terminal = await _terminal(client, response.json()["operation_id"])
        assert terminal["state"] == "succeeded"
        material = materials[0]
        assert material.model_services == {
            "navigation": {"endpoint": "http://nav.local:9000"},
            "grasp": {"endpoint": "http://new.local:9010", "token_env": "GRASP_TOKEN"},
        }
        assert material.config_path.read_text() == "schema: fastsim/2\n"
        assert "model_services" not in terminal["result"]


@pytest.mark.asyncio
@pytest.mark.parametrize("bindings", [
    {"grasp": "https://user:secret@model.local:9000"},
    {"grasp": "https://model.local:9000?token=secret"},
    {"grasp": {"endpoint": "localhost:9000", "token": "secret"}},
    {"grasp": {"endpoint": "localhost:9000", "token_env": "secret=123"}},
])
async def test_model_launch_invalid_bindings_do_not_leak_secrets_or_claim_slot(bindings: dict) -> None:
    api = create_http_app(None, application_factory=lambda material: _Application())
    request = _upload_request(target_state="open")
    request["model_services"] = bindings
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch", json=request, headers={"Idempotency-Key": "bad-model-binding"},
        )
        assert response.status_code == 422
        assert "secret" not in response.text
        assert (await client.get("/api/v1/run")).json()["slot_generation"] == 0


@pytest.mark.asyncio
async def test_model_launch_ambiguous_bare_defaults_rejected_before_slot_claim() -> None:
    api = create_http_app(
        None, application_factory=lambda material: _Application(),
        model_service_defaults={"*": "localhost:9000"},
    )
    request = _upload_request(target_state="open")
    request["model_services"] = {"grasp": "localhost:9001"}
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post(
            "/api/v1/run/launch", json=request, headers={"Idempotency-Key": "ambiguous-model-binding"},
        )
        assert response.status_code == 422
        assert response.json()["error"]["code"] == "model_bindings_ambiguous"
        assert (await client.get("/api/v1/run")).json()["slot_generation"] == 0


@pytest.mark.asyncio
async def test_model_runtime_credentials_live_until_close_and_never_public() -> None:
    materials = []
    secret = 'private-model-credential-7ab'

    def factory(material):
        materials.append(material)
        name = material.model_services['model']['token_env']
        assert os.environ[name] == secret
        assert secret not in repr(material)
        return _Application()

    api = create_http_app(None, application_factory=factory)
    request = _upload_request(target_state='open')
    request['model_services'] = {'model': {'endpoint': 'http://localhost:9010', 'token_env': 'OLD_TOKEN'}}
    request['model_credentials'] = {'model': secret}
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post('/api/v1/run/launch', json=request, headers={'Idempotency-Key': 'credential-launch'})
        terminal = await _terminal(client, response.json()['operation_id'])
        assert terminal['state'] == 'succeeded'
        name = materials[0].model_services['model']['token_env']
        assert name.startswith('FASTSIM_MODEL_LAUNCH_') and os.environ[name] == secret
        assert secret not in json.dumps(terminal)
        assert secret not in (await client.get('/api/v1/run')).text
        same = await client.post('/api/v1/run/launch', json=request, headers={'Idempotency-Key': 'credential-launch'})
        assert same.status_code == 202
        request['model_credentials']['model'] = 'different-secret'
        conflict = await client.post('/api/v1/run/launch', json=request, headers={'Idempotency-Key': 'credential-launch'})
        assert conflict.status_code == 409
        assert 'different-secret' not in conflict.text
    assert name not in os.environ


@pytest.mark.asyncio
async def test_model_runtime_credentials_cleanup_after_compile_failure() -> None:
    names = []
    def factory(material):
        names.append(material.model_services['model']['token_env'])
        raise ValueError('private-compile-token')
    api = create_http_app(None, application_factory=factory)
    request = _upload_request(target_state='open')
    request['model_services'] = {'model': 'http://localhost:9010'}
    request['model_credentials'] = {'model': 'private-compile-token'}
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post('/api/v1/run/launch', json=request, headers={'Idempotency-Key': 'credential-failed'})
        terminal = await _terminal(client, response.json()['operation_id'])
        assert terminal['state'] == 'failed'
        assert 'private-compile-token' not in json.dumps(terminal)
        assert names[0] not in os.environ


@pytest.mark.asyncio
@pytest.mark.parametrize('credentials', [{'unknown': 'private-token'}, {'model': ''}, {'model': 'bad\nsecret'}])
async def test_invalid_model_credentials_do_not_claim_slot(credentials):
    api = create_http_app(None, application_factory=lambda material: _Application())
    request = _upload_request()
    request['model_services'] = {'model': 'localhost:9010'}
    request['model_credentials'] = credentials
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post('/api/v1/run/launch', json=request, headers={'Idempotency-Key': 'credential-invalid'})
        assert response.status_code == 422
        assert 'private-token' not in response.text and 'bad' not in response.text
        assert (await client.get('/api/v1/run')).json()['slot_generation'] == 0


def test_model_credentials_are_private_unique_and_cleanup_is_independent(tmp_path):
    from fastsim_plugin_server.model_credentials import bind_model_credentials
    from fastsim_plugin_server.models import RunLaunchRequest
    request = _upload_request()
    request['model_services'] = {'model': 'localhost:9010'}
    request['model_credentials'] = {'model': 'private-unique-token'}
    dto = RunLaunchRequest.model_validate(request)
    assert 'private-unique-token' not in repr(dto)
    assert 'model_credentials' not in dto.model_dump(mode='json')
    material = LaunchMaterial(tmp_path/'run.yaml', model_services=dto.model_services)
    first = bind_model_credentials(material, dto.model_credentials)
    second = bind_model_credentials(material, dto.model_credentials)
    a, b = (item.model_services['model']['token_env'] for item in [first, second])
    try:
        assert a != b and os.environ[a] == os.environ[b]
        first.model_credentials.close()
        assert a not in os.environ and b in os.environ
    finally:
        first.model_credentials.close()
        second.model_credentials.close()


@pytest.mark.asyncio
async def test_abandoned_model_factory_retains_credentials_until_close():
    started, release = threading.Event(), threading.Event()
    names = []
    def factory(material):
        name = material.model_services['model']['token_env']
        names.append(name)
        started.set()
        assert release.wait(3)
        assert os.environ[name] == 'late-private-token'
        return _Application()
    api = create_http_app(None, settings=ServerSettings(shutdown_timeout_s=.1), application_factory=factory)
    request = _upload_request(target_state='open')
    request['model_services'] = {'model': 'localhost:9010'}
    request['model_credentials'] = {'model': 'late-private-token'}
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post('/api/v1/run/launch', json=request, headers={'Idempotency-Key': 'late-credentials'})
        assert response.status_code == 202
        assert await asyncio.to_thread(started.wait, 1)
        close_task = asyncio.create_task(api.state.fastsim_controller.close())
        await asyncio.sleep(.2)
        assert not close_task.done() and names[0] in os.environ
        release.set()
        await asyncio.wait_for(close_task, 2)
        assert names[0] not in os.environ
