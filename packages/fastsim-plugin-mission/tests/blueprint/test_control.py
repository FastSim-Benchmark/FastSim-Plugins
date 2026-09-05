from __future__ import annotations

import asyncio
import json
import socket
import stat
import struct
from dataclasses import replace
from pathlib import Path

import pytest

from fastsim_plugin_mission.blueprint.control import (
    CONTROL_SCHEMA,
    ControlIdentity,
    ControlLimits,
    MissionControlClient,
    MissionControlError,
    MissionControlServer,
)


class Backend:
    def __init__(self) -> None:
        self.identity = ControlIdentity("run-1", "mission", "a" * 64, "b" * 64, "execution-1")
        self.revision = 0
        self.calls = 0
        self.records: dict[str, dict[str, object]] = {}
        self.started = asyncio.Event()
        self.finish = asyncio.Event()
        self.finished = asyncio.Event()
        self.error: Exception | None = None
        self.extra_snapshot: dict[str, object] = {}
        self.nodes: list[dict[str, object]] = []

    def snapshot(self, *, offset: int = 0, limit: int = 100, expected_revision: int | None = None) -> dict[str, object]:
        if expected_revision is not None and expected_revision != self.revision:
            raise MissionControlError("SNAPSHOT_CHANGED", "The snapshot revision changed; restart pagination")
        return {
            "revision": self.revision,
            "total": len(self.nodes),
            "nodes": self.nodes[offset : offset + limit],
            "has_more": offset + limit < len(self.nodes),
            **self.extra_snapshot,
        }

    def events(self, after: int, limit: int) -> dict[str, object]:
        return {"events": [], "after": after, "limit": limit, "next_after": after}

    async def command(
        self, command_id: str, expected_revision: int, kind: str, args: dict[str, object]
    ) -> dict[str, object]:
        if command_id in self.records:
            return self.records[command_id]
        if expected_revision != self.revision:
            raise MissionControlError("REVISION_MISMATCH", "The command revision is stale")
        if self.error is not None:
            raise self.error
        self.calls += 1
        self.records[command_id] = {"command_id": command_id, "state": "accepted", "kind": kind, "args": args}
        self.started.set()
        await self.finish.wait()
        self.revision += 1
        self.records[command_id] = {"command_id": command_id, "state": "succeeded", "revision": self.revision}
        self.finished.set()
        return self.records[command_id]

    def command_status(self, command_id: str) -> dict[str, object]:
        if command_id not in self.records:
            raise MissionControlError("COMMAND_NOT_FOUND", "The command was not admitted")
        return self.records[command_id]


def _request(backend: Backend, method: str = "snapshot", params: dict[str, object] | None = None) -> dict[str, object]:
    return {
        "schema": CONTROL_SCHEMA,
        "request_id": "request-1",
        "identity": backend.identity.to_dict(),
        "method": method,
        "params": params or {},
    }


def _command(command_id: str = "command-1", revision: int = 0) -> dict[str, object]:
    return {"command_id": command_id, "expected_revision": revision, "kind": "pause_dispatch", "args": {}}


async def _raw(path: Path, raw: bytes) -> dict[str, object]:
    reader, writer = await asyncio.open_unix_connection(str(path))
    try:
        writer.write(struct.pack("!I", len(raw)) + raw)
        await writer.drain()
        async with asyncio.timeout(1):
            length = struct.unpack("!I", await reader.readexactly(4))[0]
            return json.loads(await reader.readexactly(length))
    finally:
        writer.close()
        await writer.wait_closed()


def test_socket_queries_command_revision_and_idempotency(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        backend.finish.set()
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        assert server.running
        assert stat.S_IMODE(path.parent.stat().st_mode) == 0o700
        assert stat.S_IMODE(path.stat().st_mode) == 0o600
        client = MissionControlClient(path, backend.identity)
        try:
            assert await client.request("snapshot", {}, request_id="snapshot") == backend.snapshot()
            assert await client.request("events", {"after": 12, "limit": 5}, request_id="events") == {
                "events": [],
                "after": 12,
                "limit": 5,
                "next_after": 12,
            }
            first = await client.request("command", _command(), request_id="first")
            assert first["state"] == "succeeded"
            assert await client.request("command", _command(), request_id="duplicate") == first
            assert await client.request("command_status", {"command_id": "command-1"}, request_id="status") == first
            assert backend.calls == 1
            with pytest.raises(MissionControlError, match="stale") as error:
                await client.request("command", _command("stale"), request_id="stale")
            assert error.value.code == "REVISION_MISMATCH"
        finally:
            await server.close()
        assert not server.running
        assert not path.exists()
        assert not path.parent.exists()
        await server.close()
        with pytest.raises(MissionControlError) as error:
            await server.start()
        assert error.value.code == "INVALID_LIFECYCLE"

    asyncio.run(scenario())


@pytest.mark.parametrize("field", ["run_id", "plugin_instance", "plan_digest", "blueprint_digest", "execution_id"])
def test_every_identity_field_is_fenced(tmp_path: Path, field: str) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        try:
            request = _request(backend, "command", _command())
            identity = backend.identity.to_dict()
            identity[field] = "c" * 64 if field.endswith("digest") else "different"
            request["identity"] = identity
            response = await _raw(path, json.dumps(request).encode())
            assert response["error"]["code"] == "IDENTITY_MISMATCH"
            assert backend.calls == 0
        finally:
            await server.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("raw", [b'{"x":1,"x":2}', b'{"x":NaN}', b'{"x":Infinity}', b"[]", b"\xff"])
def test_strict_json_rejects_invalid_frames_without_backend_calls(tmp_path: Path, raw: bytes) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        try:
            response = await _raw(path, raw)
            assert response["error"]["code"] == "INVALID_JSON"
            assert backend.calls == 0
        finally:
            await server.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("method", "params", "code"),
    [
        ("unknown", {}, "UNKNOWN_METHOD"),
        ("snapshot", {"extra": 1}, "INVALID_REQUEST"),
        ("snapshot", {"offset": -1}, "INVALID_REQUEST"),
        ("snapshot", {"limit": 0}, "INVALID_REQUEST"),
        ("snapshot", {"limit": 201}, "INVALID_REQUEST"),
        ("snapshot", {"expected_revision": True}, "INVALID_REQUEST"),
        ("events", {"after": True, "limit": 1}, "INVALID_REQUEST"),
        ("events", {"after": 0, "limit": 0}, "INVALID_REQUEST"),
        ("events", {"after": 0, "limit": 201}, "INVALID_REQUEST"),
        ("command", {**_command(), "expected_revision": -1}, "INVALID_REQUEST"),
        ("command", {**_command(), "args": []}, "INVALID_REQUEST"),
        ("command_status", {"command_id": "missing"}, "COMMAND_NOT_FOUND"),
    ],
)
def test_method_parameter_validation(tmp_path: Path, method: str, params: dict[str, object], code: str) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        try:
            client = MissionControlClient(path, backend.identity)
            with pytest.raises(MissionControlError) as error:
                await client.request(method, params, request_id="invalid")
            assert error.value.code == code
            assert backend.calls == 0
        finally:
            await server.close()

    asyncio.run(scenario())


def test_pending_command_limit_timeout_and_close_preserve_submitted_work(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        limits = ControlLimits(max_pending_commands=1, command_timeout_s=0.05, close_timeout_s=0.01)
        server = MissionControlServer(backend, path, limits=limits)
        await server.start()
        client = MissionControlClient(path, backend.identity, limits=limits)
        command = asyncio.create_task(client.request("command", _command(), request_id="first"))
        await asyncio.wait_for(backend.started.wait(), 1)
        with pytest.raises(MissionControlError) as full:
            await client.request("command", _command("second"), request_id="second")
        assert full.value.code == "COMMAND_LIMIT"
        assert backend.calls == 1
        with pytest.raises(MissionControlError) as pending:
            await command
        assert pending.value.code == "COMMAND_PENDING"
        assert pending.value.details == {"command_id": "command-1", "outcome": "pending"}
        status = await client.request("command_status", {"command_id": "command-1"}, request_id="status")
        assert status["state"] == "accepted"
        with pytest.raises(MissionControlError) as draining:
            await server.close()
        assert draining.value.code == "COMMANDS_NOT_DRAINED"
        assert not path.exists()
        assert not backend.finished.is_set()
        backend.finish.set()
        await asyncio.wait_for(backend.finished.wait(), 1)
        await server.close()
        assert backend.revision == 1

    asyncio.run(scenario())


def test_disconnected_client_does_not_cancel_command(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        _, writer = await asyncio.open_unix_connection(str(path))
        raw = json.dumps(_request(backend, "command", _command())).encode()
        writer.write(struct.pack("!I", len(raw)) + raw)
        await writer.drain()
        await asyncio.wait_for(backend.started.wait(), 1)
        writer.close()
        await writer.wait_closed()
        backend.finish.set()
        await asyncio.wait_for(backend.finished.wait(), 1)
        await server.close()
        assert backend.records["command-1"]["state"] == "succeeded"

    asyncio.run(scenario())


def test_backend_error_is_redacted_and_command_task_has_no_exception(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        backend.error = RuntimeError("secret backend diagnostic")
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        client = MissionControlClient(path, backend.identity)
        loop = asyncio.get_running_loop()
        previous_factory = loop.get_task_factory()
        observed_errors: list[BaseException | None] = []

        def task_factory(loop, coroutine, context=None):
            task = asyncio.Task(coroutine, loop=loop, context=context)

            def observe(completed):
                if completed.get_name().startswith("mission-control-command:") and not completed.cancelled():
                    observed_errors.append(completed.exception())

            task.add_done_callback(observe)
            return task

        loop.set_task_factory(task_factory)
        try:
            with pytest.raises(MissionControlError) as error:
                await client.request("command", _command(), request_id="error")
            assert error.value.code == "BACKEND_ERROR"
            assert "secret" not in str(error.value)
            assert await client.request("snapshot", {}, request_id="after") == backend.snapshot()
            assert observed_errors == [None]
        finally:
            await server.close()
            loop.set_task_factory(previous_factory)

    asyncio.run(scenario())


def test_snapshot_pages_require_one_revision_and_include_all_nodes(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        backend.nodes = [{"id": f"node-{index}"} for index in range(350)]
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(backend, path)
        await server.start()
        client = MissionControlClient(path, backend.identity)
        try:
            first = await client.request("snapshot", {"limit": 200}, request_id="first")
            second = await client.request(
                "snapshot", {"offset": 200, "limit": 200, "expected_revision": first["revision"]}, request_id="second"
            )
            assert first["total"] == second["total"] == 350
            assert first["has_more"] is True
            assert second["has_more"] is False
            assert first["nodes"] + second["nodes"] == backend.nodes
            backend.revision += 1
            with pytest.raises(MissionControlError) as changed:
                await client.request(
                    "snapshot", {"offset": 200, "expected_revision": first["revision"]}, request_id="changed"
                )
            assert changed.value.code == "SNAPSHOT_CHANGED"
        finally:
            await server.close()

    asyncio.run(scenario())


def test_frame_and_json_structure_limits(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        limits = ControlLimits(max_frame_bytes=1024, max_json_depth=8, max_json_nodes=100)
        server = MissionControlServer(backend, path, limits=limits)
        await server.start()
        try:
            response = await _raw(path, b"x" * 1025)
            assert response["error"]["code"] == "FRAME_TOO_LARGE"
            nested: object = 0
            for _ in range(10):
                nested = [nested]
            response = await _raw(path, json.dumps({"nested": nested}).encode())
            assert response["error"]["code"] == "JSON_LIMIT"
            response = await _raw(path, json.dumps({"many": [0] * 101}).encode())
            assert response["error"]["code"] == "JSON_LIMIT"
            backend.extra_snapshot = {"large": "x" * 2048}
            client = MissionControlClient(path, backend.identity, limits=limits)
            with pytest.raises(MissionControlError) as error:
                await client.request("snapshot", {}, request_id="large")
            assert error.value.code == "FRAME_TOO_LARGE"
        finally:
            await server.close()

    asyncio.run(scenario())


def test_partial_frame_timeout_and_client_limit(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        path = tmp_path / "control" / "mission.sock"
        limits = ControlLimits(max_clients=1, read_timeout_s=0.1)
        server = MissionControlServer(backend, path, limits=limits)
        await server.start()
        reader, writer = await asyncio.open_unix_connection(str(path))
        writer.write(b"\x00")
        await writer.drain()
        other_reader, other_writer = await asyncio.open_unix_connection(str(path))
        try:
            assert await asyncio.wait_for(other_reader.read(1), 1) == b""
            length = struct.unpack("!I", await asyncio.wait_for(reader.readexactly(4), 1))[0]
            response = json.loads(await reader.readexactly(length))
            assert response["error"]["code"] == "REQUEST_TIMEOUT"
        finally:
            writer.close()
            other_writer.close()
            await writer.wait_closed()
            await other_writer.wait_closed()
            await server.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("existing_kind", ["file", "socket", "symlink"])
def test_start_never_overwrites_existing_paths(tmp_path: Path, existing_kind: str) -> None:
    async def scenario() -> None:
        path = tmp_path / "control" / "mission.sock"
        path.parent.mkdir(mode=0o700)
        original_socket: socket.socket | None = None
        if existing_kind == "file":
            path.write_text("do not delete")
        elif existing_kind == "symlink":
            path.symlink_to(tmp_path / "missing")
        else:
            original_socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            original_socket.bind(str(path))
        original_inode = path.lstat().st_ino
        server = MissionControlServer(Backend(), path)
        try:
            with pytest.raises(MissionControlError) as error:
                await server.start()
            assert error.value.code == "SOCKET_PATH_EXISTS"
            await server.close()
            assert path.lstat().st_ino == original_inode
        finally:
            if original_socket is not None:
                original_socket.close()

    asyncio.run(scenario())


def test_close_preserves_replaced_socket_and_foreign_files(tmp_path: Path) -> None:
    async def scenario() -> None:
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(Backend(), path)
        await server.start()
        path.unlink()
        path.write_text("replacement")
        foreign = path.parent / "foreign"
        foreign.write_text("keep")
        await server.close()
        assert path.read_text() == "replacement"
        assert foreign.read_text() == "keep"

    asyncio.run(scenario())


def test_existing_directory_permissions_are_not_modified(tmp_path: Path) -> None:
    async def scenario() -> None:
        directory = tmp_path / "unsafe"
        directory.mkdir(mode=0o755)
        server = MissionControlServer(Backend(), directory / "mission.sock")
        with pytest.raises(MissionControlError) as error:
            await server.start()
        assert error.value.code == "UNSAFE_SOCKET_DIRECTORY"
        assert stat.S_IMODE(directory.stat().st_mode) == 0o755
        await server.close()
        assert directory.is_dir()

    asyncio.run(scenario())


def test_client_reports_unknown_command_outcome_on_connection_loss(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        client = MissionControlClient(tmp_path / "missing.sock", backend.identity)
        with pytest.raises(MissionControlError) as error:
            await client.request("command", _command(), request_id="lost")
        assert error.value.code == "CONNECTION_LOST"
        assert error.value.details["outcome"] == "unknown"

    asyncio.run(scenario())


def test_control_limits_and_identity_are_strict() -> None:
    for overrides in ({"max_clients": True}, {"max_pending_commands": 0}, {"read_timeout_s": float("nan")}):
        with pytest.raises(ValueError):
            replace(ControlLimits(), **overrides)
    with pytest.raises(ValueError):
        ControlIdentity("run", "mission", "invalid", "b" * 64, "execution")
