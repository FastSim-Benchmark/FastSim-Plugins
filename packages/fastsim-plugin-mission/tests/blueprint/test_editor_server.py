from __future__ import annotations

import asyncio
import fcntl
import hashlib
import json
import os
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from dataclasses import replace
from pathlib import Path
from urllib.parse import quote

import pytest

from fastsim_plugin_mission.blueprint.cli import validate_text
from fastsim_plugin_mission.blueprint.control import (
    ControlIdentity,
    ControlLimits,
    MissionControlError,
    MissionControlServer,
)
from fastsim_plugin_mission.blueprint.editor_server import EditorLimits, EditorServer

AUTHOR = "# 作者注释\nschema: mission-blueprint/1\nname: sample\nentry: start\nnodes:\n  start: {kind: success}\n"


@asynccontextmanager
async def running(tmp_path: Path, **kwargs: object) -> AsyncIterator[EditorServer]:
    workspace, runs = tmp_path / "workspace", tmp_path / "runs"
    workspace.mkdir(exist_ok=True)
    runs.mkdir(exist_ok=True)
    server = EditorServer(workspace, runs, **kwargs)
    await server.start()
    try:
        yield server
    finally:
        await server.close()


async def raw_request(server: EditorServer, raw: bytes) -> tuple[int, dict[str, str], bytes]:
    reader, writer = await asyncio.open_connection("127.0.0.1", server.port)
    try:
        writer.write(raw)
        await writer.drain()
        async with asyncio.timeout(3):
            head = (await reader.readuntil(b"\r\n\r\n")).decode("ascii").split("\r\n")
            status = int(head[0].split(" ")[1])
            headers = dict(line.split(": ", 1) for line in head[1:-2])
            return status, headers, await reader.readexactly(int(headers["Content-Length"]))
    finally:
        writer.close()
        await writer.wait_closed()


async def request(
    server: EditorServer,
    method: str,
    path: str,
    body: object = None,
    *,
    headers: dict[str, str] | None = None,
    authenticated: bool = True,
) -> tuple[int, dict[str, str], object]:
    raw = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=True).encode() if body is not None else b""
    fields = {"Host": f"127.0.0.1:{server.port}", "Content-Length": str(len(raw)), "Origin": server.origin}
    if authenticated:
        fields["Authorization"] = f"Bearer {server.token}"
    if method in {"POST", "PUT"}:
        fields["Content-Type"] = "application/json"
    fields.update(headers or {})
    head = f"{method} {path} HTTP/1.1\r\n" + "".join(f"{key}: {value}\r\n" for key, value in fields.items())
    status, response_headers, content = await raw_request(server, head.encode() + b"\r\n" + raw)
    value = json.loads(content) if response_headers.get("Content-Type", "").startswith("application/json") else content
    return status, response_headers, value


def document_path(name: str = "task.yaml", *, layout: bool = False) -> str:
    return f"/api/{'layout' if layout else 'document'}?path={quote(name, safe='')}"


def test_author_text_etag_compare_save_and_external_conflict(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            path = tmp_path / "workspace" / "task.yaml"
            path.write_text(AUTHOR, encoding="utf-8")
            status, headers, result = await request(server, "GET", document_path())
            assert status == 200 and result["result"]["text"] == AUTHOR
            digest = hashlib.sha256(AUTHOR.encode()).hexdigest()
            assert headers["ETag"] == f'"{digest}"'
            assert result["result"]["etag"] == digest
            edited = AUTHOR.replace("sample", "'preserved quotes'") + "# final comment\n"
            status, _, error = await request(server, "PUT", document_path(), {"text": edited})
            assert status == 428 and error["error"]["code"] == "SAVE_PRECONDITION_REQUIRED"
            status, newer, _ = await request(
                server, "PUT", document_path(), {"text": edited}, headers={"If-Match": headers["ETag"]}
            )
            assert status == 200 and path.read_text(encoding="utf-8") == edited
            external = edited + "# external editor changed this\n"
            path.write_text(external, encoding="utf-8")
            status, _, error = await request(
                server, "PUT", document_path(), {"text": AUTHOR}, headers={"If-Match": newer["ETag"]}
            )
            assert status == 409 and error["error"]["code"] == "DOCUMENT_CHANGED"
            assert path.read_text(encoding="utf-8") == external
            assert sorted(item.name for item in path.parent.iterdir()) == ["task.yaml"]

    asyncio.run(scenario())


def test_concurrent_saves_and_create_do_not_overwrite_a_winner(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            endpoint = document_path()
            answers = await asyncio.gather(
                request(server, "PUT", endpoint, {"text": "first"}, headers={"If-None-Match": "*"}),
                request(server, "PUT", endpoint, {"text": "second"}, headers={"If-None-Match": "*"}),
            )
            assert sorted(answer[0] for answer in answers) == [200, 409]
            _, headers, _ = await request(server, "GET", endpoint)
            answers = await asyncio.gather(
                request(server, "PUT", endpoint, {"text": "third"}, headers={"If-Match": headers["ETag"]}),
                request(server, "PUT", endpoint, {"text": "fourth"}, headers={"If-Match": headers["ETag"]}),
            )
            assert sorted(answer[0] for answer in answers) == [200, 409]
            winner = next(answer[2]["result"]["text"] for answer in answers if answer[0] == 200)
            assert (tmp_path / "workspace" / "task.yaml").read_text() == winner

    asyncio.run(scenario())


def test_layout_is_separate_and_exact_text_is_preserved(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            path = tmp_path / "workspace" / "task.yaml"
            path.write_text(AUTHOR, encoding="utf-8")
            layout = '{\n  "nodes": {"start": {"x": 12, "y": 9}}\n}\n'
            status, headers, _ = await request(
                server, "PUT", document_path(layout=True), {"text": layout}, headers={"If-None-Match": "*"}
            )
            assert status == 200
            assert (path.parent / "task.yaml.layout.json").read_text() == layout
            assert path.read_text(encoding="utf-8") == AUTHOR
            status, _, result = await request(
                server,
                "PUT",
                document_path(layout=True),
                {"text": '{"nodes":{},"nodes":{}}', "expected_digest": headers["ETag"][1:-1]},
            )
            assert status == 400 and result["error"]["code"] == "JSON_INVALID"
            status, _, result = await request(server, "GET", document_path(layout=True))
            assert status == 200 and result["result"]["text"] == layout

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "name",
    [
        "/task.yaml",
        "../task.yaml",
        "sub/../../task.yaml",
        "sub//task.yaml",
        "./task.yaml",
        "x\\task.yaml",
        "link.yaml",
        "linked/task.yaml",
        "hard.yaml",
        "secret.txt",
    ],
)
def test_workspace_path_and_file_types_are_confined(tmp_path: Path, name: str) -> None:
    async def scenario() -> None:
        outside = tmp_path / "task.yaml"
        outside.write_text("secret")
        async with running(tmp_path) as server:
            workspace = tmp_path / "workspace"
            (workspace / "link.yaml").symlink_to(outside)
            (workspace / "linked").symlink_to(tmp_path, target_is_directory=True)
            os.link(outside, workspace / "hard.yaml")
            status, _, _ = await request(server, "GET", document_path(name))
            assert status == 403
            status, _, _ = await request(
                server,
                "PUT",
                document_path(name),
                {"text": "overwrite", "expected_digest": hashlib.sha256(b"secret").hexdigest()},
            )
            assert status == 403
            assert outside.read_text() == "secret"

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("headers", "authenticated", "code"),
    [
        ({"Host": "evil.test"}, True, "HOST_FORBIDDEN"),
        ({"Origin": "https://evil.test"}, True, "ORIGIN_FORBIDDEN"),
        ({}, False, "TOKEN_REQUIRED"),
        ({"Authorization": "Bearer wrong"}, True, "TOKEN_REQUIRED"),
    ],
)
def test_host_origin_and_token_reject_untrusted_requests(
    tmp_path: Path, headers: dict[str, str], authenticated: bool, code: str
) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            status, _, result = await request(
                server, "GET", document_path(), headers=headers, authenticated=authenticated
            )
            assert status in {401, 403} and result["error"]["code"] == code
            assert server.token not in json.dumps(result)

    asyncio.run(scenario())


def test_startup_secret_is_fragment_only_and_static_assets_are_confined(tmp_path: Path) -> None:
    async def scenario() -> None:
        assets = tmp_path / "assets"
        assets.mkdir()
        (assets / "index.html").write_text("<!doctype html><title>Editor</title>")
        (assets / "app.js").write_text("export const value = 1;")
        (assets / "secret.yaml").write_text("secret")
        (assets / "link.js").symlink_to(assets / "app.js")
        async with running(tmp_path, assets=assets) as server:
            assert server.startup_url == server.origin + "/#token=" + server.token
            status, headers, result = await request(server, "GET", "/", authenticated=False)
            assert status == 200 and result == b"<!doctype html><title>Editor</title>"
            policy = dict(
                directive.strip().split(" ", 1) for directive in headers["Content-Security-Policy"].split(";")
            )
            assert policy["default-src"] == policy["script-src"] == policy["style-src"] == "'self'"
            assert policy["style-src-attr"] == "'unsafe-inline'"
            assert policy["object-src"] == policy["frame-ancestors"] == policy["base-uri"] == "'none'"
            assert headers["Referrer-Policy"] == "no-referrer"
            assert server.token.encode() not in result
            for path in ("/../assets/app.js", "/%2e%2e/assets/app.js", "/link.js", "/secret.yaml"):
                assert (await request(server, "GET", path, authenticated=False))[0] == 403
            assert (
                await request(server, "GET", f"/api/document?path=task.yaml&token={server.token}", authenticated=False)
            )[0] == 401
            assert not list((tmp_path / "workspace").iterdir())
        await server.close()
        with pytest.raises(RuntimeError):
            await server.start()

    asyncio.run(scenario())


def test_in_memory_validation_reuses_cli_and_reports_compilation_failure(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            for text in (AUTHOR, AUTHOR.replace("kind: success", "kind: unknown"), AUTHOR + "entry: duplicate\n"):
                status, _, result = await request(server, "POST", "/api/validate", {"text": text})
                assert status == 200 and result["result"] == validate_text(text)
                assert result["result"]["checks"]["physical_validation"] is False
                if text != AUTHOR:
                    assert result["result"]["valid"] is False
                    assert result["result"]["diagnostics"][0]["code"]
                    assert result["result"]["diagnostics"][0]["path"]
            assert not list((tmp_path / "workspace").iterdir())

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "raw",
    [
        b'{"text":"a","text":"b"}',
        b'{"text":NaN}',
        b'{"text":1e999}',
        b'{"text":"\\ud800"}',
        b'{"\\ud800":0}',
        b"[]",
        b"\xff",
    ],
)
def test_json_rejects_ambiguity_nonportable_values_and_invalid_encoding(tmp_path: Path, raw: bytes) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            status, _, result = await request(server, "POST", "/api/validate", raw)
            assert status == 400 and result["error"]["code"] == "JSON_INVALID"

    asyncio.run(scenario())


def test_file_body_header_and_response_limits(tmp_path: Path) -> None:
    async def scenario() -> None:
        limits = EditorLimits(
            max_header_bytes=512,
            max_request_bytes=2048,
            max_response_bytes=500,
            max_file_bytes=512,
            max_layout_bytes=256,
        )
        async with running(tmp_path, limits=limits) as server:
            path = tmp_path / "workspace" / "task.yaml"
            path.write_text("x" * 513)
            status, _, result = await request(server, "GET", document_path())
            assert status == 413 and result["error"]["code"] == "FILE_TOO_LARGE"
            status, _, result = await request(server, "POST", "/api/validate", {"text": "x" * 2048})
            assert status == 413 and result["error"]["code"] == "REQUEST_TOO_LARGE"
            status, _, result = await request(server, "GET", "/", headers={"X-Large": "x" * 512})
            assert status == 431 and result["error"]["code"] == "HEADERS_TOO_LARGE"
            path.write_text("initial")
            status, _, result = await request(
                server,
                "PUT",
                document_path(),
                {"text": "\n" * 250, "expected_digest": hashlib.sha256(b"initial").hexdigest()},
            )
            assert status == 413 and result["error"]["code"] == "RESPONSE_TOO_LARGE"
            assert path.read_text() == "initial"

    asyncio.run(scenario())


def test_locked_document_refuses_promptly_and_removed_document_conflicts(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path) as server:
            path = tmp_path / "workspace" / "task.yaml"
            path.write_text(AUTHOR, encoding="utf-8")
            body = {"text": "changed", "expected_digest": hashlib.sha256(AUTHOR.encode()).hexdigest()}
            with path.open() as locked:
                fcntl.flock(locked.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                status, _, result = await request(server, "PUT", document_path(), body)
                assert status == 409 and result["error"]["code"] == "DOCUMENT_BUSY"
            path.unlink()
            assert (await request(server, "PUT", document_path(), body))[0] == 409

    asyncio.run(scenario())


def test_http_ambiguity_and_incomplete_requests_are_bounded(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path, limits=EditorLimits(read_timeout_s=0.03)) as server:
            for header in (
                "Host: duplicate\r\n",
                "Transfer-Encoding: chunked\r\n",
                "Bad Name: x\r\n",
                "X-Nul: \x00\r\n",
            ):
                raw = f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{server.port}\r\n{header}\r\n".encode()
                status, _, body = await raw_request(server, raw)
                assert status == 400 and json.loads(body)["error"]["code"] == "HTTP_INVALID"
            status, _, body = await raw_request(server, b"GET / HTTP/1.1\r\n")
            assert status == 408 and json.loads(body)["error"]["code"] == "REQUEST_TIMEOUT"

    asyncio.run(scenario())


def test_connection_limit_refuses_excess_clients(tmp_path: Path) -> None:
    async def scenario() -> None:
        async with running(tmp_path, limits=EditorLimits(max_clients=1)) as server:
            reader, writer = await asyncio.open_connection("127.0.0.1", server.port)
            try:
                # The first accepted connection intentionally has no complete
                # request; a second one must not allocate another request task.
                status, _, _ = await request(server, "GET", "/")
                assert status == 503
                writer.write(f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{server.port}\r\n\r\n".encode())
                await writer.drain()
                async with asyncio.timeout(1):
                    assert (await reader.read()).startswith(b"HTTP/1.1 200 ")
            finally:
                writer.close()
                await writer.wait_closed()

    asyncio.run(scenario())


class Backend:
    def __init__(self) -> None:
        self.identity = ControlIdentity("run-1", "mission", "a" * 64, "b" * 64, "execution-1")
        self.revision = 0
        self.calls: list[tuple[str, int, str, dict[str, object]]] = []
        self.records: dict[str, dict[str, object]] = {}
        self.finish = asyncio.Event()
        self.finished = asyncio.Event()
        self.extra: dict[str, object] = {}

    def snapshot(self, *, offset: int = 0, limit: int = 100, expected_revision: int | None = None) -> dict[str, object]:
        return {"revision": self.revision, "nodes": [], "total": 0, "has_more": False, **self.extra}

    def events(self, after: int, limit: int) -> dict[str, object]:
        return {"events": [], "next_after": after, "limit": limit}

    def value(
        self,
        value_id: str,
        *,
        offset: int = 0,
        limit: int = 32768,
        expected_revision: int | None = None,
        content_digest: str | None = None,
    ) -> dict[str, object]:
        return {
            "value_id": value_id,
            "offset": offset,
            "limit": limit,
            "revision": expected_revision,
            "content_digest": content_digest,
        }

    async def command(
        self, command_id: str, expected_revision: int, kind: str, args: dict[str, object]
    ) -> dict[str, object]:
        if command_id in self.records:
            return self.records[command_id]
        if expected_revision != self.revision:
            raise MissionControlError("REVISION_CONFLICT", "stale revision")
        self.calls.append((command_id, expected_revision, kind, args))
        self.records[command_id] = {"state": "accepted", "command_id": command_id}
        await self.finish.wait()
        self.revision += 1
        self.records[command_id] = {"state": "succeeded", "command_id": command_id, "revision": self.revision}
        self.finished.set()
        return self.records[command_id]

    def command_status(self, command_id: str) -> dict[str, object]:
        return self.records[command_id]


def control_body(backend: Backend, method: str, params: dict[str, object] | None = None) -> dict[str, object]:
    return {
        "socket": "control/mission.sock",
        "identity": backend.identity.to_dict(),
        "method": method,
        "params": params or {},
        "request_id": "request-from-editor",
    }


def test_public_ipc_proxy_preserves_identity_values_revision_and_command_ids(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        backend.finish.set()
        async with running(tmp_path) as server:
            ipc = MissionControlServer(backend, tmp_path / "runs" / "control" / "mission.sock")
            await ipc.start()
            try:
                status, _, result = await request(server, "POST", "/api/control", control_body(backend, "snapshot"))
                assert status == 200 and result["result"] == backend.snapshot()
                parameters = {
                    "value_id": "value-1",
                    "offset": 12,
                    "limit": 48,
                    "expected_revision": 0,
                    "content_digest": "c" * 64,
                }
                status, _, result = await request(
                    server, "POST", "/api/control", control_body(backend, "value", parameters)
                )
                assert status == 200 and result["result"] == backend.value(**parameters)
                event_params = {"after": 23, "limit": 8}
                status, _, result = await request(
                    server, "POST", "/api/control", control_body(backend, "events", event_params)
                )
                assert status == 200 and result["result"] == backend.events(**event_params)
                command = {
                    "command_id": "unique-command-1",
                    "expected_revision": 0,
                    "kind": "pause_dispatch",
                    "args": {},
                }
                body = control_body(backend, "command", command)
                first = await request(server, "POST", "/api/control", body)
                second = await request(server, "POST", "/api/control", body)
                assert first[0] == second[0] == 200 and first[2] == second[2]
                assert backend.calls == [("unique-command-1", 0, "pause_dispatch", {})]
                status, _, result = await request(
                    server,
                    "POST",
                    "/api/control",
                    control_body(backend, "command_status", {"command_id": "unique-command-1"}),
                )
                assert status == 200 and result == first[2]
                command["command_id"] = "unique-command-2"
                status, _, result = await request(server, "POST", "/api/control", body)
                assert status == 409 and result["error"]["code"] == "REVISION_CONFLICT"
                body["identity"] = replace(backend.identity, execution_id="different").to_dict()
                status, _, result = await request(server, "POST", "/api/control", body)
                # The public client rejects the different response identity
                # before exposing the server's IDENTITY_MISMATCH payload.
                assert status == 502 and result["error"]["code"] == "INVALID_RESPONSE"
                assert len(backend.calls) == 1
            finally:
                await ipc.close()

    asyncio.run(scenario())


def test_control_socket_cannot_escape_run_root_or_use_symlink(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        ipc = MissionControlServer(backend, tmp_path / "outside" / "mission.sock")
        await ipc.start()
        try:
            async with running(tmp_path) as server:
                (tmp_path / "runs" / "link.sock").symlink_to(ipc.socket_path)
                os.link(ipc.socket_path, tmp_path / "runs" / "hard.sock")
                for path in (str(ipc.socket_path), "../outside/mission.sock", "link.sock", "hard.sock"):
                    body = control_body(backend, "snapshot")
                    body["socket"] = path
                    status, _, _ = await request(server, "POST", "/api/control", body)
                    assert status == 403
                assert not backend.calls
        finally:
            await ipc.close()

    asyncio.run(scenario())


def test_ipc_response_frame_limit_is_preserved(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        backend.extra = {"large": "x" * 2048}
        async with running(tmp_path, control_limits=ControlLimits(max_frame_bytes=1024)) as server:
            ipc = MissionControlServer(backend, tmp_path / "runs" / "control" / "mission.sock")
            await ipc.start()
            try:
                status, _, result = await request(server, "POST", "/api/control", control_body(backend, "snapshot"))
                assert status == 502 and result["error"]["code"] == "FRAME_TOO_LARGE"
            finally:
                await ipc.close()

    asyncio.run(scenario())


def test_uncertain_command_is_never_retried_or_cancelled_by_bridge(tmp_path: Path) -> None:
    async def scenario() -> None:
        backend = Backend()
        client_limits = ControlLimits(read_timeout_s=0.015, command_timeout_s=0.015)
        async with running(tmp_path, control_limits=client_limits) as server:
            ipc = MissionControlServer(backend, tmp_path / "runs" / "control" / "mission.sock")
            await ipc.start()
            try:
                command = {"command_id": "uncertain-1", "expected_revision": 0, "kind": "pause_dispatch", "args": {}}
                status, _, result = await request(
                    server, "POST", "/api/control", control_body(backend, "command", command)
                )
                assert status == 502 and result["error"]["code"] == "CONNECTION_LOST"
                assert result["error"]["details"] == {"command_id": "uncertain-1", "outcome": "unknown"}
                assert len(backend.calls) == 1 and not backend.finished.is_set()
                backend.finish.set()
                async with asyncio.timeout(1):
                    await backend.finished.wait()
                status, _, result = await request(
                    server,
                    "POST",
                    "/api/control",
                    control_body(backend, "command_status", {"command_id": "uncertain-1"}),
                )
                assert status == 200 and result["result"]["state"] == "succeeded"
                assert len(backend.calls) == 1
            finally:
                backend.finish.set()
                await ipc.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "changes",
    [
        {"max_file_bytes": True},
        {"max_file_bytes": 17 * 1048576},
        {"max_clients": 65},
        {"read_timeout_s": float("nan")},
        {"close_timeout_s": 61},
        {"max_layout_bytes": 9 * 1048576},
    ],
)
def test_limits_reject_unbounded_or_invalid_configuration(changes: dict[str, object]) -> None:
    with pytest.raises(ValueError):
        EditorLimits(**changes)
