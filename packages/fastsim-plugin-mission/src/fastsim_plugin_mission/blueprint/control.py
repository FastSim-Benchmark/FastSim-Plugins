"""Bounded, local Mission control transport, independent of FastSim internals.

Each connection carries one length-prefixed JSON request and response. The backend
owns admission, revisions, idempotency and execution; a lost connection or transport
timeout never cancels a submitted backend command. ``close`` reports commands that
have not drained so the runtime can finish its own lifecycle cleanup explicitly.
"""

from __future__ import annotations

import asyncio
import errno
import json
import math
import os
import re
import socket
import stat
import struct
from collections.abc import Mapping
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Protocol, cast

CONTROL_SCHEMA = "mission-control/1"
_DIGEST = re.compile(r"[0-9a-f]{64}\Z")
_IDENTIFIER = re.compile(r"[A-Za-z0-9_.:/-]{1,256}\Z")


class MissionControlError(Exception):
    """A bounded public transport or backend rejection."""

    def __init__(self, code: str, message: str, details: Mapping[str, object] | None = None) -> None:
        if not _IDENTIFIER.fullmatch(code) or not 1 <= len(message) <= 1024:
            raise ValueError("control errors require a bounded code and message")
        super().__init__(message)
        self.code = code
        self.message = message
        self.details = dict(details or {})


@dataclass(frozen=True, slots=True)
class ControlIdentity:
    run_id: str
    plugin_instance: str
    plan_digest: str
    blueprint_digest: str
    execution_id: str

    def __post_init__(self) -> None:
        for name in ("run_id", "plugin_instance", "execution_id"):
            value = getattr(self, name)
            if type(value) is not str or not _IDENTIFIER.fullmatch(value):
                raise ValueError(f"{name} must be a bounded identifier")
        for name in ("plan_digest", "blueprint_digest"):
            value = getattr(self, name)
            if type(value) is not str or not _DIGEST.fullmatch(value):
                raise ValueError(f"{name} must be a lowercase SHA-256 digest")

    def to_dict(self) -> dict[str, str]:
        return asdict(self)


@dataclass(frozen=True, slots=True)
class ControlLimits:
    max_frame_bytes: int = 262_144
    max_clients: int = 16
    max_pending_commands: int = 32
    read_timeout_s: float = 5.0
    command_timeout_s: float = 5.0
    close_timeout_s: float = 5.0
    max_json_depth: int = 32
    max_json_nodes: int = 10_000

    def __post_init__(self) -> None:
        for name in ("max_frame_bytes", "max_clients", "max_pending_commands", "max_json_depth", "max_json_nodes"):
            value = getattr(self, name)
            if type(value) is not int or value < 1:
                raise ValueError(f"{name} must be a positive integer")
        if self.max_frame_bytes < 1024 or self.max_frame_bytes > 16 * 1024 * 1024:
            raise ValueError("max_frame_bytes must be between 1024 and 16777216")
        if self.max_json_depth > 64:
            raise ValueError("max_json_depth cannot exceed 64")
        for name in ("read_timeout_s", "command_timeout_s", "close_timeout_s"):
            value = getattr(self, name)
            if type(value) not in {int, float} or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")


class ControlBackend(Protocol):
    """Single-owner runtime port; query results must be bounded JSON mappings.

    ``command`` owns revision checking and command-id deduplication. The transport
    never cancels this coroutine, including during close. The runtime must arrange
    bounded command completion when shutting down its scheduler.
    """

    @property
    def identity(self) -> ControlIdentity: ...

    def snapshot(self, *, offset: int = 0, limit: int = 100, expected_revision: int | None = None) -> dict[str, object]:
        """Return revision, total, nodes and has_more; reject a changed revision.

        The backend raises SNAPSHOT_CHANGED if expected_revision differs from its
        current revision. Clients must restart pagination instead of mixing pages.
        """
        ...

    def events(self, after: int, limit: int) -> dict[str, object]: ...

    def value(
        self,
        value_id: str,
        *,
        offset: int = 0,
        limit: int = 32_768,
        expected_revision: int | None = None,
        content_digest: str | None = None,
    ) -> dict[str, object]:
        """Return a base64 chunk of complete JSON bytes, pinned by content digest."""
        ...

    async def command(
        self, command_id: str, expected_revision: int, kind: str, args: dict[str, object]
    ) -> dict[str, object]: ...

    def command_status(self, command_id: str) -> dict[str, object]: ...


@dataclass(frozen=True, slots=True)
class _CommandOutcome:
    result: dict[str, object] | None = None
    error: MissionControlError | None = None


def _mapping(value: object, fields: set[str], label: str) -> dict[str, object]:
    if type(value) is not dict or set(value) != fields:
        raise MissionControlError("INVALID_REQUEST", f"{label} has missing or unknown fields")
    return cast(dict[str, object], value)


def _identifier(value: object, label: str) -> str:
    if type(value) is not str or not _IDENTIFIER.fullmatch(value):
        raise MissionControlError("INVALID_REQUEST", f"{label} must be a bounded identifier")
    return value


def _integer(value: object, label: str, *, maximum: int = 2**53 - 1) -> int:
    if type(value) is not int or not 0 <= value <= maximum:
        raise MissionControlError("INVALID_REQUEST", f"{label} must be a bounded non-negative integer")
    return value


def _check_json(value: object, limits: ControlLimits) -> None:
    pending: list[tuple[object, int]] = [(value, 0)]
    count = 0
    while pending:
        item, depth = pending.pop()
        count += 1
        if count > limits.max_json_nodes or depth > limits.max_json_depth:
            raise MissionControlError("JSON_LIMIT", "JSON structure exceeds the configured bound")
        if type(item) is dict:
            if any(type(key) is not str for key in item):
                raise MissionControlError("INVALID_JSON", "JSON object keys must be strings")
            pending.extend((child, depth + 1) for child in item.values())
        elif type(item) is list:
            pending.extend((child, depth + 1) for child in item)
        elif type(item) is float:
            if not math.isfinite(item):
                raise MissionControlError("INVALID_JSON", "JSON numbers must be finite")
        elif item is not None and type(item) not in {str, bool, int}:
            raise MissionControlError("INVALID_JSON", "The value is outside the portable JSON contract")


def _decode(raw: bytes, limits: ControlLimits) -> dict[str, object]:
    def unique_pairs(pairs: list[tuple[str, object]]) -> dict[str, object]:
        result: dict[str, object] = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("duplicate key")
            result[key] = value
        return result

    def reject_constant(value: str) -> None:
        raise ValueError(value)

    try:
        value: object = json.loads(raw.decode("utf-8"), object_pairs_hook=unique_pairs, parse_constant=reject_constant)
    except (UnicodeError, ValueError, RecursionError):
        raise MissionControlError("INVALID_JSON", "The frame is not strict UTF-8 JSON") from None
    _check_json(value, limits)
    if type(value) is not dict:
        raise MissionControlError("INVALID_JSON", "The frame must contain a JSON object")
    return cast(dict[str, object], value)


def _encode(value: dict[str, object], limits: ControlLimits) -> bytes:
    _check_json(value, limits)
    try:
        raw = json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
    except (ValueError, UnicodeError, RecursionError):
        raise MissionControlError("INVALID_JSON", "The response is outside the JSON contract") from None
    if len(raw) > limits.max_frame_bytes:
        raise MissionControlError("FRAME_TOO_LARGE", "The frame exceeds the configured byte limit")
    return struct.pack("!I", len(raw)) + raw


async def _read_frame(reader: asyncio.StreamReader, limits: ControlLimits) -> dict[str, object]:
    async with asyncio.timeout(limits.read_timeout_s):
        header = await reader.readexactly(4)
        length = struct.unpack("!I", header)[0]
        if length == 0 or length > limits.max_frame_bytes:
            raise MissionControlError("FRAME_TOO_LARGE", "The frame length is outside the configured byte limit")
        return _decode(await reader.readexactly(length), limits)


def _file_identity(path: Path) -> tuple[int, int]:
    value = path.lstat()
    return value.st_dev, value.st_ino


class MissionControlServer:
    """One opt-in Unix socket owned by a prepared Mission instance."""

    def __init__(self, backend: ControlBackend, socket_path: Path, *, limits: ControlLimits | None = None) -> None:
        self.backend = backend
        self.identity = backend.identity
        self.socket_path = Path(socket_path).absolute()
        self.limits = limits if limits is not None else ControlLimits()
        self._server: asyncio.AbstractServer | None = None
        self._socket_identity: tuple[int, int] | None = None
        self._directory_identity: tuple[int, int] | None = None
        self._clients: dict[asyncio.Task[None], asyncio.StreamWriter] = {}
        self._commands: set[asyncio.Task[_CommandOutcome]] = set()
        self._closing = False
        self._close_lock = asyncio.Lock()

    @property
    def running(self) -> bool:
        return self._server is not None and not self._closing

    async def start(self) -> None:
        if self._server is not None or self._closing:
            raise MissionControlError("INVALID_LIFECYCLE", "The control server cannot be started in its current state")
        directory = self.socket_path.parent
        listener: socket.socket | None = None
        try:
            try:
                directory.mkdir(mode=0o700)
                self._directory_identity = _file_identity(directory)
            except FileExistsError:
                pass
            attributes = directory.lstat()
            if (
                not stat.S_ISDIR(attributes.st_mode)
                or stat.S_IMODE(attributes.st_mode) != 0o700
                or attributes.st_uid != os.getuid()
            ):
                raise MissionControlError("UNSAFE_SOCKET_DIRECTORY", "The socket directory must be owned and mode 0700")
            if self.socket_path.exists() or self.socket_path.is_symlink():
                raise MissionControlError("SOCKET_PATH_EXISTS", "The socket path already exists")
            # asyncio's path binding can unlink a pre-existing Unix socket. Bind
            # ourselves so even a path created after the check is never removed.
            listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            listener.setblocking(False)
            listener.bind(str(self.socket_path))
            self._socket_identity = _file_identity(self.socket_path)
            self.socket_path.chmod(0o600)
            listener.listen(self.limits.max_clients)
            self._server = await asyncio.start_unix_server(
                self._accept, sock=listener, limit=self.limits.max_frame_bytes
            )
        except (OSError, MissionControlError, asyncio.CancelledError) as error:
            if listener is not None:
                listener.close()
            self._remove_owned_paths()
            if isinstance(error, (MissionControlError, asyncio.CancelledError)):
                raise
            raise MissionControlError(
                "SOCKET_START_FAILED", "The Mission control socket could not be started"
            ) from None

    def _accept(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        if self._closing or len(self._clients) >= self.limits.max_clients:
            # No task is allocated for rejected connections, keeping a connection
            # flood from turning the task limit into another unbounded queue.
            writer.close()
            return
        task = asyncio.create_task(self._serve(reader, writer), name="mission-control-request")
        self._clients[task] = writer
        task.add_done_callback(self._client_done)

    def _client_done(self, task: asyncio.Task[None]) -> None:
        self._clients.pop(task, None)
        if not task.cancelled():
            task.exception()

    def _command_done(self, task: asyncio.Task[_CommandOutcome]) -> None:
        self._commands.discard(task)
        if not task.cancelled():
            task.exception()

    async def _serve(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        request_id: str | None = None
        try:
            request = await _read_frame(reader, self.limits)
            request_id = _identifier(request.get("request_id"), "request_id")
            result = await self._dispatch(request)
            if type(result) is not dict:
                raise MissionControlError("BACKEND_ERROR", "The Mission query returned an invalid result")
            response = self._envelope(request_id, result=result)
            try:
                encoded = _encode(response, self.limits)
            except MissionControlError as error:
                encoded = _encode(self._envelope(request_id, error=error), self.limits)
            writer.write(encoded)
            async with asyncio.timeout(self.limits.read_timeout_s):
                await writer.drain()
        except MissionControlError as error:
            await self._send_error(writer, request_id, error)
        except TimeoutError:
            await self._send_error(writer, request_id, MissionControlError("REQUEST_TIMEOUT", "The request timed out"))
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        except Exception:
            await self._send_error(
                writer, request_id, MissionControlError("BACKEND_ERROR", "The Mission request failed")
            )
        finally:
            writer.close()
            try:
                async with asyncio.timeout(self.limits.read_timeout_s):
                    await writer.wait_closed()
            except (TimeoutError, ConnectionError, OSError):
                pass

    def _envelope(
        self,
        request_id: str | None,
        *,
        result: dict[str, object] | None = None,
        error: MissionControlError | None = None,
    ) -> dict[str, object]:
        value: dict[str, object] = {
            "schema": CONTROL_SCHEMA,
            "request_id": request_id,
            "identity": self.identity.to_dict(),
        }
        if error is None:
            value["result"] = result
        else:
            value["error"] = {"code": error.code, "message": error.message, "details": error.details}
        return value

    async def _send_error(
        self, writer: asyncio.StreamWriter, request_id: str | None, error: MissionControlError
    ) -> None:
        try:
            try:
                encoded = _encode(self._envelope(request_id, error=error), self.limits)
            except MissionControlError:
                encoded = _encode(
                    self._envelope(
                        request_id, error=MissionControlError("BACKEND_ERROR", "The Mission request failed")
                    ),
                    self.limits,
                )
            writer.write(encoded)
            async with asyncio.timeout(self.limits.read_timeout_s):
                await writer.drain()
        except (TimeoutError, ConnectionError, OSError, MissionControlError):
            pass

    async def _dispatch(self, value: dict[str, object]) -> dict[str, object]:
        request = _mapping(value, {"schema", "request_id", "identity", "method", "params"}, "request")
        if request["schema"] != CONTROL_SCHEMA:
            raise MissionControlError("UNSUPPORTED_SCHEMA", "The Mission control schema is unsupported")
        if request["identity"] != self.identity.to_dict() or self.backend.identity != self.identity:
            raise MissionControlError("IDENTITY_MISMATCH", "The request belongs to a different Mission execution")
        if self._closing:
            raise MissionControlError("SERVER_CLOSING", "The Mission control server is closing")
        method = request["method"]
        if method == "snapshot":
            raw_params = request["params"]
            if type(raw_params) is not dict or set(raw_params) - {"offset", "limit", "expected_revision"}:
                raise MissionControlError("INVALID_REQUEST", "snapshot params contain unknown fields")
            params = cast(dict[str, object], raw_params)
            offset = _integer(params.get("offset", 0), "offset")
            limit = _integer(params.get("limit", 100), "limit", maximum=200)
            if limit == 0:
                raise MissionControlError("INVALID_REQUEST", "limit must be between 1 and 200")
            revision = params.get("expected_revision")
            expected = None if revision is None else _integer(revision, "expected_revision")
            return self.backend.snapshot(offset=offset, limit=limit, expected_revision=expected)
        if method == "events":
            params = _mapping(request["params"], {"after", "limit"}, "params")
            after = _integer(params["after"], "after")
            limit = _integer(params["limit"], "limit", maximum=200)
            if limit == 0:
                raise MissionControlError("INVALID_REQUEST", "limit must be between 1 and 200")
            return self.backend.events(after, limit)
        if method == "command_status":
            params = _mapping(request["params"], {"command_id"}, "params")
            return self.backend.command_status(_identifier(params["command_id"], "command_id"))
        if method == "value":
            raw_params = request["params"]
            if (
                type(raw_params) is not dict
                or "value_id" not in raw_params
                or set(raw_params) - {"value_id", "offset", "limit", "expected_revision", "content_digest"}
            ):
                raise MissionControlError("INVALID_REQUEST", "value params have missing or unknown fields")
            params = cast(dict[str, object], raw_params)
            value_id = _identifier(params["value_id"], "value_id")
            offset = _integer(params.get("offset", 0), "offset")
            limit = _integer(params.get("limit", 32_768), "limit", maximum=32_768)
            if limit == 0:
                raise MissionControlError("INVALID_REQUEST", "value limit must be from 1 to 32768")
            revision = params.get("expected_revision")
            expected = None if revision is None else _integer(revision, "expected_revision")
            digest = params.get("content_digest")
            if digest is not None and (type(digest) is not str or not _DIGEST.fullmatch(digest)):
                raise MissionControlError("INVALID_REQUEST", "content_digest must be a lowercase SHA-256 digest")
            return self.backend.value(
                value_id, offset=offset, limit=limit, expected_revision=expected, content_digest=digest
            )
        if method != "command":
            raise MissionControlError("UNKNOWN_METHOD", "The Mission control method is unsupported")
        params = _mapping(request["params"], {"command_id", "expected_revision", "kind", "args"}, "params")
        command_id = _identifier(params["command_id"], "command_id")
        expected_revision = _integer(params["expected_revision"], "expected_revision")
        kind = _identifier(params["kind"], "kind")
        if type(params["args"]) is not dict:
            raise MissionControlError("INVALID_REQUEST", "command args must be a JSON object")
        if len(self._commands) >= self.limits.max_pending_commands:
            raise MissionControlError("COMMAND_LIMIT", "The pending command limit has been reached")
        task = asyncio.create_task(
            self._invoke_command(command_id, expected_revision, kind, cast(dict[str, object], params["args"])),
            name=f"mission-control-command:{command_id}",
        )
        self._commands.add(task)
        task.add_done_callback(self._command_done)
        try:
            async with asyncio.timeout(self.limits.command_timeout_s):
                outcome = await asyncio.shield(task)
        except TimeoutError:
            raise MissionControlError(
                "COMMAND_PENDING",
                "The command outcome is pending; query command_status using the same command_id",
                {"command_id": command_id, "outcome": "pending"},
            ) from None
        if outcome.error is not None:
            raise outcome.error
        assert outcome.result is not None
        return outcome.result

    async def _invoke_command(
        self, command_id: str, expected_revision: int, kind: str, args: dict[str, object]
    ) -> _CommandOutcome:
        try:
            result = await self.backend.command(command_id, expected_revision, kind, args)
            if type(result) is not dict:
                raise MissionControlError("BACKEND_ERROR", "The Mission command returned an invalid result")
            _check_json(result, self.limits)
            return _CommandOutcome(result=result)
        except MissionControlError as error:
            return _CommandOutcome(error=error)
        except Exception:
            return _CommandOutcome(error=MissionControlError("BACKEND_ERROR", "The Mission command failed"))

    async def close(self) -> None:
        async with self._close_lock:
            self._closing = True
            if self._server is not None:
                self._server.close()
                await self._server.wait_closed()
                self._server = None
            for writer in tuple(self._clients.values()):
                writer.close()
            clients = tuple(self._clients)
            for task in clients:
                task.cancel()
            if clients:
                await asyncio.gather(*clients, return_exceptions=True)
            self._remove_owned_paths()
            commands = tuple(self._commands)
            if commands:
                _, pending = await asyncio.wait(commands, timeout=self.limits.close_timeout_s)
                if pending:
                    raise MissionControlError(
                        "COMMANDS_NOT_DRAINED",
                        "Mission command tasks remain active; the runtime must finish their lifecycle cleanup",
                        {"pending_commands": len(pending)},
                    )

    def _remove_owned_paths(self) -> None:
        for path, expected, directory in (
            (self.socket_path, self._socket_identity, False),
            (self.socket_path.parent, self._directory_identity, True),
        ):
            if expected is None:
                continue
            try:
                if _file_identity(path) == expected:
                    if directory:
                        path.rmdir()
                    else:
                        path.unlink()
            except FileNotFoundError:
                pass
            except OSError as error:
                # A replaced path or a directory containing someone else's files
                # is left untouched. No recursive or unconditional cleanup occurs.
                if directory and error.errno in {errno.ENOTEMPTY, errno.EEXIST}:
                    continue
                raise MissionControlError(
                    "SOCKET_CLEANUP_FAILED", "An owned Mission control path could not be removed"
                ) from None


class MissionControlClient:
    """One-request connections for the Server adapter or other local clients."""

    def __init__(self, socket_path: Path, identity: ControlIdentity, *, limits: ControlLimits | None = None) -> None:
        self.socket_path = Path(socket_path)
        self.identity = identity
        self.limits = limits if limits is not None else ControlLimits()

    async def request(self, method: str, params: dict[str, object], *, request_id: str) -> dict[str, object]:
        _identifier(request_id, "request_id")
        payload: dict[str, object] = {
            "schema": CONTROL_SCHEMA,
            "request_id": request_id,
            "identity": self.identity.to_dict(),
            "method": method,
            "params": params,
        }
        encoded = _encode(payload, self.limits)
        writer: asyncio.StreamWriter | None = None
        try:
            async with asyncio.timeout(self.limits.read_timeout_s + self.limits.command_timeout_s):
                reader, writer = await asyncio.open_unix_connection(
                    str(self.socket_path), limit=self.limits.max_frame_bytes
                )
                writer.write(encoded)
                await writer.drain()
                # The server may wait for a command beyond a query read timeout.
                response = await _read_frame(
                    reader,
                    replace(self.limits, read_timeout_s=self.limits.read_timeout_s + self.limits.command_timeout_s),
                )
            if (
                response.get("schema") != CONTROL_SCHEMA
                or response.get("request_id") != request_id
                or response.get("identity") != self.identity.to_dict()
            ):
                raise MissionControlError("INVALID_RESPONSE", "The response identity or request ID does not match")
            if "error" in response:
                error_value = response["error"]
                if (
                    set(response) != {"schema", "request_id", "identity", "error"}
                    or type(error_value) is not dict
                    or set(error_value) != {"code", "message", "details"}
                ):
                    raise MissionControlError("INVALID_RESPONSE", "The response error is malformed")
                error = cast(dict[str, object], error_value)
                if (
                    type(error["code"]) is not str
                    or not _IDENTIFIER.fullmatch(error["code"])
                    or type(error["message"]) is not str
                    or not 1 <= len(error["message"]) <= 1024
                    or type(error["details"]) is not dict
                ):
                    raise MissionControlError("INVALID_RESPONSE", "The response error is malformed")
                raise MissionControlError(error["code"], error["message"], cast(dict[str, object], error["details"]))
            if set(response) != {"schema", "request_id", "identity", "result"} or type(response["result"]) is not dict:
                raise MissionControlError("INVALID_RESPONSE", "The response result is malformed")
            return cast(dict[str, object], response["result"])
        except (TimeoutError, OSError, asyncio.IncompleteReadError):
            details = {"command_id": params.get("command_id"), "outcome": "unknown"} if method == "command" else {}
            raise MissionControlError(
                "CONNECTION_LOST",
                "No definitive response was received; the submitted command was not cancelled",
                details,
            ) from None
        finally:
            if writer is not None:
                writer.close()
                try:
                    async with asyncio.timeout(self.limits.read_timeout_s):
                        await writer.wait_closed()
                except (TimeoutError, ConnectionError, OSError):
                    pass
