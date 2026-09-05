"""Bounded loopback HTTP bridge for a future Mission Blueprint editor.

API requests use a Bearer token obtained from the startup URL fragment. The
bridge preserves authored text and only proxies the public Mission control IPC.
It implements no frontend and has no third-party HTTP dependency.
"""

from __future__ import annotations

import argparse
import asyncio
import fcntl
import hashlib
import hmac
import json
import math
import mimetypes
import os
import re
import secrets
import stat
import threading
from collections.abc import Callable, Iterator, Mapping, Sequence, Set
from contextlib import contextmanager, suppress
from dataclasses import dataclass
from http import HTTPStatus
from pathlib import Path
from typing import TypeVar, cast
from urllib.parse import parse_qs, unquote, urlsplit

from fastsim_plugin_mission.blueprint.cli import validate_text
from fastsim_plugin_mission.blueprint.control import (
    ControlIdentity,
    ControlLimits,
    MissionControlClient,
    MissionControlError,
)

_DIGEST = re.compile(r"[0-9a-f]{64}\Z")
_HEADER = re.compile(r"[!#$%&'*+.^_`|~0-9A-Za-z-]+\Z")
_METHODS = frozenset({"snapshot", "events", "value", "command", "command_status"})
_STATIC_TYPES = frozenset({".html", ".js", ".css", ".svg", ".png", ".jpg", ".jpeg", ".ico", ".woff", ".woff2"})
_T = TypeVar("_T")


async def _offload(function: Callable[..., _T], *args: object, **kwargs: object) -> _T:
    # Cancellation cannot stop an OS file operation already running in a thread.
    # Drain that operation before releasing root descriptors during shutdown.
    task = asyncio.create_task(asyncio.to_thread(function, *args, **kwargs))
    try:
        return await asyncio.shield(task)
    except asyncio.CancelledError:
        with suppress(Exception):
            await task
        raise


@dataclass(frozen=True, slots=True)
class EditorLimits:
    max_header_bytes: int = 16_384
    max_request_bytes: int = 12 * 1_048_576
    max_response_bytes: int = 12 * 1_048_576
    max_file_bytes: int = 8 * 1_048_576
    max_layout_bytes: int = 1_048_576
    max_clients: int = 16
    read_timeout_s: float = 5.0
    close_timeout_s: float = 15.0

    def __post_init__(self) -> None:
        for name in (
            "max_header_bytes",
            "max_request_bytes",
            "max_response_bytes",
            "max_file_bytes",
            "max_layout_bytes",
            "max_clients",
        ):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if (
            self.max_header_bytes > 65_536
            or max(self.max_request_bytes, self.max_response_bytes, self.max_file_bytes) > 16 * 1_048_576
        ):
            raise ValueError("editor byte limits exceed their fixed upper bounds")
        if self.max_layout_bytes > self.max_file_bytes or self.max_clients > 64:
            raise ValueError("editor layout or client limit exceeds its upper bound")
        for value in (self.read_timeout_s, self.close_timeout_s):
            if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 60:
                raise ValueError("editor timeouts must be finite positive seconds, at most 60")


class EditorError(Exception):
    def __init__(self, status: int, code: str, message: str, details: Mapping[str, object] | None = None) -> None:
        self.status = status
        self.code = code
        self.message = message
        self.details = dict(details or {})
        super().__init__(message)


def _json(raw: bytes) -> dict[str, object]:
    def pairs(values: list[tuple[str, object]]) -> dict[str, object]:
        result: dict[str, object] = {}
        for key, value in values:
            if key in result:
                raise ValueError("duplicate JSON key")
            result[key] = value
        return result

    def constant(value: str) -> object:
        raise ValueError(f"non-finite JSON value {value}")

    try:
        value = json.loads(raw.decode("utf-8"), object_pairs_hook=pairs, parse_constant=constant)
    except (UnicodeError, ValueError, RecursionError) as error:
        raise EditorError(400, "JSON_INVALID", "body must be strict UTF-8 JSON with unique keys") from error
    pending = [(value, 0)]
    count = 0
    while pending:
        item, depth = pending.pop()
        count += 1
        if depth > 32 or count > 100_000:
            raise EditorError(413, "JSON_BUDGET_EXCEEDED", "JSON exceeds its depth or value-count budget")
        if isinstance(item, dict):
            pending.extend((key, depth + 1) for key in item)
            pending.extend((child, depth + 1) for child in item.values())
        elif isinstance(item, list):
            pending.extend((child, depth + 1) for child in item)
        elif isinstance(item, str):
            try:
                item.encode("utf-8")
            except UnicodeEncodeError as error:
                raise EditorError(400, "JSON_INVALID", "JSON strings must be valid UTF-8") from error
        elif isinstance(item, float) and not math.isfinite(item):
            raise EditorError(400, "JSON_INVALID", "JSON numbers must be finite")
    if type(value) is not dict:
        raise EditorError(400, "JSON_INVALID", "JSON body must be an object")
    return cast(dict[str, object], value)


def _fields(value: Mapping[str, object], required: Set[str], optional: Set[str] = frozenset()) -> None:
    if set(value) - required - optional or required - set(value):
        raise EditorError(400, "FIELDS_INVALID", "request fields are missing or unknown")


def _text(value: object) -> str:
    if type(value) is not str:
        raise EditorError(400, "TEXT_REQUIRED", "expected a string")
    return value


class _Root:
    """Descriptor-relative operations prevent symlink traversal and moved-parent races."""

    def __init__(self, root: Path) -> None:
        self.path = root.resolve(strict=True)
        self.fd = os.open(self.path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        self._writes = threading.Lock()

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    @contextmanager
    def parent(self, path: str) -> Iterator[tuple[int, str]]:
        if not path or len(path.encode("utf-8")) > 4096 or "\\" in path or "\x00" in path:
            raise EditorError(403, "PATH_FORBIDDEN", "path must be a bounded relative path")
        parts = path.split("/")
        if any(part in {"", ".", ".."} for part in parts):
            raise EditorError(403, "PATH_FORBIDDEN", "absolute paths and traversal are forbidden")
        directory = os.dup(self.fd)
        try:
            for part in parts[:-1]:
                child = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=directory)
                os.close(directory)
                directory = child
            yield directory, parts[-1]
        except FileNotFoundError as error:
            raise EditorError(404, "FILE_NOT_FOUND", "requested path does not exist") from error
        except OSError as error:
            raise EditorError(403, "PATH_FORBIDDEN", "path cannot be accessed through the authorized root") from error
        finally:
            os.close(directory)

    @staticmethod
    def _read(fd: int, maximum: int) -> tuple[bytes, os.stat_result]:
        before = os.fstat(fd)
        if not stat.S_ISREG(before.st_mode) or before.st_nlink != 1:
            raise EditorError(403, "FILE_TYPE_FORBIDDEN", "only ordinary files with one directory entry are supported")
        if before.st_size > maximum:
            raise EditorError(413, "FILE_TOO_LARGE", "file exceeds its size limit")
        os.lseek(fd, 0, os.SEEK_SET)
        chunks = bytearray()
        while len(chunks) <= maximum:
            chunk = os.read(fd, min(65_536, maximum + 1 - len(chunks)))
            if not chunk:
                break
            chunks.extend(chunk)
        after = os.fstat(fd)
        if len(chunks) > maximum:
            raise EditorError(413, "FILE_TOO_LARGE", "file exceeds its size limit")
        if (before.st_mtime_ns, before.st_ctime_ns, before.st_size) != (
            after.st_mtime_ns,
            after.st_ctime_ns,
            after.st_size,
        ):
            raise EditorError(409, "DOCUMENT_CHANGED", "file changed during the read; reload it")
        return bytes(chunks), after

    def read(self, path: str, maximum: int) -> bytes:
        with self.parent(path) as (directory, name):
            fd = os.open(name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory)
            try:
                return self._read(fd, maximum)[0]
            finally:
                os.close(fd)

    def save(self, path: str, raw: bytes, maximum: int, expected: str | None, *, create: bool) -> str:
        if len(raw) > maximum:
            raise EditorError(413, "FILE_TOO_LARGE", "file exceeds its size limit")
        with self._writes, self.parent(path) as (directory, name):
            original: int | None = None
            temporary = f".{name}.mission-{secrets.token_hex(12)}"
            try:
                try:
                    original = os.open(name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory)
                except FileNotFoundError:
                    if not create:
                        raise EditorError(409, "DOCUMENT_CHANGED", "file was removed; reload before saving") from None
                if original is not None:
                    try:
                        fcntl.flock(original, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError as error:
                        raise EditorError(409, "DOCUMENT_BUSY", "another writer holds the document lock") from error
                    current, before = self._read(original, maximum)
                    if create or hashlib.sha256(current).hexdigest() != expected:
                        raise EditorError(
                            409, "DOCUMENT_CHANGED", "file changed outside this draft; reload before saving"
                        )
                fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600, dir_fd=directory)
                try:
                    if original is not None:
                        os.fchmod(fd, stat.S_IMODE(before.st_mode))
                    view = memoryview(raw)
                    while view:
                        written = os.write(fd, view)
                        if written == 0:
                            raise OSError("zero-length file write")
                        view = view[written:]
                    os.fsync(fd)
                finally:
                    os.close(fd)
                if original is None:
                    # Atomic create-if-absent; unlike replace, this cannot
                    # overwrite a file created since the initial check.
                    try:
                        os.link(temporary, name, src_dir_fd=directory, dst_dir_fd=directory, follow_symlinks=False)
                    except FileExistsError as error:
                        raise EditorError(409, "DOCUMENT_CHANGED", "file was created by another writer") from error
                else:
                    try:
                        actual = os.stat(name, dir_fd=directory, follow_symlinks=False)
                    except FileNotFoundError as error:
                        raise EditorError(409, "DOCUMENT_CHANGED", "file was removed during save") from error
                    latest, _ = self._read(original, maximum)
                    if (actual.st_dev, actual.st_ino, actual.st_mtime_ns, actual.st_ctime_ns, actual.st_size) != (
                        before.st_dev,
                        before.st_ino,
                        before.st_mtime_ns,
                        before.st_ctime_ns,
                        before.st_size,
                    ) or hashlib.sha256(latest).hexdigest() != expected:
                        raise EditorError(409, "DOCUMENT_CHANGED", "file changed during save; reload before saving")
                    os.replace(temporary, name, src_dir_fd=directory, dst_dir_fd=directory)
                os.fsync(directory)
            finally:
                if original is not None:
                    os.close(original)
                with suppress(FileNotFoundError):
                    os.unlink(temporary, dir_fd=directory)
        return hashlib.sha256(raw).hexdigest()

    @contextmanager
    def socket(self, path: str) -> Iterator[Path]:
        # Linux O_PATH pins the socket inode. Connecting through its descriptor
        # prevents a post-validation rename or symlink from redirecting IPC.
        if not hasattr(os, "O_PATH") or not Path("/proc/self/fd").is_dir():
            raise EditorError(
                501, "SOCKET_PLATFORM_UNSUPPORTED", "safe socket proxying requires Linux descriptor paths"
            )
        with self.parent(path) as (directory, name):
            descriptor = os.open(name, os.O_PATH | os.O_NOFOLLOW, dir_fd=directory)
            try:
                info = os.fstat(descriptor)
                if (
                    not stat.S_ISSOCK(info.st_mode)
                    or info.st_nlink != 1
                    or info.st_uid != os.getuid()
                    or stat.S_IMODE(info.st_mode) != 0o600
                ):
                    raise EditorError(403, "SOCKET_FORBIDDEN", "socket must be owned by this user with mode 0600")
                yield Path(f"/proc/self/fd/{descriptor}")
            finally:
                os.close(descriptor)


@dataclass(frozen=True, slots=True)
class _Request:
    method: str
    path: str
    query: str
    headers: Mapping[str, str]
    body: bytes


class EditorServer:
    """One local editing session; roots and the token remain process-owned."""

    def __init__(
        self,
        workspace: Path,
        runs: Path,
        *,
        assets: Path | None = None,
        port: int = 0,
        limits: EditorLimits | None = None,
        control_limits: ControlLimits | None = None,
    ) -> None:
        if type(port) is not int or not 0 <= port <= 65_535:
            raise ValueError("port must be between 0 and 65535")
        self.workspace = _Root(workspace)
        try:
            self.runs = _Root(runs)
            try:
                self.assets = None if assets is None else _Root(assets)
            except BaseException:
                self.runs.close()
                raise
        except BaseException:
            self.workspace.close()
            raise
        self.limits = limits or EditorLimits()
        self.control_limits = control_limits or ControlLimits()
        self.port = port
        self.token = secrets.token_urlsafe(32)
        self._server: asyncio.Server | None = None
        self._clients: dict[asyncio.Task[None], asyncio.StreamWriter] = {}
        self._closed = False

    @property
    def origin(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    @property
    def startup_url(self) -> str:
        return f"{self.origin}/#token={self.token}"

    async def start(self) -> str:
        if self._closed or self._server is not None:
            raise RuntimeError("editor server cannot be started twice")
        self._server = await asyncio.start_server(
            self._connect, "127.0.0.1", self.port, limit=self.limits.max_header_bytes
        )
        self.port = self._server.sockets[0].getsockname()[1]
        return self.startup_url

    def _connect(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        if self._closed or len(self._clients) >= self.limits.max_clients:
            writer.write(b"HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\nContent-Length: 0\r\n\r\n")
            writer.close()
            return
        task = asyncio.create_task(self._serve(reader, writer))
        self._clients[task] = writer
        task.add_done_callback(self._done)

    def _done(self, task: asyncio.Task[None]) -> None:
        self._clients.pop(task, None)
        if not task.cancelled():
            task.exception()

    async def _request(self, reader: asyncio.StreamReader) -> _Request:
        async with asyncio.timeout(self.limits.read_timeout_s):
            try:
                head = await reader.readuntil(b"\r\n\r\n")
            except asyncio.LimitOverrunError as error:
                raise EditorError(431, "HEADERS_TOO_LARGE", "HTTP header limit exceeded") from error
            if len(head) > self.limits.max_header_bytes:
                raise EditorError(431, "HEADERS_TOO_LARGE", "HTTP header limit exceeded")
            try:
                lines = head.decode("ascii").split("\r\n")
                method, target, version = lines[0].split(" ")
                if version not in {"HTTP/1.0", "HTTP/1.1"} or not target.startswith("/"):
                    raise ValueError("invalid request line")
                url = urlsplit(target)
                if url.scheme or url.netloc or url.fragment:
                    raise ValueError("invalid request target")
                headers: dict[str, str] = {}
                for line in lines[1:-2]:
                    name, value = line.split(":", 1)
                    if (
                        _HEADER.fullmatch(name) is None
                        or name.lower() in headers
                        or any((ord(char) < 32 and char != "\t") or ord(char) == 127 for char in value)
                    ):
                        raise ValueError("invalid or repeated header")
                    headers[name.lower()] = value.strip()
            except (UnicodeError, ValueError) as error:
                raise EditorError(400, "HTTP_INVALID", "request line or headers are invalid") from error
            if headers.get("host") != f"127.0.0.1:{self.port}":
                raise EditorError(403, "HOST_FORBIDDEN", "Host must match this loopback session")
            if "origin" in headers and headers["origin"] != self.origin:
                raise EditorError(403, "ORIGIN_FORBIDDEN", "cross-origin requests are forbidden")
            if "transfer-encoding" in headers:
                raise EditorError(400, "HTTP_INVALID", "transfer-encoded requests are not supported")
            if url.path.startswith("/api/") and not hmac.compare_digest(
                headers.get("authorization", ""), f"Bearer {self.token}"
            ):
                raise EditorError(401, "TOKEN_REQUIRED", "a valid session Bearer token is required")
            if method not in {"GET", "POST", "PUT"}:
                raise EditorError(405, "METHOD_FORBIDDEN", "HTTP method is not supported")
            raw_length = headers.get("content-length", "0")
            if not raw_length.isascii() or not raw_length.isdecimal() or len(raw_length) > 10:
                raise EditorError(400, "HTTP_INVALID", "Content-Length must be a bounded decimal integer")
            length = int(raw_length)
            if length > self.limits.max_request_bytes:
                raise EditorError(413, "REQUEST_TOO_LARGE", "request body exceeds its size limit")
            if method == "GET" and length:
                raise EditorError(400, "HTTP_INVALID", "GET requests cannot have a body")
            if method in {"POST", "PUT"} and headers.get("content-type", "").split(";", 1)[0] != "application/json":
                raise EditorError(415, "CONTENT_TYPE_INVALID", "request body must be application/json")
            body = await reader.readexactly(length)
            return _Request(method, url.path, url.query, headers, body)

    async def _serve(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            request = await self._request(reader)
            status, body, content_type, extra = await self._dispatch(request)
        except EditorError as error:
            status = error.status
            body = self._encode(
                {"ok": False, "error": {"code": error.code, "message": error.message, "details": error.details}}
            )
            content_type, extra = "application/json; charset=utf-8", {}
        except (TimeoutError, asyncio.IncompleteReadError):
            status, body, content_type, extra = (
                408,
                b'{"ok":false,"error":{"code":"REQUEST_TIMEOUT"}}',
                "application/json",
                {},
            )
        except asyncio.CancelledError:
            writer.close()
            raise
        except Exception:
            # A public boundary never returns implementation traces or request
            # contents. Expected failures above retain their typed diagnostics.
            status, body, content_type, extra = (
                500,
                b'{"ok":false,"error":{"code":"INTERNAL_ERROR"}}',
                "application/json",
                {},
            )
        try:
            if len(body) > self.limits.max_response_bytes:
                status, body, content_type, extra = (
                    413,
                    b'{"ok":false,"error":{"code":"RESPONSE_TOO_LARGE"}}',
                    "application/json",
                    {},
                )
            headers = {
                "Content-Type": content_type,
                "Content-Length": str(len(body)),
                "Connection": "close",
                "Cache-Control": "no-store",
                "X-Content-Type-Options": "nosniff",
                "Referrer-Policy": "no-referrer",
                "Content-Security-Policy": (
                    "default-src 'self'; script-src 'self'; style-src 'self'; "
                    "style-src-attr 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'"
                ),
                **extra,
            }
            head = (
                f"HTTP/1.1 {status} {HTTPStatus(status).phrase}\r\n"
                + "".join(f"{key}: {value}\r\n" for key, value in headers.items())
                + "\r\n"
            )
            writer.write(head.encode("ascii") + body)
            async with asyncio.timeout(self.limits.read_timeout_s):
                await writer.drain()
        except (OSError, TimeoutError):
            pass
        finally:
            writer.close()
            with suppress(OSError, TimeoutError):
                async with asyncio.timeout(self.limits.read_timeout_s):
                    await writer.wait_closed()

    @staticmethod
    def _encode(value: object) -> bytes:
        return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")

    @staticmethod
    def _document_path(query: str) -> str:
        try:
            values = parse_qs(query, keep_blank_values=True, strict_parsing=True, errors="strict", max_num_fields=4)
        except (ValueError, UnicodeError) as error:
            raise EditorError(400, "QUERY_INVALID", "query requires exactly one document path") from error
        if set(values) != {"path"} or len(values["path"]) != 1:
            raise EditorError(400, "QUERY_INVALID", "query requires exactly one document path")
        path = values["path"][0]
        if Path(path).suffix not in {".yaml", ".yml"}:
            raise EditorError(403, "DOCUMENT_TYPE_FORBIDDEN", "authoring paths must end in .yaml or .yml")
        return path

    async def _dispatch(self, request: _Request) -> tuple[int, bytes, str, dict[str, str]]:
        if request.path in {"/api/document", "/api/layout"} and request.method in {"GET", "PUT"}:
            path = self._document_path(request.query)
            layout = request.path == "/api/layout"
            actual = f"{path}.layout.json" if layout else path
            maximum = self.limits.max_layout_bytes if layout else self.limits.max_file_bytes
            if request.method == "GET":
                raw = await _offload(self.workspace.read, actual, maximum)
                try:
                    text = raw.decode("utf-8")
                except UnicodeDecodeError as error:
                    raise EditorError(400, "DOCUMENT_ENCODING_INVALID", "document must be UTF-8") from error
                digest = hashlib.sha256(raw).hexdigest()
            else:
                body = _json(request.body)
                _fields(body, {"text"}, {"expected_digest"})
                text = _text(body["text"])
                raw = text.encode("utf-8")
                if layout:
                    _json(raw)
                expected, create = self._precondition(request.headers, body)
                proposed = {
                    "ok": True,
                    "result": {"path": actual, "text": text, "etag": hashlib.sha256(raw).hexdigest()},
                }
                if len(self._encode(proposed)) > self.limits.max_response_bytes:
                    raise EditorError(413, "RESPONSE_TOO_LARGE", "save acknowledgement would exceed its size limit")
                digest = await _offload(self.workspace.save, actual, raw, maximum, expected, create=create)
            response = {"ok": True, "result": {"path": actual, "text": text, "etag": digest}}
            return 200, self._encode(response), "application/json; charset=utf-8", {"ETag": f'"{digest}"'}
        if request.path == "/api/validate" and request.method == "POST":
            if request.query:
                raise EditorError(400, "QUERY_INVALID", "validate does not accept query parameters")
            body = _json(request.body)
            _fields(body, {"text"}, {"evaluation_text"})
            text = _text(body["text"])
            evaluation = _text(body["evaluation_text"]) if "evaluation_text" in body else None
            result = await _offload(validate_text, text, evaluation_text=evaluation)
            return 200, self._encode({"ok": True, "result": result}), "application/json; charset=utf-8", {}
        if request.path == "/api/control" and request.method == "POST":
            if request.query:
                raise EditorError(400, "QUERY_INVALID", "control does not accept query parameters")
            result = await self._control(_json(request.body))
            return 200, self._encode({"ok": True, "result": result}), "application/json; charset=utf-8", {}
        if request.path.startswith("/api/"):
            raise EditorError(404, "ENDPOINT_NOT_FOUND", "endpoint or method is not supported")
        if request.method != "GET" or request.query:
            raise EditorError(404, "ENDPOINT_NOT_FOUND", "static resources support plain GET only")
        if self.assets is None:
            if request.path != "/":
                raise EditorError(404, "ASSET_NOT_FOUND", "no editor assets are configured")
            return (
                200,
                b"<!doctype html><meta charset=utf-8><title>Mission editor bridge</title>"
                b"<p>Mission editor bridge is running. Frontend assets are not configured.</p>",
                "text/html; charset=utf-8",
                {},
            )
        try:
            path = unquote(request.path.removeprefix("/"), errors="strict") or "index.html"
        except UnicodeError as error:
            raise EditorError(403, "PATH_FORBIDDEN", "invalid asset path encoding") from error
        if Path(path).suffix not in _STATIC_TYPES:
            raise EditorError(403, "ASSET_TYPE_FORBIDDEN", "asset type is not supported")
        raw = await _offload(self.assets.read, path, self.limits.max_file_bytes)
        return 200, raw, mimetypes.guess_type(path)[0] or "application/octet-stream", {}

    @staticmethod
    def _precondition(headers: Mapping[str, str], body: Mapping[str, object]) -> tuple[str | None, bool]:
        match = headers.get("if-match")
        expected = body.get("expected_digest")
        if match is not None:
            if len(match) != 66 or match[0] != '"' or match[-1] != '"' or _DIGEST.fullmatch(match[1:-1]) is None:
                raise EditorError(400, "ETAG_INVALID", "If-Match must contain one quoted SHA-256 digest")
            if expected is not None and expected != match[1:-1]:
                raise EditorError(400, "ETAG_INVALID", "header and body save preconditions disagree")
            expected = match[1:-1]
        if "if-none-match" in headers:
            if headers["if-none-match"] != "*" or expected is not None:
                raise EditorError(400, "ETAG_INVALID", "new files require only If-None-Match: *")
            return None, True
        if type(expected) is not str or _DIGEST.fullmatch(expected) is None:
            raise EditorError(
                428,
                "SAVE_PRECONDITION_REQUIRED",
                "save requires If-Match or expected_digest; create uses If-None-Match: *",
            )
        return expected, False

    async def _control(self, body: dict[str, object]) -> dict[str, object]:
        _fields(body, {"socket", "identity", "method", "params", "request_id"})
        identity_data = body["identity"]
        if type(identity_data) is not dict:
            raise EditorError(400, "IDENTITY_INVALID", "control identity must be an object")
        _fields(identity_data, {"run_id", "plugin_instance", "plan_digest", "blueprint_digest", "execution_id"})
        try:
            identity = ControlIdentity(**{key: _text(value) for key, value in identity_data.items()})
        except (TypeError, ValueError) as error:
            raise EditorError(400, "IDENTITY_INVALID", "control identity fields are invalid") from error
        method = _text(body["method"])
        if method not in _METHODS or type(body["params"]) is not dict:
            raise EditorError(400, "CONTROL_METHOD_INVALID", "control method or parameters are unsupported")
        try:
            with self.runs.socket(_text(body["socket"])) as path:
                return await MissionControlClient(path, identity, limits=self.control_limits).request(
                    method,
                    cast(dict[str, object], body["params"]),
                    request_id=_text(body["request_id"]),
                )
        except MissionControlError as error:
            conflicts = {"REVISION_CONFLICT", "REVISION_MISMATCH", "IDENTITY_MISMATCH", "SNAPSHOT_CHANGED"}
            status = 409 if error.code in conflicts else 502
            raise EditorError(status, error.code, error.message, error.details) from error

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._server is not None:
            self._server.close()
            await self._server.wait_closed()
        tasks = tuple(self._clients)
        if tasks:
            _, pending = await asyncio.wait(tasks, timeout=self.limits.close_timeout_s)
            for task in pending:
                writer = self._clients.get(task)
                if writer is not None:
                    writer.close()
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
        for root in (self.workspace, self.runs, self.assets):
            if root is not None:
                root.close()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run a local Mission Blueprint editor HTTP bridge.")
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True, help="authorized root of Mission run artifacts")
    parser.add_argument("--assets", type=Path, help="optional built frontend assets")
    parser.add_argument("--port", type=int, default=0)
    arguments = parser.parse_args(argv)

    async def serve() -> None:
        server = EditorServer(arguments.workspace, arguments.runs, assets=arguments.assets, port=arguments.port)
        try:
            # One local bootstrap URL is the only token output. There are no
            # access logs, token files, query-string credentials or cookies.
            print(await server.start(), flush=True)
            await asyncio.Event().wait()
        finally:
            await server.close()

    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ["EditorError", "EditorLimits", "EditorServer", "main"]
