"""Private direct-storage launch inputs, resolved before Core compilation."""
from __future__ import annotations

import asyncio
import fcntl
import hashlib
import os
import re
import stat
import tempfile
import threading
import time
from contextlib import suppress
from dataclasses import replace
from pathlib import Path
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

from .contract import LaunchMaterial
from .launch import LaunchSourceError
from .models import InputArtifact

_CHUNK = 1024 * 1024
_TIMEOUT = 5
_DEADLINE = 900


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        # Transfer credentials are scoped to the explicit destination only.
        return None


def _failure(code: str, message: str) -> LaunchSourceError:
    return LaunchSourceError("input_" + code, message)


def _check(cancel: threading.Event, deadline: float) -> None:
    if cancel.is_set():
        raise _failure("cancelled", "Input preparation was cancelled")
    if time.monotonic() >= deadline:
        raise _failure("timeout", "Input preparation exceeded its time limit")


def _private_directory(path: Path) -> None:
    path.mkdir(mode=0o700, exist_ok=True)
    info = path.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise _failure("cache_unavailable", "Input cache must be a private owned directory")


def _verified(path: Path, item: InputArtifact, cancel: threading.Event, deadline: float) -> bool:
    try:
        descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
        return False
    with os.fdopen(descriptor, "rb") as stream:
        info = os.fstat(stream.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                or info.st_mode & 0o077 or info.st_size != item.size):
            return False
        digest = hashlib.sha256()
        while True:
            _check(cancel, deadline)
            block = stream.read(_CHUNK)
            if not block:
                break
            digest.update(block)
        return digest.hexdigest() == item.sha256


def _download(cache: Path, item: InputArtifact, cancel: threading.Event, deadline: float) -> Path:
    target = cache / item.sha256
    lock_fd = os.open(cache / (item.sha256 + ".lock"), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    pending: Path | None = None
    try:
        while True:
            _check(cancel, deadline)
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                cancel.wait(0.05)
        if _verified(target, item, cancel, deadline):
            return target
        fd, name = tempfile.mkstemp(prefix=".pending-", dir=cache)
        pending = Path(name)
        with os.fdopen(fd, "wb") as output:
            headers = {**item.headers, "Accept-Encoding": "identity"}
            request = Request(item.url, headers=headers, method="GET")
            with build_opener(ProxyHandler({}), _NoRedirect()).open(request, timeout=_TIMEOUT) as response:
                if response.status != 200:
                    raise _failure("transfer_failed", "Input storage did not return a complete object")
                length = response.headers.get("Content-Length")
                if length is not None and (not length.isdecimal() or int(length) != item.size):
                    raise _failure("size_mismatch", "Input object size does not match its declared size")
                if response.headers.get("Content-Encoding", "identity").lower() != "identity":
                    raise _failure("transfer_failed", "Input storage returned an unsupported content encoding")
                size = 0
                digest = hashlib.sha256()
                while True:
                    _check(cancel, deadline)
                    # One buffered socket read per cancellation/deadline check;
                    # read(n) can wait indefinitely for a slowly trickling n bytes.
                    block = response.read1(min(_CHUNK, item.size - size + 1))
                    if not block:
                        break
                    size += len(block)
                    if size > item.size:
                        raise _failure("size_mismatch", "Input object exceeds its declared size")
                    digest.update(block)
                    output.write(block)
                if size != item.size:
                    raise _failure("size_mismatch", "Input object is shorter than its declared size")
                if digest.hexdigest() != item.sha256:
                    raise _failure("digest_mismatch", "Input object SHA-256 does not match")
                output.flush()
                os.fsync(output.fileno())
        _check(cancel, deadline)
        os.replace(pending, target)
        pending = None
        return target
    finally:
        if pending is not None:
            pending.unlink(missing_ok=True)
        os.close(lock_fd)


def _bind(material: LaunchMaterial, bindings: dict[str, InputArtifact], cancel: threading.Event) -> LaunchMaterial:
    from fastsim.config import dump_config, infer_config_format, load_config_text

    deadline = time.monotonic() + _DEADLINE
    try:
        text = material.config_text
        if text is None:
            text = material.config_path.read_text(encoding="utf-8")
        if not bindings and "input:" not in text:
            return material
        if material.lock_path is not None:
            raise _failure("locked_source", "Input binding requires an unlocked configuration")
        fmt = infer_config_format(material.config_path)
        data = load_config_text(text, config_format=fmt, source="<launch input configuration>").data
        references: list[tuple[dict, str]] = []

        def walk(value):
            if isinstance(value, dict):
                for key, child in value.items():
                    if isinstance(child, str) and child.startswith("input:"):
                        match = re.fullmatch(r"input://([A-Za-z][A-Za-z0-9_-]{0,63})", child)
                        if key != "uri" or match is None or match[1] not in bindings:
                            raise _failure("unresolved", "Configuration contains an unresolved input reference")
                        identifier = match[1]
                        item = bindings[identifier]
                        if (value.get("sha256", item.sha256) != item.sha256
                                or value.get("size", item.size) != item.size):
                            raise _failure("conflict", "Input reference metadata conflicts with its transfer binding")
                        references.append((value, identifier))
                    else:
                        walk(child)
            elif isinstance(value, list):
                for child in value:
                    if isinstance(child, str) and child.startswith("input:"):
                        raise _failure("unresolved", "Input references must be resource URI values")
                    walk(child)

        walk(data)
        used = {identifier for _, identifier in references}
        if used != bindings.keys():
            raise _failure("unused", "Launch contains unused input artifact bindings")
        sizes: dict[str, int] = {}
        for item in bindings.values():
            if item.sha256 in sizes and sizes[item.sha256] != item.size:
                raise _failure("conflict", "Input bindings contain conflicting content metadata")
            sizes[item.sha256] = item.size
        if not references:
            return material
        # The cache lives inside the already admitted project/staging trust root.
        cache = material.config_path.parent / ".fastsim-inputs"
        _private_directory(cache)
        paths = {key: _download(cache, item, cancel, deadline) for key, item in bindings.items()}
        for reference, identifier in references:
            reference["uri"] = str(paths[identifier].resolve())
        rewritten = dump_config(data, config_format=fmt)
        _check(cancel, deadline)
        if material.bound_config_path is not None:
            # Asset binding already owns this disposable execution copy.
            target = material.bound_config_path
        elif material.isolated_upload:
            target = material.config_path.with_name("inputs-" + material.config_path.name)
        else:
            # Preserve server-path snapshots and source-directory ownership.
            return replace(material, config_text=rewritten)
        fd, name = tempfile.mkstemp(prefix=".input-config-", dir=target.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                stream.write(rewritten)
                stream.flush()
                os.fsync(stream.fileno())
            _check(cancel, deadline)
            os.replace(name, target)
        finally:
            Path(name).unlink(missing_ok=True)
        return replace(material, config_path=target, config_text=rewritten, bound_config_path=target)
    except LaunchSourceError:
        raise
    except Exception:
        # urllib errors include signed URLs, and parser errors can contain source text.
        raise _failure("prepare_failed", "Input artifacts could not be prepared; check storage connectivity and metadata") from None


async def bind_launch_inputs(material: LaunchMaterial, bindings: dict[str, InputArtifact]) -> LaunchMaterial:
    """Join cancelled workers before the launch owner releases their source files."""
    cancel = threading.Event()
    worker = asyncio.create_task(asyncio.to_thread(_bind, material, bindings, cancel))
    try:
        return await asyncio.shield(worker)
    except asyncio.CancelledError:
        cancel.set()
        with suppress(Exception):
            await asyncio.shield(worker)
        raise
