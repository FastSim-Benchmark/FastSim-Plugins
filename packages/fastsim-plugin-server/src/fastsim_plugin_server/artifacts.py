"""On-demand, generation-fenced access to committed Run artifacts."""

from __future__ import annotations

import os
import re
import stat
import threading
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path

from .contract import ServerSettings

_SEGMENT = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}\Z", flags=re.ASCII)
_SCAN_ENTRY_CAP = 100_000
_SCAN_DIRECTORY_CAP = 10_000
_TEXT_PREVIEW_LIMIT_BYTES = 1024 * 1024
_ARTIFACT_TYPES: dict[str, tuple[str, str, bool]] = {
    ".fsr": ("recording", "application/vnd.fastsim.fsr", False),
    ".mp4": ("video", "video/mp4", True),
    ".webm": ("video", "video/webm", True),
    ".json": ("data", "application/json", True),
    ".jsonl": ("data", "application/x-ndjson", True),
    ".csv": ("table", "text/csv; charset=utf-8", True),
    ".png": ("image", "image/png", True),
    ".jpg": ("image", "image/jpeg", True),
    ".jpeg": ("image", "image/jpeg", True),
    ".txt": ("text", "text/plain; charset=utf-8", True),
    ".log": ("log", "text/plain; charset=utf-8", True),
    ".md": ("report", "text/markdown; charset=utf-8", True),
}


class ArtifactStoreError(RuntimeError):
    """Stable, non-sensitive failure raised by the artifact store."""

    __slots__ = ("code", "message", "status_code")

    def __init__(self, status_code: int, code: str, message: str) -> None:
        self.status_code = status_code
        self.code = code
        self.message = message
        super().__init__(message)


@dataclass(frozen=True, slots=True)
class ArtifactDescriptor:
    name: str
    type: str
    media_type: str
    preview_supported: bool
    size_bytes: int
    modified_ns: int

    def portable(self, *, preview_limit: int) -> dict[str, object]:
        effective_preview_limit = (
            min(preview_limit, _TEXT_PREVIEW_LIMIT_BYTES)
            if self.type in {"data", "table", "text", "log", "report"}
            else preview_limit
        )
        return {
            "name": self.name,
            "type": self.type,
            "media_type": self.media_type,
            "size_bytes": self.size_bytes,
            "status": "committed",
            "preview_supported": self.preview_supported and self.size_bytes <= effective_preview_limit,
        }


@dataclass(frozen=True, slots=True)
class OpenArtifact:
    descriptor: ArtifactDescriptor
    descriptor_fd: int

    def close(self) -> None:
        os.close(self.descriptor_fd)


class ArtifactStore:
    """Own one private directory per replaceable Run-slot generation.

    No watcher, background scanner, or simulation callback is installed.  Directory
    traversal happens only for an explicit list request; downloads open one validated
    path beneath the pinned current-generation descriptor.
    """

    __slots__ = ("_generation", "_generation_fd", "_generation_path", "_lock", "_root_fd", "_settings")

    def __init__(self, settings: ServerSettings, *, initial_generation: int | None = None) -> None:
        self._settings = settings
        self._lock = threading.Lock()
        self._root_fd: int | None = None
        self._generation_fd: int | None = None
        self._generation_path: Path | None = None
        self._generation: int | None = None
        root = settings.run_output_root
        if root is None:
            return
        flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_DIRECTORY", 0)
        flags |= getattr(os, "O_NOFOLLOW", 0)
        descriptor = os.open(root, flags)
        try:
            metadata = os.fstat(descriptor)
            if not stat.S_ISDIR(metadata.st_mode):
                raise ArtifactStoreError(500, "artifact_root_unsafe", "the Run artifact root is not a directory")
            os.set_inheritable(descriptor, False)
        except BaseException:
            os.close(descriptor)
            raise
        self._root_fd = descriptor
        if initial_generation is not None:
            self.begin_generation(initial_generation)

    @property
    def enabled(self) -> bool:
        with self._lock:
            return self._root_fd is not None

    @property
    def generation(self) -> int | None:
        with self._lock:
            return self._generation

    @property
    def generation_path(self) -> Path | None:
        with self._lock:
            return self._generation_path

    def close(self) -> None:
        with self._lock:
            generation_fd, root_fd = self._generation_fd, self._root_fd
            self._generation_fd = None
            self._root_fd = None
            self._generation_path = None
            self._generation = None
        if generation_fd is not None:
            os.close(generation_fd)
        if root_fd is not None:
            os.close(root_fd)

    def begin_generation(self, generation: int) -> Path | None:
        if type(generation) is not int or generation <= 0:
            raise TypeError("artifact generation must be a positive exact integer")
        with self._lock:
            root_fd = self._root_fd
            root = self._settings.run_output_root
            if root_fd is None or root is None:
                return None
            session_name = f".fastsim-server-{self._settings.run_output_session}"
            session_fd = _create_or_open_directory(root_fd, session_name)
            try:
                generation_name = f"generation-{generation}"
                generation_fd = _create_or_open_directory(session_fd, generation_name)
            finally:
                os.close(session_fd)
            previous = self._generation_fd
            self._generation_fd = generation_fd
            self._generation = generation
            generation_path = root / session_name / generation_name
            self._generation_path = generation_path
        if previous is not None:
            os.close(previous)
        return generation_path

    def list_artifacts(self, generation: int) -> dict[str, object]:
        generation_fd = self._pin_generation(generation)
        visible = self._scan_all(generation_fd)
        visible.sort(key=lambda item: item.name.encode("utf-8"))
        limit = self._settings.max_run_artifacts
        page = visible[:limit]
        return {
            "schema": "fastsim-run-artifacts/1",
            "slot_generation": generation,
            "artifacts": [item.portable(preview_limit=self._settings.max_run_artifact_preview_bytes) for item in page],
            "count": len(page),
            "truncated": len(visible) > len(page),
            "limit": limit,
        }

    def open(self, generation: int, name: str) -> OpenArtifact:
        parts = _artifact_parts(name)
        directory_fd = self._pin_generation(generation)
        try:
            for segment in parts[:-1]:
                next_fd = _open_directory(directory_fd, segment)
                os.close(directory_fd)
                directory_fd = next_fd
            leaf = parts[-1]
            flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
            flags |= getattr(os, "O_NONBLOCK", 0)
            try:
                descriptor = os.open(leaf, flags, dir_fd=directory_fd)
            except FileNotFoundError:
                raise ArtifactStoreError(
                    404,
                    "artifact_not_found",
                    "the requested Run artifact does not exist",
                ) from None
            except OSError:
                raise ArtifactStoreError(422, "artifact_unsafe", "the requested Run artifact is unsafe") from None
        finally:
            os.close(directory_fd)
        try:
            artifact = _descriptor("/".join(parts), os.fstat(descriptor))
            if artifact is None:
                raise ArtifactStoreError(422, "artifact_unsafe", "the requested Run artifact is unsafe")
            if artifact.size_bytes > self._settings.max_run_artifact_bytes:
                raise ArtifactStoreError(413, "artifact_too_large", "the requested Run artifact exceeds the byte limit")
            return OpenArtifact(artifact, descriptor)
        except BaseException:
            os.close(descriptor)
            raise

    def _pin_generation(self, generation: int) -> int:
        with self._lock:
            if self._root_fd is None:
                raise ArtifactStoreError(501, "run_artifacts_unavailable", "Run artifact access is not configured")
            if self._generation_fd is None:
                raise ArtifactStoreError(409, "run_artifacts_not_started", "no Run artifact generation has started")
            if type(generation) is not int or generation <= 0:
                raise ArtifactStoreError(422, "artifact_generation_invalid", "a positive slot generation is required")
            if generation != self._generation:
                raise ArtifactStoreError(
                    409,
                    "stale_slot_generation",
                    "the request targets a stale Run-slot generation",
                )
            descriptor = os.dup(self._generation_fd)
            os.set_inheritable(descriptor, False)
            return descriptor

    def _scan_all(self, generation_fd: int) -> list[ArtifactDescriptor]:
        pending: list[tuple[str, ...]] = [()]
        results: list[ArtifactDescriptor] = []
        visited_entries = 0
        visited_directories = 1
        try:
            while pending:
                parts = pending.pop()
                try:
                    directory_fd = _open_relative_directory(generation_fd, parts)
                except ArtifactStoreError:
                    continue
                try:
                    try:
                        entries = os.scandir(directory_fd)
                    except OSError:
                        raise ArtifactStoreError(500, "artifact_scan_failed", "Run artifacts cannot be read") from None
                    with entries:
                        for entry in entries:
                            name = entry.name
                            visited_entries += 1
                            if visited_entries > _SCAN_ENTRY_CAP:
                                raise ArtifactStoreError(
                                    413,
                                    "artifact_scan_limit",
                                    "Run artifacts exceed the scan limit",
                                )
                            if _SEGMENT.fullmatch(name) is None:
                                continue
                            relative_parts = (*parts, name)
                            relative = "/".join(relative_parts)
                            if len(relative.encode("utf-8")) > 4096:
                                continue
                            try:
                                metadata = entry.stat(follow_symlinks=False)
                            except OSError:
                                continue
                            if stat.S_ISDIR(metadata.st_mode):
                                visited_directories += 1
                                if visited_directories > _SCAN_DIRECTORY_CAP:
                                    raise ArtifactStoreError(
                                        413,
                                        "artifact_scan_limit",
                                        "Run artifacts exceed the directory scan limit",
                                    )
                                pending.append(relative_parts)
                                continue
                            artifact = _descriptor(relative, metadata)
                            if artifact is not None:
                                results.append(artifact)
                finally:
                    os.close(directory_fd)
            return results
        finally:
            os.close(generation_fd)


def prepare_generation_directory(settings: ServerSettings, generation: int) -> Path | None:
    """Create one generation directory before constructing an initial lazy app."""

    store = ArtifactStore(settings)
    try:
        return store.begin_generation(generation)
    finally:
        store.close()


def _create_or_open_directory(parent_fd: int, name: str) -> int:
    with suppress(FileExistsError):
        os.mkdir(name, mode=0o700, dir_fd=parent_fd)
    return _open_directory(parent_fd, name)


def _open_directory(parent_fd: int, name: str) -> int:
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_DIRECTORY", 0)
    flags |= getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(name, flags, dir_fd=parent_fd)
    except OSError:
        raise ArtifactStoreError(422, "artifact_unsafe", "the requested Run artifact is unsafe") from None
    try:
        metadata = os.fstat(descriptor)
        if not stat.S_ISDIR(metadata.st_mode):
            raise ArtifactStoreError(422, "artifact_unsafe", "the requested Run artifact is unsafe")
        os.set_inheritable(descriptor, False)
        return descriptor
    except BaseException:
        os.close(descriptor)
        raise


def _open_relative_directory(root_fd: int, parts: tuple[str, ...]) -> int:
    descriptor = os.dup(root_fd)
    os.set_inheritable(descriptor, False)
    try:
        for segment in parts:
            next_descriptor = _open_directory(descriptor, segment)
            os.close(descriptor)
            descriptor = next_descriptor
        return descriptor
    except BaseException:
        os.close(descriptor)
        raise


def _artifact_parts(value: str) -> tuple[str, ...]:
    if type(value) is not str or not value or len(value.encode("utf-8", errors="ignore")) > 4096:
        raise ArtifactStoreError(422, "artifact_path_invalid", "the Run artifact path is invalid")
    if value.startswith("/") or "\\" in value or "\0" in value:
        raise ArtifactStoreError(422, "artifact_path_invalid", "the Run artifact path is invalid")
    parts = tuple(value.split("/"))
    if not parts or any(_SEGMENT.fullmatch(part) is None for part in parts):
        raise ArtifactStoreError(422, "artifact_path_invalid", "the Run artifact path is invalid")
    if Path(parts[-1]).suffix.lower() not in _ARTIFACT_TYPES:
        raise ArtifactStoreError(422, "artifact_type_unsupported", "the Run artifact type is unsupported")
    return parts


def _descriptor(name: str, metadata: os.stat_result) -> ArtifactDescriptor | None:
    artifact_type = _ARTIFACT_TYPES.get(Path(name).suffix.lower())
    if artifact_type is None or not stat.S_ISREG(metadata.st_mode) or metadata.st_size <= 0:
        return None
    kind, media_type, preview = artifact_type
    return ArtifactDescriptor(
        name=name,
        type=kind,
        media_type=media_type,
        preview_supported=preview,
        size_bytes=metadata.st_size,
        modified_ns=metadata.st_mtime_ns,
    )


__all__ = (
    "ArtifactDescriptor",
    "ArtifactStore",
    "ArtifactStoreError",
    "OpenArtifact",
    "prepare_generation_directory",
)
