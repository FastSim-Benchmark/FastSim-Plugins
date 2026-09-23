"""Secure configuration-source admission for persistent Run launch."""

from __future__ import annotations

import hashlib
import os
import re
import shutil
import stat
import tempfile
from contextlib import suppress
from dataclasses import dataclass
from errno import ELOOP, ENOTDIR
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit

from .contract import LaunchMaterial, ServerSettings
from .models import MAX_UPLOAD_CONTENT_BYTES, ServerPathLaunchSource, UploadLaunchSource

_CONFIG_SUFFIXES = (".yaml", ".yml", ".json", ".toml")
_MAX_SERVER_CONFIG_BYTES = 16 * 1024 * 1024


class LaunchSourceError(RuntimeError):
    """A safe, stable failure produced before simulator construction."""

    def __init__(self, code: str, message: str, *, status_code: int = 422) -> None:
        self.code = code
        self.message = message
        self.status_code = status_code
        self.operation_error_code = code
        self.operation_error_result = {
            "message": message,
            "details": {"phase": "source", "cause_type": "LaunchSourceError", "failure_count": 1},
        }
        super().__init__(message)


@dataclass(frozen=True, slots=True)
class PreparedLaunchSource:
    material: LaunchMaterial
    source_kind: str


class LaunchSourceStore:
    """Own private upload staging and resolve allowlisted host paths."""

    def __init__(self, settings: ServerSettings) -> None:
        self._roots = {root.alias: root.path for root in settings.launch_roots}
        # The launch request is JSON. Reserve a bounded envelope and use the
        # six-byte worst-case JSON escape expansion so every advertised UTF-8
        # payload can pass the gateway rather than failing on representation.
        envelope_budget = max(0, settings.max_body_bytes - 4096)
        self._max_upload_bytes = min(MAX_UPLOAD_CONTENT_BYTES, envelope_budget // 6)
        self._owned_workspace = settings.upload_workspace is None
        if settings.upload_workspace is None:
            self._workspace: Path | None = None
        else:
            self._workspace = settings.upload_workspace
        self._staging: set[Path] = set()
        self._source_dir_fds: set[int] = set()

    @property
    def root_aliases(self) -> tuple[str, ...]:
        return tuple(sorted(self._roots, key=str.encode))

    @property
    def max_upload_bytes(self) -> int:
        return self._max_upload_bytes

    def prepare(self, source: ServerPathLaunchSource | UploadLaunchSource) -> PreparedLaunchSource:
        if type(source) is ServerPathLaunchSource:
            return self._prepare_server_path(source)
        if type(source) is UploadLaunchSource:
            return self._prepare_upload(source)
        raise LaunchSourceError("launch_source_invalid", "the launch source kind is invalid")

    def inspect(self, source: ServerPathLaunchSource | UploadLaunchSource) -> dict[str, object]:
        """Use the same source boundary as launch, without component resolution."""
        from fastsim.config import (
            ConfigCompileError,
            infer_config_format,
            inspect_launch_profile,
            load_config_text,
        )

        material = self.prepare(source).material
        try:
            assert material.config_text is not None
            try:
                parsed = load_config_text(
                    material.config_text,
                    config_format=infer_config_format(material.config_path),
                    source="<launch configuration>",
                )
                profile = inspect_launch_profile(parsed.data)
            except ConfigCompileError:
                raise LaunchSourceError(
                    "launch_config_invalid",
                    "configuration could not be parsed or its runtime settings are invalid",
                ) from None
            return {
                "schema": "fastsim-run-inspection/1",
                "source_sha256": source_sha256(material),
                "launch_profile": profile,
                "headless": profile != "visible",
                "model_bindings": _inspect_model_bindings(parsed.data),
            }
        finally:
            self.release(material)

    def release(self, material: LaunchMaterial | None) -> None:
        if material is None:
            return
        if material.result_upload is not None:
            material.result_upload.finish()
        if material.bound_config_path is not None:
            material.bound_config_path.unlink(missing_ok=True)
        source_dir_fd = material.source_dir_fd
        if source_dir_fd is not None and source_dir_fd in self._source_dir_fds:
            os.close(source_dir_fd)
            self._source_dir_fds.discard(source_dir_fd)
        staging = material.staging_dir
        if staging is not None and staging in self._staging:
            shutil.rmtree(staging)
            self._staging.discard(staging)

    def close(self) -> None:
        for staging in tuple(self._staging):
            with suppress(OSError):
                self.release(LaunchMaterial(staging / "run.yaml", staging_dir=staging, isolated_upload=True))
        for descriptor in tuple(self._source_dir_fds):
            with suppress(OSError):
                os.close(descriptor)
            self._source_dir_fds.discard(descriptor)
        if self._owned_workspace and self._workspace is not None:
            shutil.rmtree(self._workspace, ignore_errors=True)

    def _prepare_server_path(self, source: ServerPathLaunchSource) -> PreparedLaunchSource:
        root = self._roots.get(source.root)
        if root is None:
            raise LaunchSourceError(
                "launch_root_not_found",
                "the requested launch root is not configured",
                status_code=404,
            )
        parts = _relative_path_parts(source.config, label="configuration")
        config = root.joinpath(*parts)
        if config.suffix.lower() not in _CONFIG_SUFFIXES:
            raise LaunchSourceError(
                "launch_config_format_unsupported",
                "the configuration must use .yaml, .yml, .json, or .toml",
            )
        config_text, source_dir_fd = _read_regular_snapshot(root, parts, label="configuration")
        self._source_dir_fds.add(source_dir_fd)
        return PreparedLaunchSource(
            LaunchMaterial(
                config_path=config,
                lock_path=None,
                isolated_upload=False,
                config_text=config_text,
                source_base=Path(f"/proc/self/fd/{source_dir_fd}"),
                source_dir_fd=source_dir_fd,
            ),
            "server_path",
        )

    def _prepare_upload(self, source: UploadLaunchSource) -> PreparedLaunchSource:
        if self._max_upload_bytes <= 0:
            raise LaunchSourceError(
                "upload_unavailable",
                "configuration upload is disabled by the Server request-body limit",
            )
        filename = _upload_filename(source.filename)
        try:
            payload = source.content.encode("utf-8", errors="strict")
        except UnicodeError:
            raise LaunchSourceError(
                "upload_encoding_invalid",
                "uploaded configuration content must be valid UTF-8",
            ) from None
        if b"\0" in payload:
            raise LaunchSourceError("upload_content_invalid", "uploaded configuration must not contain NUL bytes")
        if len(payload) > self._max_upload_bytes:
            raise LaunchSourceError(
                "upload_too_large",
                "uploaded configuration exceeds the Server request-body limit",
                status_code=413,
            )
        if self._workspace is None:
            self._workspace = Path(tempfile.mkdtemp(prefix="fastsim-server-launch-")).resolve(strict=True)
        staging = Path(tempfile.mkdtemp(prefix="source-", dir=self._workspace)).resolve(strict=True)
        staging.chmod(0o700)
        target = staging / filename
        try:
            flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_CLOEXEC", 0)
            descriptor = os.open(target, flags, 0o600)
            try:
                with os.fdopen(descriptor, "wb") as stream:
                    descriptor = -1
                    stream.write(payload)
                    stream.flush()
                    os.fsync(stream.fileno())
            finally:
                if descriptor >= 0:
                    os.close(descriptor)
        except BaseException:
            shutil.rmtree(staging, ignore_errors=True)
            raise
        self._staging.add(staging)
        return PreparedLaunchSource(
            LaunchMaterial(
                config_path=target,
                lock_path=None,
                staging_dir=staging,
                isolated_upload=True,
                config_text=source.content,
            ),
            "upload",
        )


def _inspect_model_bindings(authoring: dict[str, object]) -> list[dict[str, str]]:
    """Expose declared model instances without resolving presets or credentials."""
    plugins = authoring.get("plugins")
    if not isinstance(plugins, dict):
        return []
    bindings = []
    for name, instance in plugins.items():
        if not isinstance(name, str) or not isinstance(instance, dict) or instance.get("enabled") is False:
            continue
        use = instance.get("use")
        if not isinstance(use, str) or re.fullmatch(r"plugin://fastsim/model(?:@[^\s@]+)?", use) is None:
            continue
        config = instance.get("config")
        endpoint = None
        if isinstance(config, dict):
            transport = config.get("transport")
            transport_config = transport.get("config") if isinstance(transport, dict) else None
            if isinstance(transport_config, dict):
                endpoint = transport_config.get("endpoint")
            # The standard model preset authors the endpoint as a parameter.
            # Reading it does not expand or download the preset component.
            if endpoint is None and isinstance(config.get("preset"), str):
                params = config.get("params")
                if isinstance(params, dict):
                    endpoint = params.get("endpoint")
        bindings.append({"name": name, "endpoint": _public_model_endpoint(endpoint)})
    return bindings


def _public_model_endpoint(value: object) -> str:
    """Hide sensitive URLs rather than suggesting an unusable stripped URL."""
    if not isinstance(value, str) or not value or any(char.isspace() for char in value):
        return ""
    if any(ord(char) < 32 for char in value) or "\\" in value or "${" in value:
        return ""
    try:
        url = urlsplit(value)
        if url.scheme not in {"tcp", "http", "https", "ws", "wss"} or not url.hostname:
            return ""
        if "@" in url.netloc or url.query or url.fragment:
            return ""
        # Access the port so malformed authorities also produce a blank default.
        _ = url.port
        return value
    except ValueError:
        return ""


def _upload_filename(value: str) -> str:
    if type(value) is not str or not value or len(value.encode("utf-8", errors="ignore")) > 255:
        raise LaunchSourceError("upload_filename_invalid", "upload filename is invalid")
    if value in {".", ".."} or "/" in value or "\\" in value or "\0" in value or Path(value).name != value:
        raise LaunchSourceError("upload_filename_invalid", "upload filename must be a plain basename")
    if Path(value).suffix.lower() not in _CONFIG_SUFFIXES:
        raise LaunchSourceError(
            "launch_config_format_unsupported",
            "uploaded configuration must use .yaml, .yml, .json, or .toml",
        )
    return value


def _relative_path_parts(relative: str, *, label: str) -> tuple[str, ...]:
    if type(relative) is not str or not relative or len(relative.encode("utf-8", errors="ignore")) > 4096:
        raise LaunchSourceError("launch_path_invalid", f"the {label} path is invalid")
    if (
        "\0" in relative
        or "\\" in relative
        or relative.startswith("/")
        or re.match(r"^[A-Za-z]:", relative) is not None
    ):
        raise LaunchSourceError("launch_path_invalid", f"the {label} path must be a relative POSIX path")
    raw_parts = tuple(relative.split("/"))
    posix = PurePosixPath(relative)
    parts = posix.parts
    if not parts or any(part in {"", ".", ".."} for part in raw_parts) or parts != raw_parts or posix.is_absolute():
        raise LaunchSourceError("launch_path_invalid", f"the {label} path must not traverse directories")
    return parts


def _read_regular_snapshot(root: Path, parts: tuple[str, ...], *, label: str) -> tuple[str, int]:
    """Open beneath a root dirfd and read one immutable bounded snapshot."""

    common_flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    directory_flags = common_flags | getattr(os, "O_DIRECTORY", 0)
    leaf_flags = common_flags | getattr(os, "O_NONBLOCK", 0)
    descriptors: list[int] = []
    try:
        current = os.open(root, directory_flags)
        descriptors.append(current)
        for part in parts[:-1]:
            current = os.open(part, directory_flags, dir_fd=current)
            descriptors.append(current)
        descriptor = os.open(parts[-1], leaf_flags, dir_fd=current)
        descriptors.append(descriptor)
    except OSError as error:
        for opened in reversed(descriptors):
            os.close(opened)
        if error.errno in {ELOOP, ENOTDIR}:
            raise LaunchSourceError(
                "launch_path_forbidden",
                f"the {label} path must not contain symbolic links",
                status_code=403,
            ) from None
        raise LaunchSourceError(
            "launch_path_not_found",
            f"the requested {label} file is unavailable",
            status_code=404,
        ) from None
    source_dir_fd: int | None = None
    try:
        before = os.fstat(descriptor)
        if not stat.S_ISREG(before.st_mode) or before.st_size > _MAX_SERVER_CONFIG_BYTES:
            raise LaunchSourceError(
                "launch_config_invalid",
                "the configuration must be a regular file no larger than 16 MiB",
            )
        payload = bytearray()
        while len(payload) <= _MAX_SERVER_CONFIG_BYTES:
            chunk = os.read(descriptor, min(64 * 1024, _MAX_SERVER_CONFIG_BYTES + 1 - len(payload)))
            if not chunk:
                break
            payload.extend(chunk)
        after = os.fstat(descriptor)
        identity_before = (before.st_dev, before.st_ino, before.st_mtime_ns, before.st_size)
        identity_after = (after.st_dev, after.st_ino, after.st_mtime_ns, after.st_size)
        if len(payload) > _MAX_SERVER_CONFIG_BYTES or identity_before != identity_after:
            raise LaunchSourceError(
                "launch_path_changed",
                "the configuration changed while it was being admitted",
                status_code=409,
            )
        source_dir_fd = os.dup(current)
    finally:
        for opened in reversed(descriptors):
            os.close(opened)
    if b"\0" in payload:
        assert source_dir_fd is not None
        os.close(source_dir_fd)
        raise LaunchSourceError("launch_config_invalid", "the configuration must not contain NUL bytes")
    try:
        text = bytes(payload).decode("utf-8", errors="strict")
    except UnicodeError:
        assert source_dir_fd is not None
        os.close(source_dir_fd)
        raise LaunchSourceError("launch_config_invalid", "the configuration must be valid UTF-8") from None
    assert source_dir_fd is not None
    return text, source_dir_fd


def source_sha256(material: LaunchMaterial) -> str:
    """Hash the exact admitted UTF-8 snapshot, never reread an untrusted path."""
    if material.config_text is None:
        raise LaunchSourceError("launch_config_invalid", "configuration snapshot is unavailable")
    return hashlib.sha256(material.config_text.encode("utf-8")).hexdigest()


__all__ = ("LaunchSourceError", "LaunchSourceStore", "PreparedLaunchSource")
