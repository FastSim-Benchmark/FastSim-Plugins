"""Narrow public boundary between the HTTP transport and FastSimApplication."""

from __future__ import annotations

import ipaddress
import os
import re
import secrets
import stat
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal, Protocol, runtime_checkable
from urllib.parse import urlsplit

from .studio_auth import StudioGrantTrust

JsonScalar = str | int | float | bool | None
JsonValue = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]
_BEARER_TOKEN = re.compile(r"[A-Za-z0-9._~+/\-]+={0,}\Z", flags=re.ASCII)


@runtime_checkable
class ApplicationControlOperationProtocol(Protocol):
    """Portable control operation returned by FastSimApplication."""

    @property
    def operation_id(self) -> str: ...

    async def status(self) -> object: ...

    async def result(self, timeout: float | None = None) -> object: ...

    async def cancel(self, timeout: float | None = None) -> object: ...

    async def release(self) -> bool: ...


@runtime_checkable
class ApplicationControlProtocol(Protocol):
    """Control subset used by HTTP v1."""

    async def targets(self) -> object: ...

    async def state(self, timeout: float | None = None) -> object: ...

    async def submit_joints(
        self,
        *,
        actor: str,
        group: str,
        path: Sequence[Sequence[float]],
        dt: float,
        preempt: bool = False,
        timeout: float | None = None,
    ) -> ApplicationControlOperationProtocol: ...

    async def submit_tracks(
        self,
        tracks: Sequence[object],
        *,
        preempt: bool = False,
        timeout: float | None = None,
    ) -> ApplicationControlOperationProtocol: ...


@runtime_checkable
class ApplicationSceneProtocol(Protocol):
    """Scene read and command subset used by HTTP v1."""

    async def catalog(self, query: object | None = None) -> object: ...

    async def state(self, query: object | None = None) -> object: ...

    async def set_pose(
        self,
        entity_id: str,
        *,
        xyz_m: Sequence[float],
        quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        generation: int | None = None,
        command_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...

    async def attach(
        self,
        child_entity_id: str,
        *,
        parent_entity_id: str,
        parent_link_name: str | None = None,
        child_link_name: str | None = None,
        parent_T_child_xyz_m: Sequence[float] | None = None,
        parent_T_child_quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        generation: int | None = None,
        command_id: str | None = None,
        attachment_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...

    async def detach(
        self,
        child_entity_id: str,
        attachment_id: str,
        *,
        generation: int | None = None,
        command_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...

    async def begin_drag(
        self,
        entity_id: str,
        *,
        grab_point_world_m: Sequence[float],
        generation: int | None = None,
        command_id: str | None = None,
        drag_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...

    async def update_drag(
        self,
        entity_id: str,
        drag_id: str,
        *,
        xyz_m: Sequence[float],
        quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        generation: int | None = None,
        command_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...

    async def end_drag(
        self,
        entity_id: str,
        drag_id: str,
        *,
        generation: int | None = None,
        command_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...

    async def cancel_drag(
        self,
        entity_id: str,
        drag_id: str,
        *,
        generation: int | None = None,
        command_id: str | None = None,
        deadline_s: float | None = None,
    ) -> object: ...


@runtime_checkable
class FastSimApplicationProtocol(Protocol):
    """Required public application surface; optional reads are capability-tested."""

    @property
    def control(self) -> ApplicationControlProtocol: ...

    @property
    def authority(self) -> object: ...

    @property
    def scenario(self) -> object: ...

    async def __aenter__(self) -> FastSimApplicationProtocol: ...

    async def __aexit__(self, exc_type: object, exc: object, tb: object) -> None: ...

    async def prepare(self, timeout: float | None = None) -> object: ...

    async def start(self, timeout: float | None = None) -> object: ...

    async def pause(self, timeout: float | None = None) -> object: ...

    async def resume(self, timeout: float | None = None) -> object: ...

    async def single_step(self, timeout: float | None = None) -> object: ...

    async def reset(self, timeout: float | None = None) -> object: ...

    async def stop(self, timeout: float | None = None) -> object: ...

    async def close(self, timeout: float | None = None) -> object: ...

    async def state(self) -> object: ...

    async def snapshot(self) -> object: ...

    async def plugin_status(self) -> object: ...

    async def plugin_events(self) -> object: ...

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> object: ...

    async def particle_fluid(self, entity_id: str, timeout: float | None = None) -> object: ...


@dataclass(frozen=True, slots=True)
class LaunchRoot:
    """One public alias bound to an operator-authorized canonical directory."""

    alias: str
    path: Path

    def __post_init__(self) -> None:
        if type(self.alias) is not str or re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,63}", self.alias) is None:
            raise ValueError("launch root alias must match [A-Za-z][A-Za-z0-9_-]{0,63}")
        if not isinstance(self.path, Path) or not self.path.is_absolute() or not self.path.is_dir():
            raise ValueError("launch root path must be an existing absolute directory")


@dataclass(frozen=True, slots=True)
class LaunchMaterial:
    """Private, validated filesystem input passed to the application factory."""

    config_path: Path
    lock_path: Path | None = None
    staging_dir: Path | None = None
    isolated_upload: bool = False
    config_text: str | None = field(default=None, repr=False)
    source_base: Path | None = None
    source_dir_fd: int | None = None
    run_output_root: Path | None = field(default=None, repr=False)
    output_policy: object | None = field(default=None, repr=False)
    planning_reads_enabled: bool | None = None
    launch_profile: str | None = None
    asset_project_path: Path | None = None
    assets_report: dict[str, object] | None = None
    result_service_url: str | None = None
    result_library: str | None = None
    results_prefix: str = ""
    data_job_id: str | None = None
    data_job_token: str | None = field(default=None, repr=False)
    result_upload: object | None = field(default=None, repr=False)
    bound_config_path: Path | None = field(default=None, repr=False)
    model_services: dict[str, dict[str, str]] = field(default_factory=dict, repr=False)
    model_credentials: object | None = field(default=None, repr=False)


RunApplicationFactory = Callable[[LaunchMaterial], FastSimApplicationProtocol]


@dataclass(frozen=True, slots=True)
class RgbFrame:
    """Packed, row-major RGB24 camera frame."""

    data: bytes
    width: int
    height: int
    generation: int
    tick: int
    run_id: str | None = None
    entity_id: str | None = None
    sim_time_s: float | None = None


@dataclass(frozen=True, slots=True)
class ParticleFluidFrame:
    """Packed little-endian float64 positions followed by velocities."""

    data: bytes
    particle_count: int
    generation: int
    tick: int
    sim_time_s: float
    run_id: str | None = None
    entity_id: str | None = None


@dataclass(frozen=True, slots=True)
class DeformableFrame:
    """Packed little-endian float64 node positions followed by velocities."""

    data: bytes
    node_count: int
    generation: int
    tick: int
    sim_time_s: float
    run_id: str | None = None
    entity_id: str | None = None


@dataclass(frozen=True, slots=True)
class ServerSettings:
    """HTTP transport limits and security settings."""

    host: str = "127.0.0.1"
    port: int = 8000
    bearer_token: str | None = None
    allow_private_http: bool = False
    browser_origins: tuple[str, ...] = ()
    max_body_bytes: int = 4 * 1024 * 1024
    max_buffered_body_bytes: int = 32 * 1024 * 1024
    max_in_flight_requests: int = 256
    max_binary_requests: int = 4
    max_operations: int = 1024
    operation_ttl_s: float = 300.0
    max_log_entries: int = 2048
    control_timeout_s: float = 3600.0
    query_timeout_s: float = 30.0
    body_read_timeout_s: float = 10.0
    shutdown_timeout_s: float = 10.0
    manage_application: bool = True
    planning_reads_enabled: bool | None = None
    application_open_timeout_s: float = 120.0
    launch_roots: tuple[LaunchRoot, ...] = ()
    upload_workspace: Path | None = None
    run_output_root: Path | None = None
    max_run_artifacts: int = 256
    max_run_artifact_bytes: int = 8 * 1024 * 1024 * 1024
    max_run_artifact_preview_bytes: int = 64 * 1024 * 1024
    media_mode: Literal["webrtc", "snapshot", "auto"] = "auto"
    quiet_access_log: bool = False
    max_realtime_sessions: int = 32
    max_realtime_tickets: int = 1024
    max_cameras_per_session: int = 8
    realtime_heartbeat_interval_s: float = 15.0
    realtime_heartbeat_ack_timeout_s: float = 10.0
    realtime_heartbeat_miss_limit: int = 2
    trusted_hosts: tuple[str, ...] = ()
    studio_grant_trust: StudioGrantTrust | None = None
    run_output_session: str = field(default="", init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        if not self.host or len(self.host) > 253:
            raise ValueError("host must contain 1 to 253 characters")
        if not 1 <= self.port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        if not 1 <= self.max_body_bytes <= 16 * 1024 * 1024:
            raise ValueError("max_body_bytes must be between 1 byte and the hard 16 MiB limit")
        if not self.max_body_bytes <= self.max_buffered_body_bytes <= 256 * 1024 * 1024:
            raise ValueError("max_buffered_body_bytes must be between max_body_bytes and 256 MiB")
        if not 1 <= self.max_in_flight_requests <= 10_000:
            raise ValueError("max_in_flight_requests must be between 1 and 10000")
        if not 1 <= self.max_binary_requests <= 64:
            raise ValueError("max_binary_requests must be between 1 and 64")
        if not 1 <= self.max_operations <= 100_000:
            raise ValueError("max_operations must be between 1 and 100000")
        if not 1.0 <= self.operation_ttl_s <= 86_400.0:
            raise ValueError("operation_ttl_s must be between 1 and 86400 seconds")
        if type(self.max_log_entries) is not int or not 16 <= self.max_log_entries <= 100_000:
            raise ValueError("max_log_entries must be between 16 and 100000")
        if not 0.1 <= self.application_open_timeout_s <= 3600.0:
            raise ValueError("application_open_timeout_s must be between 0.1 and 3600 seconds")
        if not 0.1 <= self.control_timeout_s <= 86_400.0:
            raise ValueError("control_timeout_s must be between 0.1 and 86400 seconds")
        if not 0.1 <= self.query_timeout_s <= 3600.0:
            raise ValueError("query_timeout_s must be between 0.1 and 3600 seconds")
        if not 0.1 <= self.body_read_timeout_s <= 300.0:
            raise ValueError("body_read_timeout_s must be between 0.1 and 300 seconds")
        if not 0.1 <= self.shutdown_timeout_s <= 300.0:
            raise ValueError("shutdown_timeout_s must be between 0.1 and 300 seconds")
        if type(self.manage_application) is not bool:
            raise TypeError("manage_application must be boolean")
        if self.planning_reads_enabled is not None and type(self.planning_reads_enabled) is not bool:
            raise TypeError("planning_reads_enabled must be boolean or None")
        if type(self.allow_private_http) is not bool:
            raise TypeError("allow_private_http must be boolean")
        if self.allow_private_http and not is_private_http_host(self.host):
            raise ValueError("allow_private_http requires a concrete loopback or private IP bind")
        if self.bearer_token is not None:
            _validate_bearer_token(self.bearer_token)
        if self.studio_grant_trust is not None and type(self.studio_grant_trust) is not StudioGrantTrust:
            raise TypeError("studio_grant_trust must be a StudioGrantTrust or None")
        if type(self.browser_origins) is not tuple:
            raise TypeError("browser_origins must be a tuple")
        if len(self.browser_origins) > 64:
            raise ValueError("browser_origins must contain at most 64 entries")
        canonical_origins: list[str] = []
        for origin in self.browser_origins:
            if type(origin) is str and len(origin) > 2048:
                raise ValueError("browser origin must contain at most 2048 characters")
            canonical = normalize_browser_origin(origin)
            if canonical not in canonical_origins:
                canonical_origins.append(canonical)
        object.__setattr__(self, "browser_origins", tuple(canonical_origins))
        if type(self.trusted_hosts) is not tuple:
            raise TypeError("trusted_hosts must be a tuple")
        if len(self.trusted_hosts) > 64:
            raise ValueError("trusted_hosts must contain at most 64 entries")
        canonical_hosts: list[str] = []
        for host in self.trusted_hosts:
            canonical = normalize_trusted_host(host)
            if canonical not in canonical_hosts:
                canonical_hosts.append(canonical)
        object.__setattr__(self, "trusted_hosts", tuple(canonical_hosts))
        if type(self.launch_roots) is not tuple:
            raise TypeError("launch_roots must be a tuple")
        aliases: set[str] = set()
        canonical_roots: list[LaunchRoot] = []
        for root in self.launch_roots:
            if type(root) is not LaunchRoot:
                raise TypeError("launch_roots must contain exact LaunchRoot values")
            if root.alias in aliases:
                raise ValueError(f"duplicate launch root alias {root.alias!r}")
            aliases.add(root.alias)
            canonical_roots.append(LaunchRoot(root.alias, root.path.resolve(strict=True)))
        object.__setattr__(self, "launch_roots", tuple(canonical_roots))
        if self.upload_workspace is not None:
            if not isinstance(self.upload_workspace, Path) or not self.upload_workspace.is_absolute():
                raise ValueError("upload_workspace must be an absolute Path")
            workspace = self.upload_workspace.resolve(strict=True)
            if not workspace.is_dir():
                raise ValueError("upload_workspace must be an existing directory")
            object.__setattr__(self, "upload_workspace", workspace)
        if self.run_output_root is not None:
            if not isinstance(self.run_output_root, Path) or not self.run_output_root.is_absolute():
                raise ValueError("run_output_root must be an absolute Path")
            output_root = self.run_output_root.resolve(strict=True)
            if not output_root.is_dir():
                raise ValueError("run_output_root must be an existing directory")
            object.__setattr__(self, "run_output_root", output_root)
            object.__setattr__(self, "run_output_session", secrets.token_hex(16))
        if type(self.max_run_artifacts) is not int or not 1 <= self.max_run_artifacts <= 4096:
            raise ValueError("max_run_artifacts must be between 1 and 4096")
        if (
            type(self.max_run_artifact_bytes) is not int
            or not 1 <= self.max_run_artifact_bytes <= 1024 * 1024 * 1024 * 1024
        ):
            raise ValueError("max_run_artifact_bytes must be between 1 byte and 1 TiB")
        if (
            type(self.max_run_artifact_preview_bytes) is not int
            or not 1 <= self.max_run_artifact_preview_bytes <= 256 * 1024 * 1024
        ):
            raise ValueError("max_run_artifact_preview_bytes must be between 1 byte and 256 MiB")
        if self.max_run_artifact_preview_bytes > self.max_run_artifact_bytes:
            raise ValueError("max_run_artifact_preview_bytes cannot exceed max_run_artifact_bytes")
        if self.media_mode not in {"webrtc", "snapshot", "auto"}:
            raise ValueError("media_mode must be 'webrtc', 'snapshot', or 'auto'")
        if type(self.quiet_access_log) is not bool:
            raise TypeError("quiet_access_log must be boolean")
        if type(self.max_realtime_sessions) is not int or not 1 <= self.max_realtime_sessions <= 1024:
            raise ValueError("max_realtime_sessions must be between 1 and 1024")
        if type(self.max_realtime_tickets) is not int or not 16 <= self.max_realtime_tickets <= 100_000:
            raise ValueError("max_realtime_tickets must be between 16 and 100000")
        if type(self.max_cameras_per_session) is not int or not 1 <= self.max_cameras_per_session <= 8:
            raise ValueError("max_cameras_per_session must be between 1 and 8")
        if not 1.0 <= self.realtime_heartbeat_interval_s <= 60.0:
            raise ValueError("realtime_heartbeat_interval_s must be between 1 and 60 seconds")
        if not 0.5 <= self.realtime_heartbeat_ack_timeout_s <= 30.0:
            raise ValueError("realtime_heartbeat_ack_timeout_s must be between 0.5 and 30 seconds")
        if (
            type(self.realtime_heartbeat_miss_limit) is not int
            or not 1 <= self.realtime_heartbeat_miss_limit <= 10
        ):
            raise ValueError("realtime_heartbeat_miss_limit must be between 1 and 10")
        if not is_loopback_host(self.host) and self.bearer_token is None and self.studio_grant_trust is None:
            raise ValueError("a non-loopback bind requires a bearer token or pinned Studio grant trust")


def is_loopback_host(host: str) -> bool:
    normalized = host.strip().strip("[]").lower()
    if normalized == "localhost":
        return True
    try:
        return ipaddress.ip_address(normalized).is_loopback
    except ValueError:
        return False


def is_private_http_host(host: str) -> bool:
    """Allow only literal loopback, RFC 1918 or IPv6 ULA addresses for HTTP.

    Do not resolve hostnames or use is_private (which includes reserved ranges).
    This is a transport policy, not an authentication exemption.
    """
    if is_loopback_host(host):
        return True
    try:
        address = ipaddress.ip_address(host.strip().strip("[]"))
    except ValueError:
        return False
    if isinstance(address, ipaddress.IPv4Address):
        return any(address in ipaddress.ip_network(network) for network in
                   ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))
    return address in ipaddress.ip_network("fc00::/7")


def normalize_browser_origin(value: str) -> str:
    """Validate and canonicalize one exact HTTP browser origin.

    Explicit default ports and omitted default ports have the same origin
    semantics, so both canonicalize to the port-free form.
    """

    if type(value) is not str:
        raise TypeError("browser origin must be a string")
    if len(value) > 2048:
        raise ValueError("browser origin must contain at most 2048 characters")
    if value != value.strip() or value.lower() == "null" or value == "*":
        raise ValueError("browser origin must be an exact http or https origin")
    if any(character.isspace() for character in value):
        raise ValueError("browser origin must not contain whitespace")
    try:
        parsed = urlsplit(value)
        port = parsed.port
    except ValueError as exc:
        raise ValueError("browser origin has an invalid port or authority") from exc
    scheme = parsed.scheme.lower()
    if scheme not in {"http", "https"}:
        raise ValueError("browser origin scheme must be http or https")
    if parsed.username is not None or parsed.password is not None:
        raise ValueError("browser origin must not contain userinfo")
    if parsed.hostname is None:
        raise ValueError("browser origin must contain a host")
    if parsed.path or parsed.query or parsed.fragment:
        raise ValueError("browser origin must not contain a path, query, or fragment")
    host = _normalize_origin_host(parsed.hostname)
    if scheme == "http" and not is_private_http_host(host):
        raise ValueError("public browser origins must use https")
    effective_port = port if port is not None else (443 if scheme == "https" else 80)
    if not 1 <= effective_port <= 65535:
        raise ValueError("browser origin port must be between 1 and 65535")
    display_host = f"[{host}]" if ":" in host else host
    default_port = 443 if scheme == "https" else 80
    suffix = "" if effective_port == default_port else f":{effective_port}"
    return f"{scheme}://{display_host}{suffix}"


def normalize_trusted_host(value: str) -> str:
    """Validate and canonicalize one exact public request host.

    A trusted host is a host name or IP address only.  The listener's configured
    port remains authoritative, so schemes and ports are intentionally rejected.
    Wildcard addresses are valid bind targets but never valid public authorities.
    """

    if type(value) is not str:
        raise TypeError("trusted host must be a string")
    if not value or len(value) > 255:
        raise ValueError("trusted host must contain 1 to 255 characters")
    if value != value.strip() or any(character.isspace() for character in value):
        raise ValueError("trusted host must be an exact host name or IP address")
    candidate = value
    if candidate.startswith("[") or candidate.endswith("]"):
        if not (candidate.startswith("[") and candidate.endswith("]")):
            raise ValueError("trusted host has invalid IPv6 brackets")
        candidate = candidate[1:-1]
    if not candidate or "[" in candidate or "]" in candidate or "%" in candidate:
        raise ValueError("trusted host must be an exact host name or IP address")
    try:
        canonical = _normalize_origin_host(candidate)
    except ValueError as exc:
        raise ValueError("trusted host must be an exact host name or IP address") from exc
    if canonical in {"0.0.0.0", "::"}:
        raise ValueError("trusted host must not be a wildcard address")
    return canonical


def _normalize_origin_host(value: str) -> str:
    candidate = value.lower()
    try:
        address = ipaddress.ip_address(candidate)
    except ValueError:
        address = None
    if address is not None:
        return address.compressed
    try:
        candidate.encode("ascii")
    except UnicodeEncodeError as exc:
        raise ValueError("browser origin host must be ASCII") from exc
    if len(candidate) > 253:
        raise ValueError("browser origin host is too long")
    labels = candidate.split(".")
    if any(
        not label
        or len(label) > 63
        or label[0] == "-"
        or label[-1] == "-"
        or any(not (character.isalnum() or character == "-") for character in label)
        for label in labels
    ):
        raise ValueError("browser origin host is invalid")
    return candidate


def read_token_file(path: str | Path) -> str:
    """Read a bounded token file without accepting secrets as CLI arguments."""

    token_path = Path(path)
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(token_path, flags)
    try:
        metadata = os.fstat(descriptor)
        if not stat.S_ISREG(metadata.st_mode):
            raise ValueError("token file must be a regular file")
        if metadata.st_size > 4096:
            raise ValueError("token file exceeds 4096 bytes")
        if metadata.st_mode & 0o077:
            raise ValueError("token file must not be accessible by group or other users")
        with os.fdopen(descriptor, "r", encoding="utf-8") as stream:
            descriptor = -1
            token = stream.read(4097).rstrip("\r\n")
    finally:
        if descriptor >= 0:
            os.close(descriptor)
    if not token:
        raise ValueError("token file is empty")
    _validate_bearer_token(token)
    return token


def _validate_bearer_token(token: str) -> None:
    if not 32 <= len(token) <= 4096:
        raise ValueError("bearer token must contain 32 to 4096 characters")
    if _BEARER_TOKEN.fullmatch(token) is None:
        raise ValueError("bearer token must use the RFC 6750 b64token character set")


def validate_private_key_file(path: str | Path) -> Path:
    """Validate a bounded owner-only regular TLS private-key file."""

    key_path = Path(path)
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(key_path, flags)
    try:
        metadata = os.fstat(descriptor)
        if not stat.S_ISREG(metadata.st_mode):
            raise ValueError("TLS key file must be a regular file")
        if metadata.st_size <= 0 or metadata.st_size > 1024 * 1024:
            raise ValueError("TLS key file must contain between 1 byte and 1 MiB")
        if metadata.st_mode & 0o077:
            raise ValueError("TLS key file must not be accessible by group or other users")
    finally:
        os.close(descriptor)
    return key_path


__all__ = (
    "ApplicationControlOperationProtocol",
    "ApplicationControlProtocol",
    "ApplicationSceneProtocol",
    "DeformableFrame",
    "FastSimApplicationProtocol",
    "JsonScalar",
    "JsonValue",
    "LaunchMaterial",
    "LaunchRoot",
    "ParticleFluidFrame",
    "RgbFrame",
    "RunApplicationFactory",
    "ServerSettings",
    "is_loopback_host",
    "normalize_browser_origin",
    "normalize_trusted_host",
    "read_token_file",
    "validate_private_key_file",
)
